// PICO-8 glue for esp-box-emu and tab5-emu, hosting femto8.
//
// femto8's p8_run() owns the cart's main loop (Lua _update/_draw, flip, frame
// pacing) and returns only when the cart ends, so the cart runs in its own
// FreeRTOS task and run_pico8_rom() just paces the emulator loop. The platform
// seams femto8 exposes (p8_espbox.h) are small: a frame of palette indices to
// present, the buttons, and a pump called from the Lua count hook (at loop
// back-edges and calls) —
// which is where the emulator menu pauses the cart and where a quit from the
// menu unwinds it (p8_quit() longjmps out of the interpreter exactly the way
// femto8's own escape key does).
//
// femto8 was written to run once per process; its statics (the Lua state,
// setjmp buffers, cart flags) are reset between launches through the linker
// SURROUND symbols in linker.lf, the same way the MGS core does it.
//
// As an emulator-SDK core (EMU_SDK_CORE_BUILD: ../sdk) the tasks and the
// audio lock are the SDK's, and the statics need no reset: every launch
// loads a fresh copy of the core.
#include "pico8.hpp"

#include <sdkconfig.h>

#include "box-emu.hpp"
#include "statistics.hpp"
#include "platform/p8_espbox.h"
#include "platform/p8_lua_alloc.h"
#include "platform/p8_state.h"

#define PICO8_PROF_MAX_REPORT 8
extern "C" {
#include "p8_emu.h"
#include "p8_input.h"
#include "p8_audio.h"
#include "p8_lua.h"
void render_sounds(int16_t* buffer, int total_samples); // p8_audio.c
#ifdef PICO8_PROFILE
void pico8_lua_bench(void); // p8_lua.c
extern uint32_t pico8_prof_gc_cycles, pico8_prof_gc_steps, pico8_prof_hooks;
#endif
}

#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#if defined(EMU_SDK_CORE_BUILD)
#include "emu/sdk.hpp"
#else
#include <esp_debug_helpers.h>
#include <freertos/semphr.h>
#endif

#include <atomic>
#include <chrono>
#include <cstring>

// On the ESP32-P4 (the Tab5) the internal heap also hands out the LP SRAM once
// the HP SRAM is fragmented (CONFIG_ESP_SYSTEM_ALLOW_RTC_FAST_MEM_AS_HEAP), and
// code runs several times slower on a stack or buffer there. So there: the task
// stacks in PSRAM (cached, as fast as the HP SRAM) and the audio buffers from
// the HP SRAM only (MALLOC_CAP_DMA: all of it is, the LP SRAM is not). Elsewhere
// internal RAM as before (PSRAM is much slower on the S3).
#if CONFIG_IDF_TARGET_ESP32P4
#define P8_STACK_CAPS (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define P8_STACK_KIND emu::sdk::memory::Kind::Psram
#define P8_FAST_CAPS (MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT)
#else
#define P8_STACK_CAPS (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
#define P8_STACK_KIND emu::sdk::memory::Kind::Internal
#define P8_FAST_CAPS (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)
#endif
#include <thread>

extern "C" {
#if !defined(EMU_SDK_CORE_BUILD)
// linker.lf SURROUND symbols for libpico8.a's statics
// (declared as single chars: only their addresses mean anything, and the
// section bounds are computed as integers below)
extern char _pico8_bss_start, _pico8_bss_end;
extern char _pico8_common_start, _pico8_common_end;
extern char _pico8_data_start, _pico8_data_end;
#endif
// femto8's 32-entry RGB565 palette (p8_emu.c)
extern uint16_t m_colors[32];
}

// Where the audio goes. esp-box-emu (S3) switches its I2S clock to femto8's
// 44.1 kHz and queues straight into the BSP's stream. tab5-emu (P4) keeps its
// DAC at 48 kHz and resamples in BoxEmu::play_audio(). An SDK core plays
// through the SDK's audio (BoxEmu::play_audio(), which takes what fits) on
// either, paced by its own sample clock (audioTask).
#ifndef PICO8_AUDIO_VIA_EMU
#if CONFIG_IDF_TARGET_ESP32P4 && !defined(EMU_SDK_CORE_BUILD)
#define PICO8_AUDIO_VIA_EMU 1
#else
#define PICO8_AUDIO_VIA_EMU 0
#endif
#endif

namespace {
  constexpr int P8_W = 128;
  constexpr int P8_H = 128;
  constexpr size_t FRAME_BYTES = P8_W * P8_H; // 8-bit indices
  // the cart task: Lua recursion and lodepng want a roomy stack; internal RAM
  // because the cart loader reads from the card
  constexpr size_t CART_TASK_STACK = 24 * 1024;
  constexpr UBaseType_t CART_TASK_PRIO = 5;
  constexpr UBaseType_t EMU_TASK_PRIO_WHILE_RUNNING = 6;
  // audio: femto8 renders mono S16 at SAMPLE_RATE; the box wants stereo frames
  constexpr int AUDIO_CHUNK = 512; // frames per write (~11.6ms at 44.1kHz)

  std::string s_cartPath;
  bool s_initialized = false;
  std::atomic<bool> s_paused{false};
  std::atomic<bool> s_quit{false};        // the cart is over (or never started)
  std::atomic<bool> s_stopRequested{false}; // the emulator wants the cart gone
  // after the menu closes, the pad is ignored until every button has been
  // released once: the press that closed the menu must not reach the cart
  std::atomic<bool> s_inputGate{false};
  std::atomic<bool> s_cartTaskDone{false};
  // a save/load requested from the menu, done by the cart task between frames
  enum class StateOp { None, Save, Load };
  std::atomic<StateOp> s_stateOp{StateOp::None};
  std::atomic<bool> s_stateOpDone{false};
  std::atomic<int> s_stateOpResult{0};
  std::string s_statePath;
  uint8_t* s_dataSnapshot = nullptr;

#if defined(EMU_SDK_CORE_BUILD)
  // the SDK's tasks and mutex
  using TaskRef = emu::sdk::task::Task*;
  using AudioLock = emu::sdk::sync::Mutex*;
  AudioLock makeLock() { return emu::sdk::sync::mutex(); }
  void lockAudio(AudioLock m) { emu::sdk::sync::lock(m, emu::sdk::sync::kForever); }
  void unlockAudio(AudioLock m) { emu::sdk::sync::unlock(m); }
  void destroyLock(AudioLock m) { emu::sdk::sync::destroy(m); }
#else
  using TaskRef = TaskHandle_t;
  using AudioLock = SemaphoreHandle_t;
  AudioLock makeLock() { return xSemaphoreCreateMutex(); }
  void lockAudio(AudioLock m) { xSemaphoreTake(m, portMAX_DELAY); }
  void unlockAudio(AudioLock m) { xSemaphoreGive(m); }
  void destroyLock(AudioLock m) { vSemaphoreDelete(m); }
#endif
  TaskRef s_cartTask = nullptr;
#if !defined(EMU_SDK_CORE_BUILD)
  StackType_t* s_cartStack = nullptr;
  StaticTask_t* s_cartTcb = nullptr;
#endif
  TaskRef s_audioTask = nullptr;
  std::atomic<bool> s_audioRun{false};
  std::atomic<bool> s_audioReady{false}; // femto8's memory exists (between p8_init and p8_shutdown)
  // held by the audio task around each render (which re-checks s_audioReady
  // inside it); the cart task takes it once after clearing the flag, so no
  // render is in flight when p8_shutdown() frees femto8's memory
  AudioLock s_audioMutex = nullptr;
  std::atomic<bool> s_audioTaskDone{false};
  int16_t* s_audioMono = nullptr;
  int16_t* s_audioStereo = nullptr;
  UBaseType_t s_emuTaskPrio = 1;

  // 128x128 index frames in frame_buffer0, rotated per frame. The video task
  // keeps the pointer it dequeued for the whole LCD write (there is no
  // completion signal back), so the cart must not render into that buffer
  // again until the write is over: with three buffers the same buffer is
  // reused two full frames later, well beyond one LCD write even at 60fps.
  constexpr int NUM_FRAMES = 3;
  uint8_t* s_frames[NUM_FRAMES] = {nullptr, nullptr, nullptr};
  int s_frameIndex = 0;
  // published by the cart task, read by the emulator task (statistics,
  // resume, the pause screenshot)
  std::atomic<const uint8_t*> s_lastFrame{nullptr};
  std::atomic<unsigned> s_framesPresented{0};
  std::atomic<unsigned> s_framesSkipped{0}; // _draw skipped: display busy
  unsigned s_skippedAtReport = 0;
  unsigned s_lastPresented = 0;
  int64_t s_lastFrameUs = 0, s_lastReportUs = 0;
  unsigned s_framesAtReport = 0;


#if !defined(EMU_SDK_CORE_BUILD)
  // A section delimited by two linker symbols.
  struct Section {
    uint8_t* begin;
    size_t size;
  };
  Section section(char& start, char& end) {
    const uintptr_t b = reinterpret_cast<uintptr_t>(&start);
    const uintptr_t e = reinterpret_cast<uintptr_t>(&end);
    return Section{reinterpret_cast<uint8_t*>(b), static_cast<size_t>(e - b)};
  }
#endif

  void logMemory(const char* when) {
    fmt::print("[PICO8] {}: free internal {} B (largest {} B), free PSRAM {} B (largest {} B)\n", when,
               heap_caps_get_free_size(MALLOC_CAP_INTERNAL), heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
               heap_caps_get_free_size(MALLOC_CAP_SPIRAM), heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
  }

#if defined(EMU_SDK_CORE_BUILD)
  void resetStatics() {} // (a fresh copy of the core every launch)
#else
  // Put every static of libpico8.a back to its as-linked value. Only valid
  // while none of femto8's tasks exist.
  void resetStatics() {
    const Section bss = section(_pico8_bss_start, _pico8_bss_end);
    const Section common = section(_pico8_common_start, _pico8_common_end);
    const Section data = section(_pico8_data_start, _pico8_data_end);
    if (!s_dataSnapshot) {
      s_dataSnapshot = static_cast<uint8_t*>(heap_caps_malloc(data.size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
      if (s_dataSnapshot) {
        memcpy(s_dataSnapshot, data.begin, data.size);
      }
      fmt::print("[PICO8] statics: bss {} B, common {} B, data {} B (snapshot {})\n", bss.size, common.size, data.size,
                 s_dataSnapshot ? "ok" : "FAILED");
      return;
    }
    memset(bss.begin, 0, bss.size);
    memset(common.begin, 0, common.size);
    memcpy(data.begin, s_dataSnapshot, data.size);
  }
#endif

  // The end of a task: a task whose stack was allocated with caps cannot
  // delete itself, so it parks and deinit_pico8() frees it; an SDK task just
  // returns (task::join() frees it).
  void parkTask() {
#if !defined(EMU_SDK_CORE_BUILD)
    vTaskSuspend(nullptr);
    for (;;) {
      vTaskDelay(portMAX_DELAY);
    }
#endif
  }

  void cartTask(void*) {
    fmt::print("[PICO8] cart task on core {}\n", xPortGetCoreID());
    if (p8_init() != 0) {
      fmt::print("[PICO8] p8_init failed\n");
    } else {
      s_audioReady = true;
      if (p8_load(s_cartPath.c_str(), nullptr, nullptr, nullptr) != 0) {
        fmt::print("[PICO8] could not load '{}'\n", s_cartPath);
      } else {
        const int ret = p8_run();
        if (ret != 0) {
          fmt::print("[PICO8] cart ended with an error ({})\n", ret);
          lua_print_error();
        } else {
          fmt::print("[PICO8] cart ended\n");
        }
      }
    }
    // the audio task must not touch femto8's memory once it is freed: clear
    // the flag, then wait out any render already past its check
    s_audioReady = false;
    if (s_audioMutex) {
      lockAudio(s_audioMutex);
      unlockAudio(s_audioMutex);
    }
    p8_shutdown();
    s_quit = true;
    s_cartTaskDone = true;
    parkTask();
  }

  void audioTask(void*) {
    constexpr size_t CHUNK_BYTES = AUDIO_CHUNK * 2 * sizeof(int16_t);
    size_t queued = CHUNK_BYTES; // nothing pending yet
#if defined(EMU_SDK_CORE_BUILD)
    // the sample clock: where the chunks sent so far end, in real time
    constexpr int64_t CHUNK_US = int64_t(AUDIO_CHUNK) * 1000000 / SAMPLE_RATE;
    constexpr int64_t AHEAD_US = 3 * CHUNK_US; // (how far ahead it may queue)
    int64_t clockUs = esp_timer_get_time();
#endif
    while (s_audioRun) {
      if (s_paused || !s_audioReady) {
        vTaskDelay(pdMS_TO_TICKS(20));
#if defined(EMU_SDK_CORE_BUILD)
        clockUs = esp_timer_get_time();
#endif
        continue;
      }
      if (queued >= CHUNK_BYTES) {
        // what femto8's SDL callback does, fed by hand; the flag is checked
        // again under the mutex the shutdown path synchronizes on
        lockAudio(s_audioMutex);
        const bool ready = s_audioReady;
        if (ready) {
          render_sounds(s_audioMono, AUDIO_CHUNK);
        }
        unlockAudio(s_audioMutex);
        if (!ready) {
          continue;
        }
        for (int i = 0; i < AUDIO_CHUNK; i++) {
          s_audioStereo[2 * i] = s_audioMono[i];
          s_audioStereo[2 * i + 1] = s_audioMono[i];
        }
        queued = 0;
      }
#if PICO8_AUDIO_VIA_EMU
      // the emulator resamples to its DAC's fixed rate and waits for queue
      // space itself; a partial chunk cannot be resent (its samples are
      // already through the resampler), so it always takes the whole chunk
      BoxEmu::get().play_audio(reinterpret_cast<const uint8_t*>(s_audioStereo), CHUNK_BYTES);
      queued = CHUNK_BYTES;
#elif defined(EMU_SDK_CORE_BUILD)
      // the SDK's play() queues what fits and returns the count (a firmware's
      // may wait for room first, or not): the rest goes next time round,
      // after a little wait when the queue is full. And never more than
      // AHEAD_US ahead of the sample clock, whatever play() does: one that
      // takes everything at once would let this loop spin.
      queued += BoxEmu::get().play_audio(reinterpret_cast<const uint8_t*>(s_audioStereo) + queued, CHUNK_BYTES - queued);
      if (queued < CHUNK_BYTES) {
        vTaskDelay(pdMS_TO_TICKS(3));
      } else {
        clockUs += CHUNK_US;
        const int64_t now = esp_timer_get_time();
        if (clockUs < now) {
          clockUs = now; // (behind: the sound ran dry)
        } else if (clockUs - now > AHEAD_US) {
          vTaskDelay(pdMS_TO_TICKS((clockUs - now - AHEAD_US) / 1000 + 1));
        }
      }
#else
      // play_audio queues what fits and returns the count; the I2S stream
      // buffer drains at the sample rate, so wait a little when it is full
      // (the BSP's play_audio returns the count; BoxEmu's wrapper discards it)
      queued += BoxEmu::Bsp::get().play_audio(reinterpret_cast<const uint8_t*>(s_audioStereo) + queued, CHUNK_BYTES - queued);
      if (queued < CHUNK_BYTES) {
        vTaskDelay(pdMS_TO_TICKS(3));
      }
#endif
    }
    s_audioTaskDone = true;
    parkTask();
  }

  // Wait for a task to park itself after being asked to stop.
  bool waitFor(std::atomic<bool>& flag, int maxMs) {
    for (int waited = 0; waited < maxMs && !flag; waited += 5) {
      vTaskDelay(pdMS_TO_TICKS(5));
    }
    return flag;
  }
}

// femto8's main.c (not built) defines this for the version dialog
extern "C" const char* femto8_version = "1.0.00";

// ---- femto8 platform hooks (p8_espbox.h) -----------------------------------

extern "C" uint8_t* p8_espbox_frame_begin(void) {
  return s_frames[s_frameIndex];
}

extern "C" void p8_espbox_frame_end(void) {
  const uint8_t* frame = s_frames[s_frameIndex];
  s_frameIndex = (s_frameIndex + 1) % NUM_FRAMES;
  s_lastFrame = frame;
  s_framesPresented++;
  if (!s_paused) {
    BoxEmu::get().push_frame(frame);
  }
}

extern "C" int p8_espbox_display_ready(void) {
  // Only the cart task pushes frames, so a free slot now is still free at the
  // end of this frame. While the emulator menu has the cart paused, frames are
  // not pushed anyway (a save/load runs the cart for one frame in that state).
  if (s_paused || BoxEmu::get().frame_slot_free()) {
    return 1;
  }
  s_framesSkipped++;
  return 0;
}

extern "C" uint16_t p8_espbox_buttons(void) {
  // the emulator menu owns the pad while the cart is paused (a save/load
  // runs the cart for one frame in that state)
  if (s_paused) {
    return 0;
  }
  // latched: a tap between two of the cart's polls (slow carts run at 10 fps)
  // still registers as a press on the next poll, so btnp() fires
  const GamepadState state = BoxEmu::get().gamepad_state_latched();
  if (s_inputGate) {
    if (state.buttons != 0) {
      return 0;
    }
    s_inputGate = false;
  }
  // PICO-8: left right up down O X; pause opens PICO-8's own menu
  uint16_t mask = 0;
  if (state.left)  mask |= BUTTON_MASK_LEFT;
  if (state.right) mask |= BUTTON_MASK_RIGHT;
  if (state.up)    mask |= BUTTON_MASK_UP;
  if (state.down)  mask |= BUTTON_MASK_DOWN;
  if (state.a || state.y) mask |= BUTTON_MASK_ACTION1; // O
  if (state.b || state.x) mask |= BUTTON_MASK_ACTION2; // X
  if (state.start && !state.select) mask |= BUTTON_MASK_PAUSE;
  return mask;
}

extern "C" void p8_espbox_pump(void) {
  // the emulator menu holds the cart here (the Lua VM is at a safe point);
  // a pending save/load lets it run on to the end of the frame first
  while (s_paused && !s_stopRequested && s_stateOp == StateOp::None) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (s_stopRequested) {
    p8_quit(); // longjmps out of the interpreter; p8_run() returns
  }
}

extern "C" void p8_espbox_frame_boundary(void) {
  const StateOp op = s_stateOp;
  if (op == StateOp::None) {
    return;
  }
  s_stateOpResult = (op == StateOp::Save) ? p8_state_save(s_statePath.c_str()) : p8_state_load(s_statePath.c_str());
  s_stateOp = StateOp::None;
  s_stateOpDone = true;
}

// Ask the cart task to save/load at its next frame boundary and wait for it.
// Called from the emulator task while the menu has the cart paused.
static bool runStateOp(StateOp op, std::string_view path) {
  if (!s_initialized || s_quit || path.empty()) {
    return false;
  }
  s_statePath = std::string(path);
  s_stateOpDone = false;
  s_stateOp = op;
  // a frame plus the file I/O; a cart stuck in its own pause menu never
  // reaches the boundary, so give up eventually
  if (!waitFor(s_stateOpDone, 15000)) {
    fmt::print("[PICO8] {} state: the cart did not reach a frame boundary\n", op == StateOp::Save ? "save" : "load");
    s_stateOp = StateOp::None;
    return false;
  }
  return s_stateOpResult == 0;
}

// ---- emulator API -----------------------------------------------------------

void init_pico8(const std::string& rom_filename, uint8_t* romdata, size_t rom_data_size) {
  (void)romdata; (void)rom_data_size;
  if (s_initialized) {
    return;
  }
  s_cartPath = rom_filename;
  s_quit = false;
  s_paused = false;
  s_stopRequested = false;
  s_cartTaskDone = false;
  s_audioTaskDone = false;
  s_lastFrame = nullptr;
  s_frameIndex = 0;
  s_framesPresented = s_lastPresented = s_framesAtReport = 0;
  s_framesSkipped = s_skippedAtReport = 0;
  s_lastFrameUs = s_lastReportUs = esp_timer_get_time();
  logMemory("before init");

  resetStatics();

  auto& box = BoxEmu::get();
  // two index frames in frame_buffer0 (it is far bigger than 2 x 16KB)
  for (int i = 0; i < NUM_FRAMES; i++) {
    s_frames[i] = box.frame_buffer0() + i * FRAME_BYTES;
  }
  memset(s_frames[0], 0, NUM_FRAMES * FRAME_BYTES);
  box.native_size(P8_W, P8_H);
  box.palette(m_colors, 32);

  if (!s_audioMutex) {
    s_audioMutex = makeLock();
  }
  s_audioMono = (int16_t*)heap_caps_malloc(AUDIO_CHUNK * sizeof(int16_t), P8_FAST_CAPS);
  s_audioStereo = (int16_t*)heap_caps_malloc(AUDIO_CHUNK * 2 * sizeof(int16_t), P8_FAST_CAPS);
#if defined(EMU_SDK_CORE_BUILD)
  // (the SDK allocates the tasks' stacks: P8_STACK_KIND)
  if (!s_audioMono || !s_audioStereo || !s_audioMutex) {
    fmt::print("[PICO8] ERROR: out of internal memory\n");
    heap_caps_free(s_audioMono); s_audioMono = nullptr;
    heap_caps_free(s_audioStereo); s_audioStereo = nullptr;
    s_quit = true;
    return;
  }
#else
  s_cartStack = (StackType_t*)heap_caps_malloc(CART_TASK_STACK, P8_STACK_CAPS);
  // (a task control block must be internal: FreeRTOS reaches it from contexts
  // where PSRAM may not be)
  s_cartTcb = (StaticTask_t*)heap_caps_malloc(sizeof(StaticTask_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!s_audioMono || !s_audioStereo || !s_cartStack || !s_cartTcb || !s_audioMutex) {
    fmt::print("[PICO8] ERROR: out of internal memory\n");
    heap_caps_free(s_audioMono); s_audioMono = nullptr;
    heap_caps_free(s_audioStereo); s_audioStereo = nullptr;
    heap_caps_free(s_cartStack); s_cartStack = nullptr;
    heap_caps_free(s_cartTcb); s_cartTcb = nullptr;
    s_quit = true;
    return;
  }
#endif

  s_emuTaskPrio = uxTaskPriorityGet(nullptr);
  vTaskPrioritySet(nullptr, EMU_TASK_PRIO_WHILE_RUNNING);

  // the interpreter's small objects come from internal SRAM first: leave the
  // emulator (menu, display path, SD) a reserve and hand Lua the rest
  {
    constexpr size_t INTERNAL_RESERVE = 48 * 1024;
    // (the memory the slabs come from: on the P4 not the LP SRAM, see P8_FAST_CAPS)
    const size_t freeInternal = heap_caps_get_free_size(P8_FAST_CAPS);
    const size_t budget = freeInternal > INTERNAL_RESERVE ? freeInternal - INTERNAL_RESERVE : 0;
    p8_lua_alloc_set_internal_budget(budget);
    fmt::print("[PICO8] Lua internal-SRAM budget {} B\n", budget);
  }
  box.audio_sample_rate(SAMPLE_RATE);
  // as in resume: drain the global press latch (launcher navigation, a previous
  // core's session) so the cart's first poll does not replay released presses,
  // and gate the button that launched the cart until it is let go
  s_inputGate = true;
  (void)box.gamepad_state_latched();
  s_audioRun = true;
  // the cart on core 0 (with the emulator loop, which outranks it), audio on core 1
#if defined(EMU_SDK_CORE_BUILD)
  // (the SDK's priorities are relative to the caller's, set just above)
  s_cartTask = emu::sdk::task::start("pico8", cartTask, nullptr, CART_TASK_STACK,
                                     int32_t(CART_TASK_PRIO) - int32_t(EMU_TASK_PRIO_WHILE_RUNNING), 0, P8_STACK_KIND);
  s_audioTask = emu::sdk::task::start("pico8_snd", audioTask, nullptr, 4096,
                                      6 - int32_t(EMU_TASK_PRIO_WHILE_RUNNING), 1, P8_STACK_KIND);
  if (!s_audioTask) {
#else
  s_cartTask = xTaskCreateStaticPinnedToCore(cartTask, "pico8", CART_TASK_STACK, nullptr, CART_TASK_PRIO,
                                             s_cartStack, s_cartTcb, 0);
  if (xTaskCreatePinnedToCoreWithCaps(audioTask, "pico8_snd", 4096, nullptr, 6, &s_audioTask, 1, P8_STACK_CAPS) !=
      pdPASS) {
#endif
    s_audioTask = nullptr;
    s_audioRun = false;
    s_audioTaskDone = true;
  }
  if (!s_cartTask) {
    fmt::print("[PICO8] ERROR: could not start the cart task\n");
    s_quit = true;
    s_cartTaskDone = true;
  }
  s_initialized = true;
  logMemory("after init");
  reset_frame_time();
}

void reset_pico8() {
  // deinit does not touch s_cartPath, but init takes it by reference: copy first
  const std::string cart(s_cartPath);
  deinit_pico8();
  init_pico8(cart, nullptr, 0);
}

void run_pico8_rom() {
  if (!s_initialized || s_quit) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    return;
  }
  const int64_t now = esp_timer_get_time();
  const unsigned presented = s_framesPresented;
  if (presented != s_lastPresented) {
    update_frame_time((now - s_lastFrameUs) / (presented - s_lastPresented));
    s_lastPresented = presented;
    s_lastFrameUs = now;
  }
  if (now - s_lastReportUs > 5000000) {
    size_t luaSmall = 0, luaLarge = 0, luaInternal = 0;
    p8_lua_alloc_stats(&luaSmall, &luaLarge, &luaInternal);
    const unsigned skipped = s_framesSkipped;
    fmt::print("[PICO8] {:.1f} fps, skipped {} (display busy), free internal {} B, PSRAM {} B, lua small {} B large {} B (internal slabs {} B)\n",
               (presented - s_framesAtReport) * 1000000.0 / double(now - s_lastReportUs),
               skipped - s_skippedAtReport,
               heap_caps_get_free_size(MALLOC_CAP_INTERNAL), heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
               luaSmall, luaLarge, luaInternal);
    s_skippedAtReport = skipped;
#ifdef PICO8_PROFILE
    {
      // cycles spent in the PICO-8 API since the last report, by function;
      // the rest of the wall time is the Lua interpreter (and our flip)
      const double elapsedCycles = double(now - s_lastReportUs) * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
      uint64_t apiTotal = 0;
      int order[PICO8_PROF_MAX_REPORT];
      int n = 0;
      for (int i = 0; i < pico8_prof_count; i++) {
        apiTotal += pico8_prof[i].cycles;
        if (pico8_prof[i].cycles == 0) continue;
        if (n < PICO8_PROF_MAX_REPORT) { order[n++] = i; }
        else {
          int minIdx = 0;
          for (int k = 1; k < n; k++) if (pico8_prof[order[k]].cycles < pico8_prof[order[minIdx]].cycles) minIdx = k;
          if (pico8_prof[i].cycles > pico8_prof[order[minIdx]].cycles) order[minIdx] = i;
        }
      }
      for (int a = 0; a < n; a++) for (int b = a + 1; b < n; b++)
        if (pico8_prof[order[b]].cycles > pico8_prof[order[a]].cycles) std::swap(order[a], order[b]);
      std::string line = fmt::format("[PICO8] profile: lua {:.0f}k loops+calls/s, gc {:.0f}%/{} steps, api {:.0f}% ",
                                     double(pico8_prof_hooks) * P8_LUA_PUMP_EVERY / (double(now - s_lastReportUs) / 1e6) / 1e3,
                                     100.0 * double(pico8_prof_gc_cycles) / elapsedCycles, pico8_prof_gc_steps,
                                     100.0 * double(apiTotal) / elapsedCycles);
      pico8_prof_gc_cycles = pico8_prof_gc_steps = pico8_prof_hooks = 0;
      for (int a = 0; a < n; a++) {
        const auto& e = pico8_prof[order[a]];
        line += fmt::format("{} {:.0f}%/{} cpi {:.1f} ", e.name, 100.0 * double(e.cycles) / elapsedCycles, e.calls,
                            e.instrs ? double(e.cycles) / e.instrs : 0.0);
      }
      fmt::print("{}\n", line);
      for (int i = 0; i < pico8_prof_count; i++) { pico8_prof[i].cycles = 0; pico8_prof[i].calls = 0; pico8_prof[i].instrs = 0; }
      {
        extern uint32_t pico8_prof_upd_cyc, pico8_prof_upd_max, pico8_prof_draw_cyc, pico8_prof_draw_max,
            pico8_prof_render_cyc, pico8_prof_render_max, pico8_prof_ticks, pico8_prof_draws,
            pico8_prof_slow_ticks, pico8_prof_lag_skips, pico8_prof_gc_max, pico8_prof_upd_ins, pico8_prof_draw_ins;
        const double us = 1.0 / CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
        const double t = pico8_prof_ticks ? pico8_prof_ticks : 1, dr = pico8_prof_draws ? pico8_prof_draws : 1;
        fmt::print("[PICO8] ticks {} draws {} (lag skips {}), over a frame {}; update avg {:.0f} max {:.0f} us, "
                   "draw avg {:.0f} max {:.0f} us, render avg {:.0f} max {:.0f} us, gc step max {:.0f} us; cpi update {:.2f} draw {:.2f}\n",
                   pico8_prof_ticks, pico8_prof_draws, pico8_prof_lag_skips, pico8_prof_slow_ticks,
                   pico8_prof_upd_cyc * us / t, pico8_prof_upd_max * us, pico8_prof_draw_cyc * us / dr,
                   pico8_prof_draw_max * us, pico8_prof_render_cyc * us / dr, pico8_prof_render_max * us,
                   pico8_prof_gc_max * us,
                   pico8_prof_upd_ins ? double(pico8_prof_upd_cyc) / pico8_prof_upd_ins : 0.0,
                   pico8_prof_draw_ins ? double(pico8_prof_draw_cyc) / pico8_prof_draw_ins : 0.0);
        pico8_prof_gc_max = pico8_prof_upd_ins = pico8_prof_draw_ins = 0;
        pico8_prof_upd_cyc = pico8_prof_upd_max = pico8_prof_draw_cyc = pico8_prof_draw_max = 0;
        pico8_prof_render_cyc = pico8_prof_render_max = pico8_prof_ticks = pico8_prof_draws = 0;
        pico8_prof_slow_ticks = pico8_prof_lag_skips = 0;
      }
    }
#endif
    s_lastReportUs = now;
    s_framesAtReport = presented;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(8));
}

bool pico8_quit_requested() {
  return s_quit;
}

void pause_pico8_tasks() {
  if (!s_initialized || s_paused) {
    return;
  }
  // the cart parks itself in the pump at the next Lua hook (a few ms at most);
  // audio stops on its next chunk
  s_paused = true;
  audio_pause();
  vTaskDelay(pdMS_TO_TICKS(30));
}

void resume_pico8_tasks() {
  if (!s_initialized || !s_paused) {
    return;
  }
  // the menu overwrote the screen and palette
  auto& box = BoxEmu::get();
  box.palette(m_colors, 32);
  if (const uint8_t* frame = s_lastFrame) {
    box.push_frame(frame);
  }
  audio_resume();
  s_inputGate = true;
  // the press latch is global and accumulates since boot (menu navigation, a
  // previous core's session): drain it so the cart's first poll sees only
  // what is pressed now, which the gate above then holds until released
  (void)BoxEmu::get().gamepad_state_latched();
  s_paused = false;
}

void load_pico8(std::string_view save_path, int save_slot) {
  if (save_slot < 0) {
    return;
  }
  runStateOp(StateOp::Load, save_path);
}

void save_pico8(std::string_view save_path, int save_slot) {
  if (save_slot < 0) {
    return;
  }
  runStateOp(StateOp::Save, save_path);
}

bool pico8_save_state(std::string_view path) {
  return runStateOp(StateOp::Save, path);
}

bool pico8_load_state(std::string_view path) {
  return runStateOp(StateOp::Load, path);
}

std::span<uint8_t> get_pico8_video_buffer() {
  // RGB565 copy of the last frame (for the pause screenshot) in frame_buffer1
  uint16_t* dst = reinterpret_cast<uint16_t*>(BoxEmu::get().frame_buffer1());
  const uint8_t* frame = s_lastFrame;
  if (!frame || !dst) {
    return std::span<uint8_t>();
  }
  for (size_t i = 0; i < FRAME_BYTES; i++) {
    dst[i] = m_colors[frame[i] & 0x1f];
  }
  return std::span<uint8_t>(reinterpret_cast<uint8_t*>(dst), FRAME_BYTES * sizeof(uint16_t));
}

void deinit_pico8() {
  if (!s_initialized) {
    return;
  }
  s_initialized = false;
  // whatever happens below, the audio task must not touch femto8's memory
  s_audioReady = false;

  // ask the cart to unwind; the pump handles it at the next Lua hook, and
  // p8_run() then returns through p8_shutdown()
  s_stopRequested = true;
  s_paused = false;
  if (!waitFor(s_cartTaskDone, 2000)) {
    // wedged outside the Lua VM (the pump never ran): show where, then kill it.
    // femto8's buffers leak in this case (p8_shutdown never runs).
#if CONFIG_IDF_TARGET_ARCH_XTENSA
    fmt::print("[PICO8] cart task did not stop; where it is stuck:\n");
    esp_backtrace_print_all_tasks(16); // declared for RISC-V too, but not implemented there
#else
    fmt::print("[PICO8] cart task did not stop\n");
#endif
  }
#if defined(EMU_SDK_CORE_BUILD)
  // a task that ended returns (join frees it); one still stuck is killed
  if (s_cartTask) {
    if (s_cartTaskDone) {
      emu::sdk::task::join(s_cartTask);
    } else {
      emu::sdk::task::kill(s_cartTask);
    }
    s_cartTask = nullptr;
  }
  s_audioRun = false;
  if (s_audioTask) {
    if (waitFor(s_audioTaskDone, 500)) {
      emu::sdk::task::join(s_audioTask);
    } else {
      emu::sdk::task::kill(s_audioTask);
    }
    s_audioTask = nullptr;
  }
#else
  if (s_cartTask) {
    vTaskDelete(s_cartTask);
    s_cartTask = nullptr;
  }
  s_audioRun = false;
  waitFor(s_audioTaskDone, 500);
  if (s_audioTask) {
    // it parks itself once done (done is set just before): then free it
    for (int i = 0; i < 100 && eTaskGetState(s_audioTask) != eSuspended; i++) {
      vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (eTaskGetState(s_audioTask) == eSuspended) {
      vTaskDeleteWithCaps(s_audioTask);
    }
    s_audioTask = nullptr;
  }
  vTaskDelay(pdMS_TO_TICKS(5));
  heap_caps_free(s_cartStack); s_cartStack = nullptr;
  heap_caps_free(s_cartTcb); s_cartTcb = nullptr;
#endif
  heap_caps_free(s_audioMono); s_audioMono = nullptr;
  heap_caps_free(s_audioStereo); s_audioStereo = nullptr;
  if (s_audioMutex) {
    destroyLock(s_audioMutex);
    s_audioMutex = nullptr;
  }
  s_lastFrame = nullptr;
  for (int i = 0; i < NUM_FRAMES; i++) {
    s_frames[i] = nullptr;
  }

  // femto8 is gone: its statics can be put back for the next launch
  resetStatics();

  BoxEmu::get().audio_sample_rate(48000);
  vTaskPrioritySet(nullptr, s_emuTaskPrio);
  logMemory("after deinit");
}
