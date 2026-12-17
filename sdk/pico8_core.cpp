// PICO-8 (femto8) as an emulator-SDK core: the port's own glue
// (../port/pico8.cpp, on emu-sdk's compat layer, with its SDK paths) behind
// emu::sdk::Core. The cart runs in a task of its own (femto8's p8_run() owns
// its main loop); run() paces the game's loop and notices a cart that ended.
#include <cstdio>
#include <string>

#include "box-emu.hpp"
#include "emu/sdk.hpp"
#include "pico8.hpp"

namespace sdk = emu::sdk;

namespace {

constexpr uint16_t kSize = 128;

class Pico8Core final : public sdk::Core {
public:
  sdk::Status start(const sdk::LaunchInfo &game) noexcept override {
    if (!game.rom_path || !*game.rom_path) {
      return sdk::Status::Unsupported;
    }
    BoxEmu::get().launch(game);
    init_pico8(game.rom_path, nullptr, 0);
    started_ = true;
    ended_ = false;
    return sdk::Status::Ok;
  }

  void run() noexcept override {
    run_pico8_rom();
    // a cart that ran to its end (or could not load): back to the game list
    if (pico8_quit_requested() && !ended_) {
      ended_ = true;
      sdk::host::end_game();
    }
  }

  void reset() noexcept override { reset_pico8(); }

  // (the cart runs on to its next frame boundary for these: the pause menu
  // has it parked, or it is running)
  bool save_state(const char *path) noexcept override { return path && *path && pico8_save_state(path); }

  bool load_state(const char *path) noexcept override {
    FILE *f = path && *path ? fopen(path, "rb") : nullptr;
    if (!f) {
      return false;
    }
    fclose(f);
    return pico8_load_state(path);
  }

  sdk::Frame frame() noexcept override {
    // the frames are 5-bit palette indices; the picture is their RGB565, in
    // frame buffer 1
    const auto buffer = get_pico8_video_buffer();
    if (buffer.empty()) {
      return {};
    }
    return {reinterpret_cast<const uint16_t *>(buffer.data()), kSize, kSize, kSize};
  }

  void paused(bool paused) noexcept override {
    if (paused) {
      pause_pico8_tasks();
    } else {
      resume_pico8_tasks();
    }
  }

  void stop() noexcept override {
    if (started_) {
      deinit_pico8();
      started_ = false;
    }
  }

private:
  bool started_ = false;
  bool ended_ = false;
};

Pico8Core s_core;

const sdk::CoreInfo s_info = {
    .size = sizeof(sdk::CoreInfo),
    .sdk_version = sdk::kVersion,
    .name = "pico8",
    .version = PICO8_CORE_VERSION,
    .save_extension = "_pico8.sav",
    .display_width = kSize,
    .display_height = kSize,
    .core = &s_core,
    .settings = nullptr,
    .setting_count = 0,
};

} // namespace

EMU_SDK_CORE(s_info)
