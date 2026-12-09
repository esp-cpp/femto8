/*
 * p8_lua.h
 *
 *  Created on: Dec 13, 2023
 *      Author: bbaker
 */

#ifndef P8_LUA_H
/* the event pump (pause, quit) runs every this many loop back-edges and Lua
 * calls: about as often as the 3000 instructions it used to count (Cattle
 * Crisis runs ~19 instructions per back-edge or call) */
#define P8_LUA_PUMP_EVERY 150
#ifdef PICO8_PROFILE
#include <stdint.h>
typedef struct { const char *name; uint32_t cycles; uint32_t calls; uint32_t instrs; } pico8_prof_entry_t;
/* retired instructions (RISC-V minstret; 0 elsewhere): cycles / instructions
 * tells cache stalls from work */
static inline uint32_t p8_instret(void)
{
#if defined(__riscv)
    uint32_t v;
    __asm__ volatile("csrr %0, minstret" : "=r"(v));
    return v;
#else
    return 0;
#endif
}
extern pico8_prof_entry_t pico8_prof[];
extern int pico8_prof_count;
#endif
#define P8_LUA_H

#include <stdint.h>
#include <stdbool.h>

int lua_load_api();
int lua_shutdown_api();
void lua_print_error();
int lua_init_script(const char *file_name, const char *script);
int lua_call_function(const char *name, int ret);
int lua_update();
int lua_draw();
int lua_init();
bool lua_has_main_loop_callbacks();
void lua_get_error(const char **err_type, char *err, int err_size, const char **filename, int *lineno);

extern char m_str_buffer[256];

#endif
