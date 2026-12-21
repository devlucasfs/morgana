// Board support of the ESP32-C3 (llvm@esp32c3): the program is a component of an ESP-IDF project,
// so the IDF boots the chip (bootloader, clocks, watchdogs). app_main runs Carla's program; write()
// goes to the ROM's console (UART0), alloc() to the IDF's heap (calloc: zeroed memory, as mmap's, which
// the stdlib counts on).
#define CARLA_NO_MEM
#include "mem.h"

int __carla_start(void);
int esp_rom_output_tx_one_char(u8 c);
void *calloc(u32 n, u32 size);
void free(void *p);

volatile int __carla_exit_code;

void __carla_board_write(const u8 *data, u32 n) {
    for( u32 i = 0; i < n; i++ ) esp_rom_output_tx_one_char(data[i]);
}

void *__carla_board_alloc(u64 size) { return size >> 32 ? 0 : calloc(1, (u32)size); }

void __carla_board_free(void *p) { free(p); }

void app_main(void) { __carla_exit_code = __carla_start(); }
