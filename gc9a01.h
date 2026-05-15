#pragma once
#include <stdint.h>

// SPI1: CLK=10, DIN=11  /  Control: DC=8, CS=9, RST=12, BL=25
#define LCD_W  240
#define LCD_H  240

void gc9a01_init(void);

// Begin async DMA transfer of a full 240x240 RGB565 framebuffer.
// Pixels must be stored big-endian (use gc9a01_color() to build them).
// Call gc9a01_wait() before modifying the buffer or calling flush again.
void gc9a01_flush(const uint16_t *buf);
void gc9a01_wait(void);

// Pack r,g,b (0-255) into big-endian RGB565 ready for the framebuffer.
static inline uint16_t gc9a01_color(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = ((uint16_t)(r & 0xF8) << 8) | ((uint16_t)(g & 0xFC) << 3) | (b >> 3);
    return __builtin_bswap16(c);
}
