#include "gc9a01.h"
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"

#define LCD_SPI  spi1
#define LCD_CLK  10
#define LCD_DIN  11
#define LCD_CS    9
#define LCD_DC    8
#define LCD_RST  12
#define LCD_BL   25

static int dma_ch;
static dma_channel_config dma_cfg;

static void cmd(uint8_t c) {
    gpio_put(LCD_DC, 0);
    gpio_put(LCD_CS, 0);
    spi_write_blocking(LCD_SPI, &c, 1);
    gpio_put(LCD_CS, 1);
}

static void dat(uint8_t d) {
    gpio_put(LCD_DC, 1);
    gpio_put(LCD_CS, 0);
    spi_write_blocking(LCD_SPI, &d, 1);
    gpio_put(LCD_CS, 1);
}

static void set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    cmd(0x2A);
    dat(x0 >> 8); dat(x0 & 0xFF);
    dat(x1 >> 8); dat(x1 & 0xFF);
    cmd(0x2B);
    dat(y0 >> 8); dat(y0 & 0xFF);
    dat(y1 >> 8); dat(y1 & 0xFF);
    cmd(0x2C);
}

void gc9a01_init(void) {
    gpio_init(LCD_DC);  gpio_set_dir(LCD_DC,  GPIO_OUT);
    gpio_init(LCD_CS);  gpio_set_dir(LCD_CS,  GPIO_OUT);
    gpio_init(LCD_RST); gpio_set_dir(LCD_RST, GPIO_OUT);
    gpio_init(LCD_BL);  gpio_set_dir(LCD_BL,  GPIO_OUT);
    gpio_put(LCD_CS,  1);
    gpio_put(LCD_BL,  1);

    spi_init(LCD_SPI, 62500000);
    gpio_set_function(LCD_CLK, GPIO_FUNC_SPI);
    gpio_set_function(LCD_DIN, GPIO_FUNC_SPI);

    gpio_put(LCD_RST, 0); sleep_ms(10);
    gpio_put(LCD_RST, 1); sleep_ms(120);

    // GC9A01 initialisation sequence (Waveshare RP2040-LCD-1.28)
    cmd(0xEF);
    cmd(0xEB); dat(0x14);
    cmd(0xFE);
    cmd(0xEF);
    cmd(0xEB); dat(0x14);
    cmd(0x84); dat(0x40);
    cmd(0x85); dat(0xFF);
    cmd(0x86); dat(0xFF);
    cmd(0x87); dat(0xFF);
    cmd(0x88); dat(0x0A);
    cmd(0x89); dat(0x21);
    cmd(0x8A); dat(0x00);
    cmd(0x8B); dat(0x80);
    cmd(0x8C); dat(0x01);
    cmd(0x8D); dat(0x01);
    cmd(0x8E); dat(0xFF);
    cmd(0x8F); dat(0xFF);
    cmd(0xB6); dat(0x00); dat(0x00);
    cmd(0x36); dat(0x18);   // MADCTL: MV+ML+BGR
    cmd(0x3A); dat(0x05);   // COLMOD: RGB565
    cmd(0x90); dat(0x08); dat(0x08); dat(0x08); dat(0x08);
    cmd(0xBD); dat(0x06);
    cmd(0xBC); dat(0x00);
    cmd(0xFF); dat(0x60); dat(0x01); dat(0x04);
    cmd(0xC3); dat(0x13);
    cmd(0xC4); dat(0x13);
    cmd(0xC9); dat(0x22);
    cmd(0xBE); dat(0x11);
    cmd(0xE1); dat(0x10); dat(0x0E);
    cmd(0xDF); dat(0x21); dat(0x0C); dat(0x02);
    cmd(0xF0); dat(0x45); dat(0x09); dat(0x08); dat(0x08); dat(0x26); dat(0x2A);
    cmd(0xF1); dat(0x43); dat(0x70); dat(0x72); dat(0x36); dat(0x37); dat(0x6F);
    cmd(0xF2); dat(0x45); dat(0x09); dat(0x08); dat(0x08); dat(0x26); dat(0x2A);
    cmd(0xF3); dat(0x43); dat(0x70); dat(0x72); dat(0x36); dat(0x37); dat(0x6F);
    cmd(0xED); dat(0x1B); dat(0x0B);
    cmd(0xAE); dat(0x77);
    cmd(0xCD); dat(0x63);
    cmd(0x70); dat(0x07); dat(0x07); dat(0x04); dat(0x0E); dat(0x0F);
               dat(0x09); dat(0x07); dat(0x08); dat(0x03);
    cmd(0xE8); dat(0x34);
    cmd(0x62); dat(0x18); dat(0x0D); dat(0x71); dat(0xED); dat(0x70); dat(0x70);
               dat(0x18); dat(0x0F); dat(0x71); dat(0xEF); dat(0x70); dat(0x70);
    cmd(0x63); dat(0x18); dat(0x11); dat(0x71); dat(0xF1); dat(0x70); dat(0x70);
               dat(0x18); dat(0x13); dat(0x71); dat(0xF3); dat(0x70); dat(0x70);
    cmd(0x64); dat(0x28); dat(0x29); dat(0xF1); dat(0x01); dat(0xF1); dat(0x00); dat(0x07);
    cmd(0x66); dat(0x3C); dat(0x00); dat(0xCD); dat(0x67); dat(0x45); dat(0x45);
               dat(0x10); dat(0x00); dat(0x00); dat(0x00);
    cmd(0x67); dat(0x00); dat(0x3C); dat(0x00); dat(0x00); dat(0x00); dat(0x01);
               dat(0x54); dat(0x10); dat(0x32); dat(0x98);
    cmd(0x74); dat(0x10); dat(0x85); dat(0x80); dat(0x00); dat(0x00); dat(0x4E); dat(0x00);
    cmd(0x98); dat(0x3E); dat(0x07);
    cmd(0x35); dat(0x00);
    cmd(0x21);          // Display inversion on
    cmd(0x11);          // Sleep out
    sleep_ms(120);
    cmd(0x29);          // Display on
    sleep_ms(20);

    // DMA channel for framebuffer transfers
    dma_ch = dma_claim_unused_channel(true);
    dma_cfg = dma_channel_get_default_config(dma_ch);
    channel_config_set_transfer_data_size(&dma_cfg, DMA_SIZE_8);
    channel_config_set_dreq(&dma_cfg, spi_get_dreq(LCD_SPI, true));
    channel_config_set_read_increment(&dma_cfg, true);
    channel_config_set_write_increment(&dma_cfg, false);
}

void gc9a01_flush(const uint16_t *buf) {
    set_window(0, 0, LCD_W - 1, LCD_H - 1);
    gpio_put(LCD_DC, 1);
    gpio_put(LCD_CS, 0);
    dma_channel_configure(dma_ch, &dma_cfg,
        &spi_get_hw(LCD_SPI)->dr,
        buf,
        LCD_W * LCD_H * 2,
        true);
}

void gc9a01_wait(void) {
    dma_channel_wait_for_finish_blocking(dma_ch);
    while (spi_is_busy(LCD_SPI));
    gpio_put(LCD_CS, 1);
}
