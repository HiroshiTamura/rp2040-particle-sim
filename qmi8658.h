#pragma once
#include <stdint.h>
#include <stdbool.h>

// I2C1: SDA=6, SCL=7  /  QMI8658A address 0x6B
bool qmi8658_init(void);

// Read raw 16-bit signed accelerometer values (NULL to skip an axis).
// At ±8g config: 1g = 4096 LSB.
void qmi8658_read_accel(int16_t *ax, int16_t *ay, int16_t *az);
