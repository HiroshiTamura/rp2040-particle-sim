#include "qmi8658.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define IMU_I2C   i2c1
#define IMU_SDA   6
#define IMU_SCL   7
#define IMU_ADDR  0x6B

// Register addresses
#define REG_WHO_AM_I  0x00
#define REG_CTRL1     0x02
#define REG_CTRL2     0x03   // Accelerometer ODR + FS
#define REG_CTRL3     0x04   // Gyroscope ODR + FS
#define REG_CTRL5     0x06
#define REG_CTRL7     0x08   // Sensor enable
#define REG_AX_L      0x35   // First accel output byte (6 bytes: AX_L..AZ_H)

static void imu_write(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    i2c_write_blocking(IMU_I2C, IMU_ADDR, buf, 2, false);
}

static void imu_read(uint8_t reg, uint8_t *dst, size_t len) {
    i2c_write_blocking(IMU_I2C, IMU_ADDR, &reg, 1, true);
    i2c_read_blocking(IMU_I2C, IMU_ADDR, dst, len, false);
}

bool qmi8658_init(void) {
    i2c_init(IMU_I2C, 400000);
    gpio_set_function(IMU_SDA, GPIO_FUNC_I2C);
    gpio_set_function(IMU_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(IMU_SDA);
    gpio_pull_up(IMU_SCL);

    sleep_ms(10);

    uint8_t id;
    imu_read(REG_WHO_AM_I, &id, 1);
    if (id != 0x05) return false;

    imu_write(REG_CTRL1, 0x40);  // I2C, address auto-increment, little-endian
    // Accel: 500 Hz ODR, ±16g (2048 LSB/g)
    imu_write(REG_CTRL2, 0x43);
    // Gyro: 500 Hz ODR, ±512 dps (not used by simulation, kept for consistency)
    imu_write(REG_CTRL3, 0x45);
    imu_write(REG_CTRL5, 0x06);
    imu_write(REG_CTRL7, 0x03);  // Enable accel + gyro

    sleep_ms(10);
    return true;
}

void qmi8658_read_accel(int16_t *ax, int16_t *ay, int16_t *az) {
    uint8_t buf[6];
    imu_read(REG_AX_L, buf, 6);
    if (ax) *ax = (int16_t)(buf[0] | (buf[1] << 8));
    if (ay) *ay = (int16_t)(buf[2] | (buf[3] << 8));
    if (az) *az = (int16_t)(buf[4] | (buf[5] << 8));
}
