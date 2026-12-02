#include "gyro.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"

#define GYRO_I2C       i2c0
#define GYRO_SDA       4
#define GYRO_SCL       5
#define LSM6DSO_ADDR   0x6B
#define REG_WHO_AM_I   0x0F
#define REG_CTRL2_G    0x11
#define REG_CTRL3_C    0x12
#define REG_OUTZ_L_G   0x26
#define MDPS_PER_LSB   17.5f      /* +-500 deg/s full scale */
#define TIMEOUT_US     2000

static bool ready;

static bool write_reg(uint8_t reg, uint8_t value)
{
    uint8_t b[2] = { reg, value };
    return i2c_write_timeout_us(GYRO_I2C, LSM6DSO_ADDR, b, 2, false, TIMEOUT_US) == 2;
}

static bool read_regs(uint8_t reg, uint8_t *dst, int n)
{
    return i2c_write_timeout_us(GYRO_I2C, LSM6DSO_ADDR, &reg, 1, true, TIMEOUT_US) == 1 &&
           i2c_read_timeout_us(GYRO_I2C, LSM6DSO_ADDR, dst, n, false, TIMEOUT_US) == n;
}

bool gyro_init(void)
{
    i2c_init(GYRO_I2C, 400 * 1000);
    gpio_set_function(GYRO_SDA, GPIO_FUNC_I2C);
    gpio_set_function(GYRO_SCL, GPIO_FUNC_I2C);
    uint8_t who = 0;
    ready = read_regs(REG_WHO_AM_I, &who, 1) && who == 0x6C &&
            write_reg(REG_CTRL3_C, 0x44) &&          /* BDU: both bytes from the same sample; auto-increment */
            write_reg(REG_CTRL2_G, 0x54);            /* ODR 208 Hz, FS +-500 deg/s */
    return ready;
}

bool gyro_read_dps(float *z_dps)
{
    uint8_t b[2];
    if (!ready || !read_regs(REG_OUTZ_L_G, b, 2)) return false;
    *z_dps = (int16_t)(b[0] | (b[1] << 8)) * (MDPS_PER_LSB / 1000.0f);
    return true;
}
