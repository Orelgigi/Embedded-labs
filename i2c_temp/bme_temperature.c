#include <fcntl.h>
#include <stdio.h>
#include <stdint.h>
#include <time.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <i2c/smbus.h>

#define I2C_BUS     "/dev/i2c-1"
#define BME_ADDRESS 0x76

#define REG_ID     0xD0
#define REG_RESET  0xE0
#define REG_CALIB  0x88
#define REG_STATUS 0xF3
#define REG_MEAS   0xF4
#define REG_TEMP   0xFA

static int delay_10ms(void)
{
    struct timespec delay = {0, 10000000};
    return nanosleep(&delay, NULL);
}

static int signed16(const uint8_t *p)
{
    int value = p[0] | (p[1] << 8);
    if (value >= 32768)
        value -= 65536;
    return value;
}

static int read_temperature(int fd, double *temperature)
{
    uint8_t cal[6], raw[3];

    /* Reset disables pressure, humidity and filtering by default. */
    if (i2c_smbus_read_byte_data(fd, REG_ID) != 0x60) {
        fprintf(stderr, "Cannot identify BME280\n");
        return -1;
    }
    if (i2c_smbus_write_byte_data(fd, REG_RESET, 0xB6) < 0 || delay_10ms() < 0)
        return -1;
    if (i2c_smbus_read_byte_data(fd, REG_STATUS) != 0)
        return -1;

    /* Read the three factory calibration values. */
    if (i2c_smbus_read_i2c_block_data(fd, REG_CALIB, 6, cal) != 6)
        return -1;
    unsigned int t1 = cal[0] | (cal[1] << 8);
    int t2 = signed16(cal + 2);
    int t3 = signed16(cal + 4);

    /* Start one temperature-only measurement and wait 10 ms. */
    if (i2c_smbus_write_byte_data(fd, REG_MEAS, 0x21) < 0 || delay_10ms() < 0)
        return -1;

    /* Read and combine the three temperature bytes. */
    if (i2c_smbus_read_i2c_block_data(fd, REG_TEMP, 3, raw) != 3)
        return -1;
    unsigned int adc = (raw[0] << 12) | (raw[1] << 4) | (raw[2] >> 4);
    if (adc == 0x80000)
        return -1;

    /* Bosch temperature compensation formula, datasheet section 8.1. */
    double var1 = (adc / 16384.0 - t1 / 1024.0) * t2;
    double delta = adc / 131072.0 - t1 / 8192.0;
    double var2 = delta * delta * t3;
    *temperature = (var1 + var2) / 5120.0;
    return 0;
}

int main(void)
{
    double temperature;
    int fd = open(I2C_BUS, O_RDWR);
    if (fd < 0) {
        perror("open I2C");
        return 1;
    }
    if (ioctl(fd, I2C_SLAVE, BME_ADDRESS) < 0) {
        perror("I2C_SLAVE");
        close(fd);
        return 1;
    }

    int result = read_temperature(fd, &temperature);
    if (result == 0)
        printf("Temperature: %.2f C\n", temperature);
    else
        fprintf(stderr, "BME280 read failed\n");

    close(fd);
    return result == 0 ? 0 : 1;
}
