/* MPU6050 por registradores. Equivale ao que o DMP_Init original deixa ativo:
 * ±2000 dps, ±2 g, 200 Hz, DLPF 98 Hz. A INT de data-ready dá o tick de 5 ms. */
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include "app.h"

#define MPU_ADDR 0x68

static const struct i2c_dt_spec mpu = {.bus = DEVICE_DT_GET(DT_NODELABEL(i2c_mpu)), .addr = MPU_ADDR};
static const struct gpio_dt_spec irq = GPIO_DT_SPEC_GET(DT_NODELABEL(mpu_int), gpios);
static struct gpio_callback irq_cb;
static K_SEM_DEFINE(drdy, 0, 1);

static void on_irq(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	k_sem_give(&drdy);
}

int imu_init(void)
{
	static const uint8_t cfg[][2] = {
		{0x6B, 0x01}, /* PWR_MGMT_1: acorda, clock do PLL do giro X */
		{0x19, 4},    /* SMPLRT_DIV: 1 kHz / (1 + 4) = 200 Hz */
		{0x1A, 2},    /* CONFIG: DLPF 98 Hz */
		{0x1B, 0x18}, /* GYRO_CONFIG: ±2000 dps */
		{0x1C, 0x00}, /* ACCEL_CONFIG: ±2 g */
		{0x37, 0x00}, /* INT_PIN_CFG: ativo alto, push-pull, pulso 50 us */
		{0x38, 0x01}, /* INT_ENABLE: data ready */
	};
	uint8_t who;
	int err;

	if (!device_is_ready(mpu.bus) || !gpio_is_ready_dt(&irq)) {
		return -ENODEV;
	}
	/* Um reset da STM32 no meio de uma leitura deixa o MPU segurando o SDA: libera o
	 * barramento (pulsos de SCL) e tenta de novo. */
	for (int tries = 0;; tries++) {
		i2c_recover_bus(mpu.bus);
		err = i2c_reg_write_byte_dt(&mpu, 0x6B, 0x80); /* reset */
		k_msleep(100);
		err = err ?: i2c_reg_read_byte_dt(&mpu, 0x75, &who);
		if (!err && who == MPU_ADDR) {
			break;
		}
		if (tries == 2) {
			return err ?: -EIO;
		}
	}
	for (size_t i = 0; i < ARRAY_SIZE(cfg) && !err; i++) {
		err = i2c_reg_write_byte_dt(&mpu, cfg[i][0], cfg[i][1]);
	}
	err = err ?: gpio_pin_configure_dt(&irq, GPIO_INPUT);
	err = err ?: gpio_pin_interrupt_configure_dt(&irq, GPIO_INT_EDGE_TO_ACTIVE);
	gpio_init_callback(&irq_cb, on_irq, BIT(irq.pin));
	return err ?: gpio_add_callback_dt(&irq, &irq_cb);
}

int imu_wait(void)
{
	/* 20 ms sem INT = sensor parou; o chamador corta os motores */
	return k_sem_take(&drdy, K_MSEC(20));
}

int imu_read(struct imu_raw *r)
{
	uint8_t b[14]; /* ACCEL_XOUT_H .. GYRO_ZOUT_L, big-endian, temperatura no meio */
	int err = i2c_burst_read_dt(&mpu, 0x3B, b, sizeof(b));

	if (!err) {
		r->ax = sys_get_be16(&b[0]);
		r->ay = sys_get_be16(&b[2]);
		r->az = sys_get_be16(&b[4]);
		r->gx = sys_get_be16(&b[8]);
		r->gy = sys_get_be16(&b[10]);
		r->gz = sys_get_be16(&b[12]);
	}
	return err;
}
