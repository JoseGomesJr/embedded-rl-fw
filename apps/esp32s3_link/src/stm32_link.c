#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include "stm32_link.h"

static const struct device *uart = DEVICE_DT_GET(DT_CHOSEN(yb_link_uart));
static struct ybp_parser parser;
static struct stm32_state state;
static struct k_spinlock lock;
static K_SEM_DEFINE(new_state, 0, 1);
static K_MUTEX_DEFINE(tx_mutex);
static stm32_state_cb user_cb;
K_MSGQ_DEFINE(obs_q, sizeof(struct stm32_obs), 4, 4);

static int16_t dir_u16(const uint8_t *d)
{
	int v = sys_get_le16(&d[1]);

	return d[0] == 0xFF ? -v : v;
}

static void put_dir_u16(uint8_t *d, int16_t v)
{
	d[0] = v < 0 ? 0xFF : 0x00;
	sys_put_le16(v < 0 ? -v : v, &d[1]);
}

/* Roda na ISR: só copia os campos. */
static void handle(uint8_t id, const uint8_t *d, uint8_t len)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	switch (id) {
	case YBP_ID_OBS:
		if (len == YBP_OBS_LEN) {
			struct stm32_obs o = {
				.seq = sys_get_le16(&d[YBP_OBS_SEQ]),
				.angle_cdeg = sys_get_le16(&d[YBP_OBS_ANGLE]),
				.gyro = sys_get_le16(&d[YBP_OBS_GYRO]),
				.gz = sys_get_le16(&d[YBP_OBS_GZ]),
				.enc_l = sys_get_le16(&d[YBP_OBS_ENC_L]),
				.enc_r = sys_get_le16(&d[YBP_OBS_ENC_R]),
				.cnt_l = sys_get_le32(&d[YBP_OBS_CNT_L]),
				.cnt_r = sys_get_le32(&d[YBP_OBS_CNT_R]),
				.flags = d[YBP_OBS_FLAGS],
				.rx_cycles = k_cycle_get_32(),
			};

			(void)k_msgq_put(&obs_q, &o, K_NO_WAIT); /* cheia: ninguém consome */
		}
		break;
	case YBP_ID_STATE:
		if (len == 9) {
			state.angle_deg = (int16_t)sys_get_le16(&d[0]) / 100.0f;
			state.gyro = sys_get_le16(&d[2]);
			state.enc_l = sys_get_le16(&d[4]);
			state.enc_r = sys_get_le16(&d[6]);
			state.flags = d[8];
			state.seq++;
			state.uptime_ms = k_uptime_get();
			k_sem_give(&new_state);
		}
		break;
	case YBP_ID_SPEED:
		if (len == 6) {
			state.speed_l = dir_u16(&d[0]);
			state.speed_r = dir_u16(&d[3]);
		}
		break;
	case YBP_ID_IMU:
		if (len == 12) {
			for (int i = 0; i < 6; i++) {
				state.imu[i] = sys_get_le16(&d[2 * i]);
			}
		}
		break;
	case YBP_ID_BATTERY:
		if (len == 2) {
			state.battery_v = sys_get_le16(d) / 10.0f;
		}
		break;
	default:
		break;
	}
	k_spin_unlock(&lock, key);
}

static void uart_isr(const struct device *dev, void *user_data)
{
	uint8_t buf[64], id, len;
	const uint8_t *data;
	int n;

	uart_irq_update(dev);
	while (uart_irq_rx_ready(dev) && (n = uart_fifo_read(dev, buf, sizeof(buf))) > 0) {
		for (int i = 0; i < n; i++) {
			if (ybp_feed(&parser, buf[i], &id, &data, &len)) {
				handle(id, data, len);
			}
		}
	}
}

static void link_thread(void *a, void *b, void *c)
{
	struct stm32_state s;

	while (true) {
		k_sem_take(&new_state, K_FOREVER);
		stm32_state_cb cb = user_cb;

		if (cb) {
			stm32_link_get_state(&s);
			cb(&s);
		}
	}
}
K_THREAD_DEFINE(stm32_link_tid, 2048, link_thread, NULL, NULL, NULL, 2, 0, 0);

int stm32_link_init(void)
{
	if (!device_is_ready(uart)) {
		return -ENODEV;
	}
	uart_irq_callback_set(uart, uart_isr);
	uart_irq_rx_enable(uart);
	return 0;
}

static int send(uint8_t id, const uint8_t *data, uint8_t len)
{
	uint8_t f[YBP_MAX_FRAME];
	size_t n = ybp_encode(f, id, data, len);

	if (n == 0) {
		return -EINVAL;
	}
	/* frames curtos (<= 11 bytes, ~0,25 ms a 460800): polling basta */
	k_mutex_lock(&tx_mutex, K_FOREVER);
	for (size_t i = 0; i < n; i++) {
		uart_poll_out(uart, f[i]);
	}
	k_mutex_unlock(&tx_mutex);
	return 0;
}

int stm32_link_set_pwm(int16_t left, int16_t right)
{
	uint8_t d[4];

	sys_put_le16(left, &d[0]);
	sys_put_le16(right, &d[2]);
	return send(YBP_ID_MOTOR_PWM, d, sizeof(d));
}

int stm32_link_move(int16_t x, int16_t z)
{
	uint8_t d[6];

	put_dir_u16(&d[0], x);
	put_dir_u16(&d[3], z);
	return send(YBP_ID_MOVE, d, sizeof(d));
}

int stm32_link_beep(bool on)
{
	uint8_t d[2] = {on, 0};

	return send(YBP_ID_BEEP, d, sizeof(d));
}

int stm32_link_report(bool on)
{
	uint8_t d[2] = {on, 0};

	return send(YBP_ID_REPORT, d, sizeof(d));
}

void stm32_link_get_state(struct stm32_state *s)
{
	k_spinlock_key_t key = k_spin_lock(&lock);

	*s = state;
	k_spin_unlock(&lock, key);
}

int stm32_link_get_obs(struct stm32_obs *o, k_timeout_t timeout)
{
	return k_msgq_get(&obs_q, o, timeout);
}

void stm32_link_flush_obs(void)
{
	k_msgq_purge(&obs_q);
}

void stm32_link_set_callback(stm32_state_cb cb)
{
	user_cb = cb;
}
