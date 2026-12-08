/* Link com a ESP32-S3 pela USART3: comandos chegam na ISR, a telemetria sai por
 * um ring buffer esvaziado pela ISR de TX. */
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/ring_buffer.h>
#include <ybproto.h>
#include "app.h"

#define EXT_TIMEOUT_MS 100
#define MM_PER_COUNT (CTRL_HZ / 1320.0f * 3.14159265f * 67) /* contagens/5 ms -> mm/s */

static const struct device *uart = DEVICE_DT_GET(DT_CHOSEN(yb_link_uart));
RING_BUF_DECLARE(tx_rb, 512);
static struct k_spinlock tx_lock;
static struct ybp_parser parser;
static atomic_t ext_pwm;      /* L nos 16 bits baixos, R nos altos */
static atomic_t ext_deadline; /* k_uptime_get_32() */
static atomic_t move;         /* X baixo, Z alto */
static atomic_t report;

static int16_t signed_u16(const uint8_t *d) /* dir 0x00/0xFF + módulo u16 */
{
	int v = sys_get_le16(&d[1]);

	return d[0] == 0xFF ? -v : v;
}

static void handle(uint8_t id, const uint8_t *d, uint8_t len)
{
	switch (id) {
	case YBP_ID_MOVE:
		if (len == 6) { /* mesma conversão do firmware de fábrica */
			int16_t x = CLAMP(signed_u16(&d[0]), -42, 42);
			int16_t z = -signed_u16(&d[3]);

			atomic_set(&move, (uint16_t)x | ((uint32_t)(uint16_t)z << 16));
		}
		break;
	case YBP_ID_REPORT:
		atomic_set(&report, len >= 1 && d[0]);
		break;
	case YBP_ID_BEEP:
		beep(len >= 1 && d[0]);
		break;
	case YBP_ID_MOTOR_PWM:
		if (len == 4) {
			atomic_set(&ext_pwm, sys_get_le32(d));
			atomic_set(&ext_deadline, k_uptime_get_32() + EXT_TIMEOUT_MS);
		}
		break;
	default:
		break;
	}
}

static void uart_isr(const struct device *dev, void *user_data)
{
	uint8_t buf[32], id, len, *p;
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
	if (uart_irq_tx_ready(dev)) {
		n = ring_buf_get_claim(&tx_rb, &p, UINT32_MAX);
		if (n == 0) {
			uart_irq_tx_disable(dev);
		} else {
			ring_buf_get_finish(&tx_rb, uart_fifo_fill(dev, p, n));
		}
	}
}

int link_init(void)
{
	if (!device_is_ready(uart)) {
		return -ENODEV;
	}
	uart_irq_callback_set(uart, uart_isr);
	uart_irq_rx_enable(uart);
	return 0;
}

bool link_external(int16_t *l, int16_t *r)
{
	uint32_t v = atomic_get(&ext_pwm);

	*l = (int16_t)(v & 0xFFFF);
	*r = (int16_t)(v >> 16);
	return (int32_t)(atomic_get(&ext_deadline) - k_uptime_get_32()) > 0;
}

void link_move(int *x, int *z)
{
	uint32_t v = atomic_get(&move);

	*x = (int16_t)(v & 0xFFFF);
	*z = (int16_t)(v >> 16);
}

static void send(uint8_t id, const uint8_t *data, uint8_t len)
{
	uint8_t f[YBP_MAX_FRAME];
	size_t n = ybp_encode(f, id, data, len);
	k_spinlock_key_t key = k_spin_lock(&tx_lock);

	if (ring_buf_space_get(&tx_rb) >= n) { /* link lento: descarta o frame inteiro */
		ring_buf_put(&tx_rb, f, n);
	}
	k_spin_unlock(&tx_lock, key);
	uart_irq_tx_enable(uart);
}

static void put_dir_u16(uint8_t *d, float v)
{
	int a = v < 0 ? -v : v;

	d[0] = v < 0 ? 0xFF : 0x00;
	sys_put_le16(MIN(a, UINT16_MAX), &d[1]);
}

void link_telemetry(const struct imu_raw *r, const struct ctrl_out *o)
{
	static int tick;
	static uint16_t seq;
	static int32_t cnt_l, cnt_r;
	uint8_t d[YBP_OBS_LEN];
	uint8_t flags = (o->external ? YBP_FLAG_EXTERNAL : 0) | (o->stopped ? YBP_FLAG_STOPPED : 0) |
			(battery_low() ? YBP_FLAG_LOW_BAT : 0);

	seq++;
	cnt_l += o->enc_l;
	cnt_r += o->enc_r;
	if (!atomic_get(&report)) {
		return;
	}

	/* primeiro, para a ESP32 receber a observação com o menor atraso */
	sys_put_le16(seq, &d[YBP_OBS_SEQ]);
	sys_put_le16((int16_t)(o->angle * 100), &d[YBP_OBS_ANGLE]);
	sys_put_le16(o->gyro, &d[YBP_OBS_GYRO]);
	sys_put_le16(r->gz, &d[YBP_OBS_GZ]);
	sys_put_le16(o->enc_l, &d[YBP_OBS_ENC_L]);
	sys_put_le16(o->enc_r, &d[YBP_OBS_ENC_R]);
	sys_put_le32(cnt_l, &d[YBP_OBS_CNT_L]);
	sys_put_le32(cnt_r, &d[YBP_OBS_CNT_R]);
	d[YBP_OBS_FLAGS] = flags;
	send(YBP_ID_OBS, d, YBP_OBS_LEN);

	sys_put_le16((int16_t)(o->angle * 100), &d[0]);
	sys_put_le16(o->gyro, &d[2]);
	sys_put_le16(o->enc_l, &d[4]);
	sys_put_le16(o->enc_r, &d[6]);
	d[8] = flags;
	send(YBP_ID_STATE, d, 9);

	put_dir_u16(&d[0], o->enc_l * MM_PER_COUNT);
	put_dir_u16(&d[3], o->enc_r * MM_PER_COUNT);
	send(YBP_ID_SPEED, d, 6);

	const int16_t imu[] = {r->gx, r->gy, r->gz, r->ax, r->ay, r->az};

	for (int i = 0; i < 6; i++) {
		sys_put_le16(imu[i], &d[2 * i]);
	}
	send(YBP_ID_IMU, d, 12);

	if (++tick >= CTRL_HZ) { /* 1 Hz */
		tick = 0;
		sys_put_le16(battery_volts() * 10, d);
		send(YBP_ID_BATTERY, d, 2);
	}
}
