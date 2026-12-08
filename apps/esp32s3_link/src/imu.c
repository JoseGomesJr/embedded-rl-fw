/* Driver da ICM-42670-P (ver imu.h). Leitura dirigida pelo data-ready no INT1, como o firmware
 * de fábrica; se um pulso se perder, o timeout de 2 períodos consulta o status e segue. */
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include "imu.h"

LOG_MODULE_REGISTER(imu, LOG_LEVEL_INF);

#define IMU_NODE DT_CHOSEN(yb_imu)

/* Registradores do banco 0 (DS-000451) */
#define REG_SIGNAL_PATH_RESET 0x02
#define  SOFT_RESET_DEVICE_CONFIG BIT(4)
#define REG_INT_CONFIG        0x06
#define  INT1_PUSH_PULL       BIT(1)
#define  INT1_ACTIVE_HIGH     BIT(0) /* INT1_MODE (bit 2) = 0: pulso */
#define REG_TEMP_DATA1        0x09   /* 0x09..0x16: temp, acel xyz, giro xyz, big-endian */
#define REG_PWR_MGMT0         0x1F
#define  PWR_GYRO_LN          (3 << 2)
#define  PWR_ACCEL_LN         3
#define REG_GYRO_CONFIG0      0x20   /* [6:5] FS, [3:0] ODR */
#define REG_ACCEL_CONFIG0     0x21
#define REG_GYRO_CONFIG1      0x23   /* [2:0] UI_FILT_BW */
#define REG_ACCEL_CONFIG1     0x24
#define REG_INT_SOURCE0       0x2B
#define  INT1_DRDY_EN         BIT(3)
#define REG_INT_STATUS_DRDY   0x39   /* limpa na leitura */
#define  DATA_RDY_INT         BIT(0)
#define REG_INT_STATUS        0x3A
#define  RESET_DONE_INT       BIT(4)
#define REG_WHO_AM_I          0x75
#define WHO_AM_I_ICM42670P    0x67

#define DATA_LEN 14

static const struct i2c_dt_spec bus = I2C_DT_SPEC_GET(IMU_NODE);
static const struct gpio_dt_spec int1 = GPIO_DT_SPEC_GET(IMU_NODE, int_gpios);

#define ODR_HZ  DT_PROP(IMU_NODE, odr_hz)
#define ACC_FS  DT_PROP(IMU_NODE, accel_fs_g)
#define GYR_FS  DT_PROP(IMU_NODE, gyro_fs_dps)
#define LPF_HZ  DT_PROP(IMU_NODE, lpf_hz)

/* Códigos dos campos, pela ordem dos enums do binding. */
static const uint16_t odr_hz_tab[] = {1600, 800, 400, 200, 100, 50, 25, 12}; /* 5..12 */
static const uint16_t gyro_fs_tab[] = {2000, 1000, 500, 250};               /* 0..3 */
static const uint8_t accel_fs_tab[] = {16, 8, 4, 2};                        /* 0..3 */
static const uint8_t lpf_tab[] = {0, 180, 121, 73, 53, 34, 25, 16};         /* 0..7 */

static struct imu_sample sample;
static struct imu_stats stats;
static float gyro_bias[3];
static struct k_spinlock lock;
static K_SEM_DEFINE(drdy, 0, 1);
static imu_sample_cb user_cb;
static struct gpio_callback int1_cb;

static K_THREAD_STACK_DEFINE(imu_stack, 2048);
static struct k_thread imu_thread_data;

static int code_of(const void *tab, size_t n, size_t size, unsigned int v)
{
        for (size_t i = 0; i < n; i++) {
                unsigned int t = size == 1 ? ((const uint8_t *)tab)[i] : ((const uint16_t *)tab)[i];

                if (t == v) {
                        return i;
                }
        }
        return -EINVAL;
}
#define CODE(tab, v) code_of(tab, ARRAY_SIZE(tab), sizeof(tab[0]), v)

uint32_t imu_odr_hz(void) { return ODR_HZ; }
float imu_accel_lsb_per_g(void) { return 32768.0f / ACC_FS; }
float imu_gyro_lsb_per_dps(void) { return 32768.0f / GYR_FS; }

int imu_read_reg(uint8_t reg, uint8_t *val) { return i2c_reg_read_byte_dt(&bus, reg, val); }
int imu_write_reg(uint8_t reg, uint8_t val) { return i2c_reg_write_byte_dt(&bus, reg, val); }

static void int1_handler(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
        stats.irqs++;
        k_sem_give(&drdy);
}

static int read_sample(void)
{
        uint8_t d[DATA_LEN];
        int16_t v[7];
        int err = i2c_burst_read_dt(&bus, REG_TEMP_DATA1, d, sizeof(d));

        if (err) {
                return err;
        }
        for (int i = 0; i < 7; i++) {
                v[i] = sys_get_be16(&d[2 * i]);
        }
        /* -32768 = sensor ainda ligando (giro leva ~45 ms depois do PWR_MGMT0). */
        if (v[1] == INT16_MIN || v[4] == INT16_MIN) {
                return -EAGAIN;
        }

        const float ka = 1.0f / imu_accel_lsb_per_g(), kg = 1.0f / imu_gyro_lsb_per_dps();
        k_spinlock_key_t key = k_spin_lock(&lock);

        sample.temp_c = v[0] / 128.0f + 25.0f;
        for (int i = 0; i < 3; i++) {
                sample.accel_raw[i] = v[1 + i];
                sample.gyro_raw[i] = v[4 + i];
                sample.accel_g[i] = v[1 + i] * ka;
                sample.gyro_dps[i] = v[4 + i] * kg - gyro_bias[i];
        }
        sample.seq++;
        sample.uptime_ms = k_uptime_get();
        k_spin_unlock(&lock, key);
        return 0;
}

static void imu_thread(void *a, void *b, void *c)
{
        const k_timeout_t timeout = K_MSEC(MAX(2 * 1000 / ODR_HZ, 2));

        while (true) {
                bool irq = k_sem_take(&drdy, timeout) == 0;
                uint8_t st = 0;

                /* Ler o status limpa o data-ready; sem pulso, ele diz se há amostra assim mesmo. */
                if (imu_read_reg(REG_INT_STATUS_DRDY, &st)) {
                        stats.i2c_errors++;
                        k_msleep(10);
                        continue;
                }
                if (!irq) {
                        stats.timeouts++;
                        if (!(st & DATA_RDY_INT)) {
                                continue;
                        }
                }

                int err = read_sample();

                if (err == -EAGAIN) {
                        continue;
                }
                if (err) {
                        stats.i2c_errors++;
                        continue;
                }

                imu_sample_cb cb = user_cb;

                if (cb) {
                        struct imu_sample s;

                        imu_get(&s);
                        cb(&s);
                }
        }
}

static int configure(void)
{
        int odr = CODE(odr_hz_tab, ODR_HZ) + 5;
        int afs = CODE(accel_fs_tab, ACC_FS), gfs = CODE(gyro_fs_tab, GYR_FS);
        int bw = CODE(lpf_tab, LPF_HZ);
        uint8_t v;
        int err;

        if (odr < 5 || afs < 0 || gfs < 0 || bw < 0) {
                return -EINVAL;
        }

        err = imu_write_reg(REG_SIGNAL_PATH_RESET, SOFT_RESET_DEVICE_CONFIG);
        if (err) {
                return err;
        }
        k_msleep(2); /* datasheet: 1 ms após o soft reset */

        err = imu_read_reg(REG_WHO_AM_I, &v);
        if (err) {
                return err;
        }
        if (v != WHO_AM_I_ICM42670P) {
                LOG_ERR("WHO_AM_I 0x%02x, esperado 0x%02x", v, WHO_AM_I_ICM42670P);
                return -ENODEV;
        }
        err = imu_read_reg(REG_INT_STATUS, &v); /* limpa RESET_DONE */
        if (!err && !(v & RESET_DONE_INT)) {
                LOG_WRN("reset sem RESET_DONE (INT_STATUS 0x%02x)", v);
        }

        err = imu_write_reg(REG_INT_CONFIG, INT1_PUSH_PULL | INT1_ACTIVE_HIGH);
        err = err ?: imu_write_reg(REG_GYRO_CONFIG0, (gfs << 5) | odr);
        err = err ?: imu_write_reg(REG_ACCEL_CONFIG0, (afs << 5) | odr);
        err = err ?: i2c_reg_update_byte_dt(&bus, REG_GYRO_CONFIG1, 0x07, bw);
        err = err ?: i2c_reg_update_byte_dt(&bus, REG_ACCEL_CONFIG1, 0x07, bw);
        err = err ?: imu_write_reg(REG_INT_SOURCE0, INT1_DRDY_EN);
        err = err ?: imu_write_reg(REG_PWR_MGMT0, PWR_GYRO_LN | PWR_ACCEL_LN);
        if (err) {
                return err;
        }
        k_msleep(50); /* partida do giro; nada de escrever em PWR_MGMT0 antes de 200 us */
        return 0;
}

int imu_init(void)
{
        int err;

        if (!i2c_is_ready_dt(&bus) || !gpio_is_ready_dt(&int1)) {
                return -ENODEV;
        }

        err = configure();
        if (err) {
                LOG_ERR("falha ao configurar a ICM-42670-P: %d", err);
                return err;
        }

        err = gpio_pin_configure_dt(&int1, GPIO_INPUT);
        if (err) {
                return err;
        }
        gpio_init_callback(&int1_cb, int1_handler, BIT(int1.pin));
        err = gpio_add_callback_dt(&int1, &int1_cb);
        err = err ?: gpio_pin_interrupt_configure_dt(&int1, GPIO_INT_EDGE_TO_ACTIVE);
        if (err) {
                return err;
        }

        k_thread_create(&imu_thread_data, imu_stack, K_THREAD_STACK_SIZEOF(imu_stack), imu_thread,
                        NULL, NULL, NULL, K_PRIO_PREEMPT(4), 0, K_NO_WAIT);
        k_thread_name_set(&imu_thread_data, "imu");

        LOG_INF("ICM-42670-P ok: %d Hz, ±%d g, ±%d °/s, LPF %d Hz", ODR_HZ, ACC_FS, GYR_FS,
                LPF_HZ);
        return 0;
}

void imu_get(struct imu_sample *s)
{
        k_spinlock_key_t key = k_spin_lock(&lock);

        *s = sample;
        k_spin_unlock(&lock, key);
}

void imu_get_stats(struct imu_stats *st)
{
        *st = stats;
}

void imu_set_callback(imu_sample_cb cb)
{
        user_cb = cb;
}

int imu_calibrate_gyro(int n)
{
        float sum[3] = {0};
        struct imu_sample s;
        uint32_t last;

        if (n <= 0) {
                return -EINVAL;
        }
        imu_get(&s);
        last = s.seq;
        for (int got = 0; got < n;) {
                k_msleep(MAX(1000 / ODR_HZ / 2, 1));
                imu_get(&s);
                if (s.seq == last) {
                        if (k_uptime_get() - s.uptime_ms > 500) {
                                return -EIO; /* sem amostras */
                        }
                        continue;
                }
                last = s.seq;
                for (int i = 0; i < 3; i++) {
                        sum[i] += s.gyro_raw[i];
                }
                got++;
        }

        k_spinlock_key_t key = k_spin_lock(&lock);

        for (int i = 0; i < 3; i++) {
                gyro_bias[i] = sum[i] / n / imu_gyro_lsb_per_dps();
        }
        k_spin_unlock(&lock, key);
        LOG_INF("bias do giro: %.3f %.3f %.3f °/s", (double)gyro_bias[0], (double)gyro_bias[1],
                (double)gyro_bias[2]);
        return 0;
}
