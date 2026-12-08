#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include "imu.h"

static void print_sample(const struct shell *sh, const struct imu_sample *s)
{
        shell_print(sh, "#%u  a[g] %+.3f %+.3f %+.3f  g[°/s] %+8.2f %+8.2f %+8.2f  %.1f °C", s->seq,
                    (double)s->accel_g[0], (double)s->accel_g[1], (double)s->accel_g[2],
                    (double)s->gyro_dps[0], (double)s->gyro_dps[1], (double)s->gyro_dps[2],
                    (double)s->temp_c);
}

static int cmd_state(const struct shell *sh, size_t argc, char **argv)
{
        struct imu_sample s;
        struct imu_stats st;

        imu_get(&s);
        imu_get_stats(&st);
        print_sample(sh, &s);
        shell_print(sh, "há %lld ms; bruto a[%d %d %d] g[%d %d %d]", k_uptime_get() - s.uptime_ms,
                    s.accel_raw[0], s.accel_raw[1], s.accel_raw[2], s.gyro_raw[0], s.gyro_raw[1],
                    s.gyro_raw[2]);
        shell_print(sh, "%u Hz, irqs %u, timeouts %u, erros i2c %u", imu_odr_hz(), st.irqs,
                    st.timeouts, st.i2c_errors);
        return 0;
}

/* imu stream [ms]: imprime a 10 Hz */
static int cmd_stream(const struct shell *sh, size_t argc, char **argv)
{
        int64_t end = k_uptime_get() + (argc > 1 ? atoi(argv[1]) : 2000);
        uint32_t seq0;
        struct imu_sample s;

        imu_get(&s);
        seq0 = s.seq;
        while (k_uptime_get() < end) {
                k_msleep(100);
                imu_get(&s);
                print_sample(sh, &s);
        }
        shell_print(sh, "%u amostras", s.seq - seq0);
        return 0;
}

static int cmd_cal(const struct shell *sh, size_t argc, char **argv)
{
        int n = argc > 1 ? atoi(argv[1]) : 200;

        shell_print(sh, "mantenha o robô parado...");
        return imu_calibrate_gyro(n);
}

/* imu reg <addr> [valor] */
static int cmd_reg(const struct shell *sh, size_t argc, char **argv)
{
        uint8_t reg = strtoul(argv[1], NULL, 0), v;
        int err;

        if (argc > 2) {
                return imu_write_reg(reg, strtoul(argv[2], NULL, 0));
        }
        err = imu_read_reg(reg, &v);
        if (!err) {
                shell_print(sh, "0x%02x = 0x%02x", reg, v);
        }
        return err;
}

SHELL_STATIC_SUBCMD_SET_CREATE(imu_cmds,
        SHELL_CMD(state, NULL, "última amostra e contadores", cmd_state),
        SHELL_CMD_ARG(stream, NULL, "[ms]: imprime a 10 Hz", cmd_stream, 1, 1),
        SHELL_CMD_ARG(cal, NULL, "[n]: bias do giro (robô parado)", cmd_cal, 1, 1),
        SHELL_CMD_ARG(reg, NULL, "<addr> [valor]: lê/escreve registrador", cmd_reg, 2, 1),
        SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(imu, &imu_cmds, "IMU ICM-42670-P da ESP32-S3", NULL);
