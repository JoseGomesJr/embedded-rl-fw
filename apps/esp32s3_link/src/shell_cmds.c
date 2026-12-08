#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include "stm32_link.h"

static bool parse_on(const char *s)
{
	return strcmp(s, "on") == 0 || strcmp(s, "1") == 0;
}

/* stm pwm <l> <r> [ms]: reenvia a cada 20 ms para não cair no watchdog de 100 ms */
static int cmd_pwm(const struct shell *sh, size_t argc, char **argv)
{
	int16_t l = atoi(argv[1]), r = atoi(argv[2]);
	int64_t end = k_uptime_get() + (argc > 3 ? atoi(argv[3]) : 1000);

	while (k_uptime_get() < end) {
		stm32_link_set_pwm(l, r);
		k_msleep(20);
	}
	shell_print(sh, "fim; a STM32 volta ao controle interno em 100 ms");
	return 0;
}

static int cmd_move(const struct shell *sh, size_t argc, char **argv)
{
	return stm32_link_move(atoi(argv[1]), atoi(argv[2]));
}

static int cmd_beep(const struct shell *sh, size_t argc, char **argv)
{
	return stm32_link_beep(parse_on(argv[1]));
}

static int cmd_report(const struct shell *sh, size_t argc, char **argv)
{
	return stm32_link_report(parse_on(argv[1]));
}

static int cmd_state(const struct shell *sh, size_t argc, char **argv)
{
	struct stm32_state s;

	stm32_link_get_state(&s);
	shell_print(sh, "seq %u (há %lld ms)  ângulo %.2f°  giro %d  enc %d/%d  flags 0x%02x",
		    s.seq, k_uptime_get() - s.uptime_ms, (double)s.angle_deg, s.gyro, s.enc_l,
		    s.enc_r, s.flags);
	shell_print(sh, "vel %d/%d mm/s  bateria %.1f V  imu g[%d %d %d] a[%d %d %d]", s.speed_l,
		    s.speed_r, (double)s.battery_v, s.imu[0], s.imu[1], s.imu[2], s.imu[3],
		    s.imu[4], s.imu[5]);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(stm_cmds,
	SHELL_CMD_ARG(pwm, NULL, "<l> <r> [ms]: assume os motores (PWM bruto)", cmd_pwm, 3, 1),
	SHELL_CMD_ARG(move, NULL, "<x> <z>: alvos do controle interno", cmd_move, 3, 0),
	SHELL_CMD_ARG(beep, NULL, "on|off", cmd_beep, 2, 0),
	SHELL_CMD_ARG(report, NULL, "on|off: telemetria da STM32", cmd_report, 2, 0),
	SHELL_CMD(state, NULL, "último estado recebido", cmd_state),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(stm, &stm_cmds, "Link com a STM32", NULL);
