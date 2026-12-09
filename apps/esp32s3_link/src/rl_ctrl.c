/*
 * Malha da política s2 na ESP32: a cada frame 0x14 da STM32 (200 Hz) monta a observação,
 * roda a política e devolve o PWM de cada roda no frame 0x07. Sem comando por 100 ms (rl off,
 * travamento), a STM32 volta sozinha ao seu PID; os cortes de 40°, bateria e KEY1 continuam lá.
 *
 * A observação é o porte de sim/balancer_s2/balancer_s2/interface.py (ObservationBuilder):
 * as mesmas grandezas, unidades, escalas e ordem.
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/shell/shell.h>
#include "policy.h"
#include "stm32_link.h"

LOG_MODULE_REGISTER(rl, LOG_LEVEL_INF);

#define OBS_DIM 14
#define ACT_DIM 2
#define HIST 4
#define DT 0.005f
#define M_PER_COUNT (2.0f * 3.14159265f * 0.0335f / 1320.0f) /* raio 33,5 mm, 1320 contagens/volta */
#define GYRO_LSB (16.4f * 180.0f / 3.14159265f)              /* MPU6050 ±2000 °/s: LSB por rad/s */
#define PWM_FULL 2600.0f                                     /* a = ±1 -> ±2600 (ARR 2880) */
#define CAL_FRAMES 200
/* Limite de taxa da ação por roda e por passo; 0 = desligado (padrão). A política atual é treinada
 * com a compensação de 1300 da STM32 e sem limite (preset s2c_* em sim/balancer_s2/configs): o
 * limite atua antes da compensação, não evita o salto de 2600 PWM ao cruzar o zero e só muda a
 * planta que a política aprendeu. Para uma política treinada com --max-da 0.15:
 * west build ... -- -DRL_MAX_DA=0.15. As ações passadas da observação são as aplicadas. */
#ifndef RL_MAX_DA
#define RL_MAX_DA 0.0
#endif
#define MAX_DA ((float)(RL_MAX_DA))
#ifndef RL_AUTOSTART
#define RL_AUTOSTART 0
#endif

/* Escalas de interface.SCALES, nesta ordem. */
static const float scales[6] = {0.7f, 5.0f, 1.0f, 1.0f, 5.0f, 0.1f};
static const char *const names[OBS_DIM] = {"theta_hat", "gyro", "vel_enc", "pos_enc", "gyro_z",
					   "pos_diff", "aL_t-1", "aL_t-2", "aL_t-3", "aL_t-4",
					   "aR_t-1", "aR_t-2", "aR_t-3", "aR_t-4"};

static struct {
	bool enabled;
	bool episode;       /* referência de contagens válida e histórico em curso */
	int32_t cnt0_l, cnt0_r;
	float hist_l[HIST], hist_r[HIST]; /* [0] = t-1 */
	float bias_gyro, bias_gz;         /* LSB brutos, de rl cal */
	float gz_sign;
	bool autostart;     /* liga a malha quando a calibração do boot terminar (RL_AUTOSTART) */
	/* rl cal */
	int cal_left;
	int32_t cal_gyro, cal_gz;
	/* diagnóstico */
	struct stm32_obs last;
	float obs[OBS_DIM], act[ACT_DIM];
	uint32_t frames, lost, steps, inf_us_sum, inf_us_max, lat_us_max;
	uint32_t limited;   /* passos em que o limite de taxa atuou */
	int dpwm_max;       /* maior |ΔPWM| aplicado entre passos */
	bool have_seq;
} rl = {.gz_sign = 1.0f};

/* Cópia coerente de um passo (frame, observação e a ação calculada a partir dela) para o rl obs,
 * que imprime devagar enquanto a thread de controle segue a 200 Hz. */
static struct {
	struct stm32_obs o;
	float obs[OBS_DIM], act[ACT_DIM];
} snap;
static struct k_spinlock snap_lock;

static void publish(const struct stm32_obs *o, const float *act)
{
	k_spinlock_key_t key = k_spin_lock(&snap_lock);

	snap.o = *o;
	memcpy(snap.obs, rl.obs, sizeof(snap.obs));
	memcpy(snap.act, act, sizeof(snap.act));
	k_spin_unlock(&snap_lock, key);
}

static void episode_reset(const struct stm32_obs *o)
{
	rl.cnt0_l = o->cnt_l;
	rl.cnt0_r = o->cnt_r;
	memset(rl.hist_l, 0, sizeof(rl.hist_l));
	memset(rl.hist_r, 0, sizeof(rl.hist_r));
	rl.episode = true;
}

static void build(const struct stm32_obs *o, float *obs)
{
	float cl = (float)(o->cnt_l - rl.cnt0_l), cr = (float)(o->cnt_r - rl.cnt0_r);
	float raw[6] = {
		o->angle_cdeg * (3.14159265f / 18000.0f),                /* theta_hat, rad */
		(o->gyro - rl.bias_gyro) / GYRO_LSB,                     /* rad/s */
		0.5f * (o->enc_l + o->enc_r) * M_PER_COUNT / DT,         /* vel_enc, m/s */
		0.5f * (cl + cr) * M_PER_COUNT,                          /* pos_enc, m */
		rl.gz_sign * (o->gz - rl.bias_gz) / GYRO_LSB,            /* gyro_z, rad/s */
		0.5f * (cr - cl) * M_PER_COUNT,                          /* pos_diff, m */
	};

	for (int i = 0; i < 6; i++) {
		obs[i] = raw[i] / scales[i];
	}
	memcpy(&obs[6], rl.hist_l, sizeof(rl.hist_l));
	memcpy(&obs[6 + HIST], rl.hist_r, sizeof(rl.hist_r));
}

static void push_action(const float *a)
{
	memmove(&rl.hist_l[1], &rl.hist_l[0], (HIST - 1) * sizeof(float));
	memmove(&rl.hist_r[1], &rl.hist_r[0], (HIST - 1) * sizeof(float));
	rl.hist_l[0] = a[0];
	rl.hist_r[0] = a[1];
}

static void step(const struct stm32_obs *o)
{
	if (rl.have_seq && (uint16_t)(o->seq - rl.last.seq) > 1) {
		rl.lost += (uint16_t)(o->seq - rl.last.seq) - 1;
	}
	rl.have_seq = true;
	rl.last = *o;
	rl.frames++;

	if (rl.cal_left > 0) {
		rl.cal_gyro += o->gyro;
		rl.cal_gz += o->gz;
		if (--rl.cal_left == 0) {
			rl.bias_gyro = (float)rl.cal_gyro / CAL_FRAMES;
			rl.bias_gz = (float)rl.cal_gz / CAL_FRAMES;
			if (rl.autostart) {
				rl.autostart = false;
				rl.episode = false;
				rl.enabled = true;
				LOG_INF("malha ligada no boot (bias gyro %.1f LSB); rl off volta ao PID",
					(double)rl.bias_gyro);
			}
		}
	}

	/* Parado (KEY1, queda, bateria): a STM32 corta os motores; o episódio recomeça do zero,
	 * como o reset do simulador, quando ela voltar a andar. Desligada, a posição segue
	 * acumulando desde o último rl on/cal (para conferir sinais com o rl obs). */
	if (!rl.episode || (rl.enabled && (o->flags & YBP_FLAG_STOPPED))) {
		episode_reset(o);
	}
	build(o, rl.obs);
	if (!rl.enabled || (o->flags & YBP_FLAG_STOPPED)) {
		publish(o, (const float[ACT_DIM]){0});
		return;
	}

	uint32_t t0 = k_cycle_get_32();

	policy_eval(rl.obs, rl.act);

	uint32_t t1 = k_cycle_get_32();

	bool lim = false;

	for (int i = 0; i < ACT_DIM; i++) {
		const float prev = i == 0 ? rl.hist_l[0] : rl.hist_r[0]; /* ação aplicada no passo anterior */
		float a = fminf(fmaxf(rl.act[i], -1.0f), 1.0f);          /* como o np.clip do env.step */
		float r = MAX_DA > 0.0f ? fminf(fmaxf(a, prev - MAX_DA), prev + MAX_DA) : a;

		lim |= r != a;
		rl.dpwm_max = MAX(rl.dpwm_max, (int)lrintf(fabsf(r - prev) * PWM_FULL));
		rl.act[i] = r;
	}
	rl.limited += lim;
	stm32_link_set_pwm((int16_t)lrintf(rl.act[0] * PWM_FULL), (int16_t)lrintf(rl.act[1] * PWM_FULL));
	publish(o, rl.act); /* antes do push: obs é a entrada que gerou act */
	push_action(rl.act);

	uint32_t inf = k_cyc_to_us_ceil32(t1 - t0), lat = k_cyc_to_us_ceil32(k_cycle_get_32() - o->rx_cycles);

	rl.steps++;
	rl.inf_us_sum += inf;
	rl.inf_us_max = MAX(rl.inf_us_max, inf);
	rl.lat_us_max = MAX(rl.lat_us_max, lat);
}

static void rl_thread(void *a, void *b, void *c)
{
	struct stm32_obs o;

	policy_init();
	LOG_INF("política %s (%s), %u -> %u", policy_artifact(), policy_checkpoint_name(),
		policy_input_dim(), policy_output_dim());
	if (RL_AUTOSTART) { /* calibra o gyro com o robô parado na haste e liga ao terminar */
		stm32_link_report(true);
		rl.cal_gyro = rl.cal_gz = 0;
		rl.autostart = true;
		rl.cal_left = CAL_FRAMES;
	}
	while (true) {
		if (stm32_link_get_obs(&o, K_FOREVER) == 0) {
			step(&o);
		}
	}
}
/* Prioridade logo abaixo da thread do link (2): à frente do shell e do log. */
K_THREAD_DEFINE(rl_tid, 4096, rl_thread, NULL, NULL, NULL, 3, K_FP_REGS, 0);

/* ---- shell -------------------------------------------------------------------------- */

static int cmd_selftest(const struct shell *sh, size_t argc, char **argv)
{
	float max_d, mean;
	uint32_t t0;

	if (rl.enabled) {
		shell_error(sh, "rl off antes (policy_eval não é reentrante)");
		return -EBUSY;
	}
	t0 = k_cycle_get_32();
	mean = policy_selftest(&max_d);
	t0 = k_cyc_to_us_ceil32(k_cycle_get_32() - t0);
	shell_print(sh, "%s: %u pares, média |Δ| %.3e, max %.3e, %u us -> %s", policy_artifact(),
		    policy_selftest_num_pairs(), (double)mean, (double)max_d, t0,
		    mean < 1e-5f ? "PASS" : "FAIL");
	return 0;
}

static int cmd_cal(const struct shell *sh, size_t argc, char **argv)
{
	rl.cal_gyro = rl.cal_gz = 0;
	rl.cal_left = CAL_FRAMES;
	rl.episode = false; /* zera também pos_enc e pos_diff */
	k_msleep(CAL_FRAMES * 5 + 200);
	if (rl.cal_left) {
		shell_error(sh, "faltaram %d frames 0x14 (STM32 sem report ou firmware antigo?)",
			    rl.cal_left);
		rl.cal_left = 0;
		return -EIO;
	}
	shell_print(sh, "bias gyro %.1f LSB (%.4f rad/s), gz %.1f LSB (%.4f rad/s)",
		    (double)rl.bias_gyro, (double)(rl.bias_gyro / GYRO_LSB), (double)rl.bias_gz,
		    (double)(rl.bias_gz / GYRO_LSB));
	return 0;
}

static int cmd_on(const struct shell *sh, size_t argc, char **argv)
{
	stm32_link_report(true);
	stm32_link_flush_obs();
	rl.episode = false;
	rl.steps = rl.inf_us_sum = rl.inf_us_max = rl.lat_us_max = rl.lost = rl.limited = 0;
	rl.dpwm_max = 0;
	rl.enabled = true;
	shell_print(sh, "malha ligada (%s); com o robô parado, KEY1 inicia", policy_artifact());
	return 0;
}

static int cmd_off(const struct shell *sh, size_t argc, char **argv)
{
	rl.enabled = false;
	rl.autostart = false; /* um rl off durante a calibração do boot vale */
	shell_print(sh, "malha desligada; a STM32 volta ao PID em 100 ms");
	return 0;
}

static int cmd_gz(const struct shell *sh, size_t argc, char **argv)
{
	if (argc > 1) {
		rl.gz_sign = atoi(argv[1]) < 0 ? -1.0f : 1.0f;
	}
	shell_print(sh, "sinal do gz: %+d (girando à esquerda, vista de cima, gyro_z e pos_diff > 0)",
		    (int)rl.gz_sign);
	return 0;
}

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	const struct stm32_obs *o = &rl.last;

	shell_print(sh, "%s, %s; artefato %s", rl.enabled ? "LIGADA" : "desligada",
		    o->flags & YBP_FLAG_STOPPED ? "STM32 parada" :
		    o->flags & YBP_FLAG_EXTERNAL ? "STM32 em PWM externo" : "STM32 no PID",
		    policy_artifact());
	shell_print(sh, "frames 0x14 %u, perdidos %u, passos %u", rl.frames, rl.lost, rl.steps);
	shell_print(sh, "inferência média %u us, max %u us; frame -> PWM max %u us",
		    rl.steps ? rl.inf_us_sum / rl.steps : 0, rl.inf_us_max, rl.lat_us_max);
	shell_print(sh, "limite de taxa atuou em %u%% dos passos; max |ΔPWM| %d por passo",
		    rl.steps ? 100 * rl.limited / rl.steps : 0, rl.dpwm_max);
	shell_print(sh, "bias gyro %.1f, gz %.1f LSB; sinal gz %+d; última ação L %.3f R %.3f",
		    (double)rl.bias_gyro, (double)rl.bias_gz, (int)rl.gz_sign, (double)rl.act[0],
		    (double)rl.act[1]);
	return 0;
}

static int cmd_obs(const struct shell *sh, size_t argc, char **argv)
{
	k_spinlock_key_t key = k_spin_lock(&snap_lock);
	typeof(snap) s = snap;

	k_spin_unlock(&snap_lock, key);
	const struct stm32_obs *o = &s.o;

	shell_print(sh, "seq %u ang %d cdeg gyro %d gz %d enc %d/%d cnt %d/%d flags 0x%02x", o->seq,
		    o->angle_cdeg, o->gyro, o->gz, o->enc_l, o->enc_r, o->cnt_l, o->cnt_r, o->flags);
	for (int i = 0; i < OBS_DIM; i++) {
		shell_print(sh, "  %-9s %+.4f", names[i], (double)s.obs[i]);
	}
	shell_print(sh, "  -> ação  L %+.4f R %+.4f", (double)s.act[0], (double)s.act[1]);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(rl_cmds,
	SHELL_CMD(selftest, NULL, "política × reference.h do artefato", cmd_selftest),
	SHELL_CMD(cal, NULL, "bias do gyro e do gz (1 s, robô parado)", cmd_cal),
	SHELL_CMD(on, NULL, "liga a malha (PWM da política)", cmd_on),
	SHELL_CMD(off, NULL, "desliga a malha", cmd_off),
	SHELL_CMD_ARG(gz, NULL, "[1|-1]: sinal do gz", cmd_gz, 1, 1),
	SHELL_CMD(status, NULL, "estado, tempos e frames perdidos", cmd_status),
	SHELL_CMD(obs, NULL, "última observação (já normalizada)", cmd_obs),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(rl, &rl_cmds, "Política s2 (RLtools) na malha", NULL);
