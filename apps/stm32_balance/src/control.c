/* Malha de equilíbrio do modo Normal. Porte de APP/PID/pid_control.c e APP/app_control.c
 * (projeto HAL), com os ganhos de Set_PID para Normal (APP/mode/app_mode.c). */
#include <math.h>
#include <stdlib.h>
#include <zephyr/sys/util.h>
#include "app.h"

#define PI_F 3.14159265f
#define MID_ANGLE 0.0f
#define ANGLE_MAX 40.0f
#define DEAD_ZONE 1300 /* MOTOR_IGNORE_PULSE */

/* ganhos x100, como no original */
static const float bal_kp = 9600, bal_kd = 48;
static const float vel_kp = 6200, vel_ki = 31;

static bool stop_flag = true; /* motores parados até KEY1 ou Put_Down */
static float enc_bias, enc_integral;

void control_start(void)
{
	stop_flag = false;
}

static bool turn_off(float angle)
{
	return angle < -40 || angle > ANGLE_MAX || battery_volts() < 9.6f || stop_flag;
}

static int balance_pd(float angle, float gyro)
{
	return -bal_kp / 100 * (MID_ANGLE - angle) - (0 - gyro) * bal_kd / 100;
}

/* Alvo: soma dos encoders (contagens/5 ms) -> move_x. */
static int velocity_pi(int l, int r, int move_x)
{
	enc_bias = enc_bias * 0.84f + (0 - (l + r)) * 0.16f;
	enc_integral = CLAMP(enc_integral + enc_bias + move_x, -8000, 8000);
	return -enc_bias * vel_kp / 100 - enc_integral * vel_ki / 100;
}

static int dead_zone(int pwm)
{
	return pwm > 0 ? pwm + DEAD_ZONE : pwm < 0 ? pwm - DEAD_ZONE : 0;
}

/* Detecta o robô sendo levantado: parado, depois Acc_Z alto perto do prumo,
 * depois rodas disparando (realimentação positiva sem chão). */
static bool pick_up(int acc_z, float angle, int l, int r)
{
	static int step, c0, c1, c2;

	if (step == 0) {
		c0 = (abs(l) + abs(r) < 50) ? c0 + 1 : 0;
		if (c0 > 10) {
			step = 1;
			c0 = 0;
		}
	}
	if (step == 1) {
		if (++c1 > 200) {
			c1 = 0;
			step = 0;
		}
		if (acc_z > 22000 && fabsf(angle - MID_ANGLE) < 20) {
			step = 2;
		}
	}
	if (step == 2) {
		if (++c2 > 100) {
			c2 = 0;
			step = 0;
		}
		if (abs(l + r) > 50) {
			step = 0;
			return true;
		}
	}
	return false;
}

/* Robô de pé e parado, e alguém gira uma roda com a mão. */
static bool put_down(float angle, int l, int r)
{
	static int step;

	if (!stop_flag) {
		return false;
	}
	if (step == 0 && fabsf(angle - MID_ANGLE) < 10 && l == 0 && r == 0) {
		step = 1;
	}
	if (step == 1 && ((l > 3 && l < 40) || (r > 3 && r < 40))) {
		step = 0;
		return true;
	}
	return false;
}

void control_step(const struct imu_raw *s, struct ctrl_out *o)
{
	int16_t ext_l, ext_r;
	int move_x, move_z, ml, mr;

	encoder_read(&o->enc_l, &o->enc_r);
	o->gyro = -s->gx;
	o->angle = kf_x(s->ay / 1671.84f, s->az / 1671.84f, -s->gx / 939.8f) * 180 / PI_F;
	o->external = link_external(&ext_l, &ext_r);

	if (o->external) {
		/* com a mesma compensação de zona morta do PID: as políticas s2 são treinadas
		 * com ela no simulador (--pwm-comp 1300); tirar só junto com uma política sem ela */
		ml = dead_zone(ext_l);
		mr = dead_zone(ext_r);
		enc_integral = 0; /* evita tranco ao devolver o controle para o PID */
	} else {
		link_move(&move_x, &move_z);
		int base = balance_pd(o->angle, o->gyro) + velocity_pi(o->enc_l, o->enc_r, move_x);

		/* Turn_PD com Turn_Target = 0 e myTurn_Kd = 0 (parado) reduz a Move_Z */
		ml = dead_zone(base + move_z);
		mr = dead_zone(base - move_z);

		if (pick_up(s->az, o->angle, o->enc_l, o->enc_r)) {
			stop_flag = true;
		}
		if (put_down(o->angle, o->enc_l, o->enc_r)) {
			stop_flag = false;
		}
	}

	o->stopped = turn_off(o->angle);
	if (o->stopped) {
		enc_integral = 0;
		motor_set(0, 0);
	} else {
		motor_set(ml, mr);
	}
}
