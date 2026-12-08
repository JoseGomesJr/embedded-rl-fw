#ifndef APP_H
#define APP_H

#include <stdbool.h>
#include <stdint.h>

#define CTRL_HZ 200
#define PWM_PERIOD 2880 /* ARR 2879 do TIM8 */
#define PWM_MAX 2600

struct imu_raw {
	int16_t ax, ay, az, gx, gy, gz;
};

/* imu.c */
int imu_init(void);
int imu_wait(void); /* bloqueia até o próximo data-ready (5 ms) */
int imu_read(struct imu_raw *r);

/* kf.c */
float kf_x(float acc_y, float acc_z, float gyro_x);

/* hw.c */
int hw_init(void);
void motor_set(int left, int right);
void encoder_read(int *left, int *right);
bool key1_pressed(void);
void battery_tick(void); /* chamar a cada 20 ms */
float battery_volts(void);
bool battery_low(void);
void beep(bool on);

/* control.c */
struct ctrl_out {
	float angle; /* graus, Kalman */
	int gyro;    /* Gyro_Balance bruto */
	int enc_l, enc_r;
	bool external, stopped;
};
void control_step(const struct imu_raw *r, struct ctrl_out *o);
void control_start(void);

/* link.c */
int link_init(void);
bool link_external(int16_t *l, int16_t *r); /* true enquanto o watchdog de 100 ms vale */
void link_move(int *x, int *z);
void link_telemetry(const struct imu_raw *r, const struct ctrl_out *o);

#endif
