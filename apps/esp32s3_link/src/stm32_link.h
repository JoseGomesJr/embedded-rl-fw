/* API para comandar a STM32 do balance car pelo link serial (protocolo ybproto). */
#ifndef STM32_LINK_H
#define STM32_LINK_H

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <ybproto.h>

struct stm32_state {
	float angle_deg;      /* Kalman, positivo = inclinado para frente */
	int16_t gyro;         /* giro do eixo de equilíbrio, bruto (16,4 LSB/(°/s)) */
	int16_t enc_l, enc_r; /* contagens por tick de 5 ms */
	uint8_t flags;        /* YBP_FLAG_* */
	int16_t speed_l, speed_r; /* mm/s */
	int16_t imu[6];       /* gx gy gz ax ay az brutos */
	float battery_v;
	uint32_t seq;         /* conta frames de estado recebidos */
	int64_t uptime_ms;    /* quando o último estado chegou */
};

/* Frame YBP_ID_OBS (0x14), um por tick de controle da STM32 (200 Hz). */
struct stm32_obs {
	uint16_t seq;         /* tick da STM32: um salto > 1 = frames perdidos */
	int16_t angle_cdeg;   /* Kalman, 0,01° */
	int16_t gyro;         /* Gyro_Balance bruto (= -gx) */
	int16_t gz;           /* guinada, bruto */
	int16_t enc_l, enc_r; /* contagens neste tick */
	int32_t cnt_l, cnt_r; /* contagens acumuladas desde o boot da STM32 */
	uint8_t flags;        /* YBP_FLAG_* */
	uint32_t rx_cycles;   /* k_cycle_get_32() na chegada */
};

/* Espera a próxima observação. Fila de 4: quem consome deve chamar
 * stm32_link_flush_obs() antes de começar, para não usar frames velhos. */
int stm32_link_get_obs(struct stm32_obs *o, k_timeout_t timeout);
void stm32_link_flush_obs(void);

typedef void (*stm32_state_cb)(const struct stm32_state *s);

int stm32_link_init(void);

/* Assume os motores com PWM bruto (±2600 efetivos). Reenvie a cada < 100 ms;
 * sem comando novo, a STM32 volta ao equilíbrio interno. */
int stm32_link_set_pwm(int16_t left, int16_t right);

/* Alvos do controle interno: x = velocidade (±42), z = giro (offset de PWM). */
int stm32_link_move(int16_t x, int16_t z);
int stm32_link_beep(bool on);
int stm32_link_report(bool on);

void stm32_link_get_state(struct stm32_state *s);

/* Chamado na thread do link a cada estado novo (200 Hz). Não bloquear. */
void stm32_link_set_callback(stm32_state_cb cb);

#endif
