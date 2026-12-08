/* Link STM32 <-> ESP32-S3: frame 0x55 | ID | LEN | DATA | CHK | 0xBB
 * CHK = soma dos bytes de DATA & 0xFF. Multi-byte em little-endian.
 * IDs 0x01-0x06 e 0x10-0x12 seguem o firmware de fábrica (V2.8.8);
 * 0x07, 0x13 e 0x14 são novos.
 */
#ifndef YBPROTO_H
#define YBPROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/sys/util.h>

#define YBP_HEAD 0x55
#define YBP_TAIL 0xBB
#define YBP_MAX_FRAME 40 /* limite do parser de fábrica */
#define YBP_MAX_DATA (YBP_MAX_FRAME - 5)

/* ESP32 -> STM32 */
#define YBP_ID_MOVE 0x01      /* dirX, X(u16), dirZ, Z(u16); dir 0x00=+, 0xFF=- */
#define YBP_ID_REPORT 0x05    /* u16: 1 = liga telemetria, 0 = desliga */
#define YBP_ID_BEEP 0x06      /* u16: 1 = liga, 0 = desliga */
#define YBP_ID_MOTOR_PWM 0x07 /* i16 L, i16 R: assume os motores (watchdog 100 ms) */

/* STM32 -> ESP32 */
#define YBP_ID_SPEED 0x10   /* dirL, |vL|(u16), dirR, |vR|(u16) em mm/s */
#define YBP_ID_IMU 0x11     /* i16 gx, gy, gz, ax, ay, az (brutos MPU6050) */
#define YBP_ID_BATTERY 0x12 /* u16 tensão * 10 */
#define YBP_ID_STATE 0x13   /* i16 angle_cdeg, gyro, encL, encR; u8 flags */
#define YBP_ID_OBS 0x14     /* observação da política, a cada tick de controle (200 Hz) */

/* Layout do YBP_ID_OBS. encL/encR: contagens no tick; cntL/cntR: acumuladas desde o boot,
 * o que torna posição e diferença entre rodas imunes a frames perdidos. */
#define YBP_OBS_SEQ 0    /* u16: contador de ticks */
#define YBP_OBS_ANGLE 2  /* i16: ângulo do Kalman em 0,01° */
#define YBP_OBS_GYRO 4   /* i16: Gyro_Balance bruto (= -gx) */
#define YBP_OBS_GZ 6     /* i16: gz bruto */
#define YBP_OBS_ENC_L 8  /* i16 */
#define YBP_OBS_ENC_R 10 /* i16 */
#define YBP_OBS_CNT_L 12 /* i32 */
#define YBP_OBS_CNT_R 16 /* i32 */
#define YBP_OBS_FLAGS 20 /* u8: YBP_FLAG_* */
#define YBP_OBS_LEN 21

#define YBP_FLAG_EXTERNAL BIT(0)
#define YBP_FLAG_STOPPED BIT(1)
#define YBP_FLAG_LOW_BAT BIT(2)

struct ybp_parser {
	uint8_t buf[YBP_MAX_FRAME];
	uint8_t count;
	uint8_t total;
};

/* Monta o frame em out (>= len + 5 bytes). Retorna o tamanho ou 0 se len for grande demais. */
size_t ybp_encode(uint8_t *out, uint8_t id, const uint8_t *data, uint8_t len);

/* Alimenta um byte. Retorna true quando há um frame válido: id/data/len apontam para dentro do parser. */
bool ybp_feed(struct ybp_parser *p, uint8_t byte, uint8_t *id, const uint8_t **data, uint8_t *len);

#endif
