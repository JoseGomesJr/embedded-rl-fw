/* IMU ICM-42670-P da placa microROS: I2C0 (SDA GPIO40, SCL GPIO39) em 0x68, INT1 -> GPIO41.
 * Configuração (ODR, fundos de escala, LPF) vem do devicetree, nó chosen yb,imu. */
#ifndef IMU_H
#define IMU_H

#include <stdint.h>

/* Eixos são os do chip (ver datasheet); a orientação na placa ainda não foi levantada. */
struct imu_sample {
        float accel_g[3];
        float gyro_dps[3];    /* já sem o bias de imu_calibrate_gyro() */
        float temp_c;
        int16_t accel_raw[3]; /* contagens; ver imu_accel_lsb_per_g() */
        int16_t gyro_raw[3];  /* contagens, sem correção de bias */
        uint32_t seq;         /* conta amostras lidas */
        int64_t uptime_ms;    /* quando a última amostra foi lida */
};

struct imu_stats {
        uint32_t irqs;      /* pulsos de INT1 recebidos */
        uint32_t timeouts;  /* períodos sem pulso (lidos por polling do status) */
        uint32_t i2c_errors;
};

typedef void (*imu_sample_cb)(const struct imu_sample *s);

/* Reseta e configura a IMU, liga o INT1 e inicia a thread de leitura. */
int imu_init(void);

void imu_get(struct imu_sample *s);
void imu_get_stats(struct imu_stats *st);

/* Chamado na thread da IMU a cada amostra nova (na ODR). Não bloquear. */
void imu_set_callback(imu_sample_cb cb);

/* Média do giro em n amostras com o robô parado; passa a ser descontada de gyro_dps. */
int imu_calibrate_gyro(int n);

uint32_t imu_odr_hz(void);
float imu_accel_lsb_per_g(void);
float imu_gyro_lsb_per_dps(void);

/* Acesso direto a registradores do banco 0, para depuração. */
int imu_read_reg(uint8_t reg, uint8_t *val);
int imu_write_reg(uint8_t reg, uint8_t val);

#endif
