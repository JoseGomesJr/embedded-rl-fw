/* Firmware STM32 do balance car: equilíbrio local + controle externo pela ESP32-S3. */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <stdlib.h>
#include "app.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
	struct imu_raw imu;
	struct ctrl_out out;
	int err, tick = 0, sum_l = 0, sum_r = 0;
	bool key_was = false;

	err = hw_init();
	err = err ?: link_init();
	err = err ?: imu_init();
	if (err) {
		LOG_ERR("init falhou: %d (motores desligados)", err);
		return err;
	}
	LOG_INF("pronto; KEY1 liga os motores");

	k_thread_priority_set(k_current_get(), K_PRIO_COOP(2)); /* malha de 5 ms */

	while (true) {
		if (imu_wait() || imu_read(&imu)) {
			motor_set(0, 0);
			LOG_ERR("MPU6050 sem dados");
			continue;
		}
		control_step(&imu, &out);
		link_telemetry(&imu, &out);
		sum_l += out.enc_l;
		sum_r += out.enc_r;

		if (++tick % 4 == 0) { /* 20 ms */
			battery_tick();
			bool key = key1_pressed();

			if (key && !key_was) {
				control_start();
			}
			key_was = key;
		}
		if (tick % CTRL_HZ == 0) { /* status de 1 Hz para validação no console */
			int mx, mz, a10 = (int)(out.angle * 10);

			link_move(&mx, &mz);
			/* enc: contagens somadas no último segundo (frente = positivo) */
			LOG_INF("ang %s%d.%d gyro %d enc %d/%d vbat %d mV key %d move %d/%d %s%s",
				a10 < 0 ? "-" : "", abs(a10) / 10, abs(a10) % 10, out.gyro, sum_l, sum_r,
				(int)(battery_volts() * 1000), key1_pressed(), mx, mz,
				out.stopped ? "PARADO" : "ATIVO", out.external ? " EXT" : "");
			sum_l = sum_r = 0;
		}
	}
}
