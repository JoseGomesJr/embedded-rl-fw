/* Firmware ESP32-S3 do balance car: ponte para a STM32 (API em stm32_link.h + shell). */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include "imu.h"
#include "stm32_link.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
	int err = imu_init();

	/* Sem IMU o link com a STM32 continua útil. */
	if (err) {
		LOG_ERR("IMU indisponível: %d", err);
	}

	err = stm32_link_init();

	if (err) {
		LOG_ERR("link com a STM32 indisponível: %d", err);
		return err;
	}

	/* A STM32 pode reiniciar depois da ESP32: religa a telemetria se ela parar. */
	while (true) {
		struct stm32_state s;

		stm32_link_get_state(&s);
		if (k_uptime_get() - s.uptime_ms > 500) {
			stm32_link_report(true);
		}
		k_msleep(1000);
	}
}
