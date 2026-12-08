/* Motores, encoders, bateria, KEY1, buzzer e LED da YB-EST01. */
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/sys/util.h>
#include <stm32_ll_bus.h>
#include <stm32_ll_tim.h>
#include "app.h"

static const struct device *pwm = DEVICE_DT_GET(DT_NODELABEL(pwm8));
static const struct gpio_dt_spec key = GPIO_DT_SPEC_GET(DT_NODELABEL(key1), gpios);
static const struct gpio_dt_spec buz = GPIO_DT_SPEC_GET(DT_NODELABEL(buzzer), gpios);
static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_NODELABEL(led_pb3), gpios);
static const struct adc_dt_spec vbat = ADC_DT_SPEC_GET(DT_PATH(zephyr_user));

static float battery = 12.0f; /* como o original: começa "cheia" até a 1ª média */
static bool low_bat;

int hw_init(void)
{
	int err = 0;

	if (!device_is_ready(pwm) || !adc_is_ready_dt(&vbat)) {
		return -ENODEV;
	}
	err = err ?: gpio_pin_configure_dt(&key, GPIO_INPUT);
	err = err ?: gpio_pin_configure_dt(&buz, GPIO_OUTPUT_INACTIVE);
	err = err ?: gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	err = err ?: adc_channel_setup_dt(&vbat);

	/* Encoders: TIM3 (PA6/PA7) e TIM4 (PB6/PB7) em modo encoder x4. Os pinos ficam no
	 * estado de reset (entrada flutuante), que é o que o TIM do F1 precisa. */
	/* Array nomeado: o ARRAY_FOR_EACH_PTR avalia o argumento 3 vezes, e com um compound
	 * literal cada avaliação é um objeto diferente -- o laço não rodava e os encoders
	 * ficavam desligados. */
	static TIM_TypeDef *const enc_tims[] = {TIM3, TIM4};

	LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM3 | LL_APB1_GRP1_PERIPH_TIM4);
	ARRAY_FOR_EACH_PTR(enc_tims, t) {
		LL_TIM_IC_SetActiveInput(*t, LL_TIM_CHANNEL_CH1, LL_TIM_ACTIVEINPUT_DIRECTTI);
		LL_TIM_IC_SetActiveInput(*t, LL_TIM_CHANNEL_CH2, LL_TIM_ACTIVEINPUT_DIRECTTI);
		LL_TIM_SetEncoderMode(*t, LL_TIM_ENCODERMODE_X4_TI12);
		LL_TIM_CC_EnableChannel(*t, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2);
		LL_TIM_EnableCounter(*t);
	}

	motor_set(0, 0);
	return err;
}

/* Positivo = para frente. AT8236: um PWM por sentido, o outro em 0. */
void motor_set(int left, int right)
{
	left = CLAMP(left, -PWM_MAX, PWM_MAX);
	right = CLAMP(right, -PWM_MAX, PWM_MAX);
	pwm_set_cycles(pwm, 1, PWM_PERIOD, left < 0 ? -left : 0, 0);  /* PC6 L_PWMA */
	pwm_set_cycles(pwm, 2, PWM_PERIOD, left > 0 ? left : 0, 0);   /* PC7 L_PWMB */
	pwm_set_cycles(pwm, 3, PWM_PERIOD, right > 0 ? right : 0, 0); /* PC8 R_PWMA */
	pwm_set_cycles(pwm, 4, PWM_PERIOD, right < 0 ? -right : 0, 0);/* PC9 R_PWMB */
}

/* Contagens desde a última leitura; o direito é invertido como no original. */
void encoder_read(int *left, int *right)
{
	static uint16_t last_l, last_r;
	uint16_t l = LL_TIM_GetCounter(TIM3), r = LL_TIM_GetCounter(TIM4);

	*left = (int16_t)(l - last_l);
	*right = -(int16_t)(r - last_r);
	last_l = l;
	last_r = r;
}

bool key1_pressed(void)
{
	return gpio_pin_get_dt(&key) == 1;
}

void beep(bool on)
{
	if (!low_bat) { /* o alarme de bateria tem prioridade, como no firmware de fábrica */
		gpio_pin_set_dt(&buz, on);
	}
}

void battery_tick(void)
{
	static float sum;
	static int n, alarm;
	uint16_t raw;
	struct adc_sequence seq = {.buffer = &raw, .buffer_size = sizeof(raw)};

	adc_sequence_init_dt(&vbat, &seq);
	if (adc_read_dt(&vbat, &seq) == 0) {
		sum += raw * 3.3f / 4096 * 4.03f; /* divisor 10k/3.3k */
		if (++n == 50) {                  /* média de 1 s */
			battery = sum / 50;
			sum = 0;
			n = 0;
			bool was_low = low_bat;

			low_bat = battery < 9.6f;
			if (was_low && !low_bat) {
				gpio_pin_set_dt(&buz, 0);
			}
		}
	}
	gpio_pin_set_dt(&led, low_bat);
	if (low_bat && ++alarm % 25 == 0) {
		gpio_pin_toggle_dt(&buz);
	}
}

float battery_volts(void)
{
	return battery;
}

bool battery_low(void)
{
	return low_bat;
}
