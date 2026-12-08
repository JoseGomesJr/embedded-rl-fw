/* Kalman de 2 estados (ângulo, bias do giro). Porte direto de APP/KF/KF.c (KF_X),
 * com as multiplicações de matriz 2x2 expandidas à mão. */
#include <math.h>
#include "app.h"

float kf_x(float acc_y, float acc_z, float gyro_x)
{
	static float x0, x1;                  /* ângulo (rad), bias */
	static float p00 = 1, p01, p10, p11 = 1;
	const float ts = 1.0f / CTRL_HZ, q = 1e-10f, r = 1e-4f;

	/* predição: A = [1 -Ts; 0 1], B = [Ts; 0] */
	x0 = x0 - ts * x1 + ts * gyro_x;
	float m00 = p00 - ts * (p10 + p01) + ts * ts * p11 + q;
	float m01 = p01 - ts * p11;
	float m10 = p10 - ts * p11;
	float m11 = p11 + q;

	/* correção: C = [1 0] */
	float k0 = m00 / (m00 + r), k1 = m10 / (m00 + r);
	float e = atan2f(-acc_y, acc_z) - x0;

	x0 += k0 * e;
	x1 += k1 * e;
	p00 = (1 - k0) * m00;
	p01 = (1 - k0) * m01;
	p10 = m10 - k1 * m00;
	p11 = m11 - k1 * m01;
	return x0;
}
