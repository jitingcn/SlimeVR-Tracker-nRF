/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <zephyr/kernel.h>

#include "util.h"

bool v_finite(const float *v, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		uint32_t bits;
		memcpy(&bits, &v[i], sizeof(bits));
		if ((bits & 0x7F800000u) == 0x7F800000u) {
			return false;
		}
	}
	return true;
}

void q_normalize(const float *q, float *out)
{
	float mag = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
	if (mag == 0.0f) {
		return;
	}
	float inv_mag = 1.0f / mag;
	out[0] = q[0] * inv_mag;
	out[1] = q[1] * inv_mag;
	out[2] = q[2] * inv_mag;
	out[3] = q[3] * inv_mag;
}

void q_multiply(const float* x, const float* y, float* out) {
	out[0] = x[0] * y[0] - x[1] * y[1] - x[2] * y[2] - x[3] * y[3];
	out[1] = x[1] * y[0] + x[0] * y[1] - x[3] * y[2] + x[2] * y[3];
	out[2] = x[2] * y[0] + x[3] * y[1] + x[0] * y[2] - x[1] * y[3];
	out[3] = x[3] * y[0] - x[2] * y[1] + x[1] * y[2] + x[0] * y[3];
}

void q_conj(const float* q, float* out) {
	out[0] = q[0];
	out[1] = -q[1];
	out[2] = -q[2];
	out[3] = -q[3];
}

void v_rotate(const float *v, const float *q, float *out)
{
	float vx = v[0], vy = v[1], vz = v[2];
	float qw = q[0], qx = q[1], qy = q[2], qz = q[3];
	float s = qw * qw - (qx * qx + qy * qy + qz * qz);
	float two_dot = 2.0f * (qx * vx + qy * vy + qz * vz);
	float two_w = 2.0f * qw;
	float cx = qy * vz - qz * vy;
	float cy = qz * vx - qx * vz;
	float cz = qx * vy - qy * vx;
	out[0] = s * vx + two_dot * qx + two_w * cx;
	out[1] = s * vy + two_dot * qy + two_w * cy;
	out[2] = s * vz + two_dot * qz + two_w * cz;
}

float v_diff_mag(const float *a, const float *b)
{
	float x = a[0] - b[0];
	float y = a[1] - b[1];
	float z = a[2] - b[2];
	return sqrtf(x * x + y * y + z * z);
}

bool q_epsilon(const float *x, const float *y, float eps)
{
	if (!v_finite(x, 4) || !v_finite(y, 4) || !v_finite(&eps, 1) || !(eps > 0.0f)) {
		return false;
	}
	float d = x[0] * y[0] + x[1] * y[1] + x[2] * y[2] + x[3] * y[3];
	float u0 = x[0] * y[1] - x[1] * y[0] - x[2] * y[3] + x[3] * y[2];
	float u1 = x[0] * y[2] + x[1] * y[3] - x[2] * y[0] - x[3] * y[1];
	float u2 = x[0] * y[3] - x[1] * y[2] + x[2] * y[1] - x[3] * y[0];
	float u_sq = u0 * u0 + u1 * u1 + u2 * u2;
	float d_sq = d * d;
	if (!v_finite(&d_sq, 1) || !v_finite(&u_sq, 1)) {
		return false;
	}
	const float pi = (float)M_PI;
	if (d_sq == 0.0f && u_sq == 0.0f) {
		return eps > pi;
	}
	if (eps >= pi) {
		return eps > pi || d_sq > 0.0f;
	}
	float half = 0.5f * eps;
	if (half <= 0.05f) {
		float h2 = half * half;
		float t = half * (1.0f + h2 * ((1.0f / 3.0f) + h2 * (2.0f / 15.0f)));
		return u_sq < d_sq * (t * t);
	}
	float s = sinf(half);
	float c = cosf(half);
	return u_sq * (c * c) < d_sq * (s * s);
}

bool v_epsilon(const float *a, const float *b, float eps)
{
	float x = a[0] - b[0];
	float y = a[1] - b[1];
	float z = a[2] - b[2];
	return sqrtf(x * x + y * y + z * z) < eps;
}

float v_avg(const float *a) { return (a[0] + a[1] + a[2]) / 3; }

// TODO: does this need to be moved?
void apply_BAinv(float xyz[3], float BAinv[4][3])
{
	float t0 = xyz[0] - BAinv[0][0];
	float t1 = xyz[1] - BAinv[0][1];
	float t2 = xyz[2] - BAinv[0][2];
	xyz[0] = BAinv[1][0] * t0 + BAinv[1][1] * t1 + BAinv[1][2] * t2;
	xyz[1] = BAinv[2][0] * t0 + BAinv[2][1] * t1 + BAinv[2][2] * t2;
	xyz[2] = BAinv[3][0] * t0 + BAinv[3][1] * t1 + BAinv[3][2] * t2;
}

// using xiofusion FusionAhrsGetLinearAcceleration as reference
void a_to_lin_a(const float *q, const float *a, float *lin_a)
{
	float gx = 2.0f * (q[1] * q[3] - q[0] * q[2]);
	float gy = 2.0f * (q[2] * q[3] + q[0] * q[1]);
	float gz = 2.0f * (q[0] * q[0] - 0.5f + q[3] * q[3]);

	lin_a[0] = (a[0] - gx) * CONST_EARTH_GRAVITY; // vector to m/s^2
	lin_a[1] = (a[1] - gy) * CONST_EARTH_GRAVITY;
	lin_a[2] = (a[2] - gz) * CONST_EARTH_GRAVITY;
}

// http://marc-b-reynolds.github.io/quaternions/2017/05/02/QuatQuantPart1.html#fnref:pos:3
// https://github.com/Marc-B-Reynolds/Stand-alone-junk/blob/559bd78893a3a95cdee1845834c632141b945a45/src/Posts/quatquant0.c#L898
void q_fem(const float *q, float *out)
{
	float w = fabsf(q[0]);
	float a = 1.0f - w * w;
	float inv_sqrt_a = 1.0f / sqrtf(a + EPS);
	float k = a * inv_sqrt_a;
	float atan_term = (2.0f / M_PI) * atanf(k / w);
	float sign_w = (q[0] == 0.0f) ? 1.0f : copysignf(1.0f, q[0]);
	float s = atan_term * inv_sqrt_a * sign_w;
	out[0] = s * q[1];
	out[1] = s * q[2];
	out[2] = s * q[3];
}

