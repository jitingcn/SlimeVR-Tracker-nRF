#include <assert.h>
#include <errno.h>
#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "magneto1_4.h"

static int wrap_cholesky_factor(double *A, int n);
static int wrap_sym_jacobi(double *A, double *V, int n, int max_sweeps);
#define MAGNETO_CHOLESKY_FACTOR wrap_cholesky_factor
#define MAGNETO_SYM_JACOBI wrap_sym_jacobi
#include "magneto1_4.c"
#undef MAGNETO_CHOLESKY_FACTOR
#undef MAGNETO_SYM_JACOBI

struct samples {
	double ata[100];
	double norm_sum;
	double count;
	double bias[3];
	double transform[3][3];
	double radius;
};

static bool allocation_failure;
static unsigned outstanding_allocations;
static unsigned jacobi_calls, cholesky_calls;
static unsigned fail_jacobi_at, fail_cholesky_at;
static unsigned negative_jacobi_at, zero_vectors_at, nonfinite_jacobi_at;
static bool nested_solve;

void *k_malloc(size_t size)
{
	if (allocation_failure) {
		return NULL;
	}
	void *ptr = malloc(size);
	assert(ptr != NULL);
	outstanding_allocations++;
	return ptr;
}

void k_free(void *ptr)
{
	if (ptr != NULL) {
		assert(outstanding_allocations > 0);
		outstanding_allocations--;
		free(ptr);
	}
}

static int solve(float output[4][3], struct samples *samples)
{
	return magneto_current_calibration(output, samples->ata, samples->norm_sum, samples->count);
}

static void sample_point(const struct samples *samples, unsigned i, double point[3])
{
	double z = 1.0 - 2.0 * ((double)i + 0.5) / samples->count;
	double phi = (double)i * 2.39996322972865332;
	double xy = sqrt(1.0 - z * z);
	double unit[3] = {xy * cos(phi), xy * sin(phi), z};
	for (int row = 0; row < 3; row++) {
		point[row] = samples->bias[row];
		for (int col = 0; col < 3; col++) {
			point[row] += samples->transform[row][col] * samples->radius * unit[col];
		}
	}
}

static void make_samples(struct samples *samples, unsigned variant)
{
	memset(samples, 0, sizeof(*samples));
	samples->radius = 0.6 + 0.15 * variant;
	samples->bias[0] = 0.16 + 0.02 * variant;
	samples->bias[1] = -0.11 - 0.015 * variant;
	samples->bias[2] = 0.07 + 0.01 * variant;
	double transform[3][3] = {
		{1.2 + 0.02 * variant, 0.08, -0.04},
		{0.08, 0.9 + 0.01 * variant, 0.06},
		{-0.04, 0.06, 1.1 - 0.01 * variant},
	};
	memcpy(samples->transform, transform, sizeof(transform));
	unsigned count = 257 + variant * 11;
	double accumulated_count = 0;
	samples->count = count;
	for (unsigned i = 0; i < count; i++) {
		double point[3];
		sample_point(samples, i, point);
		magneto_sample(point[0], point[1], point[2], samples->ata, &samples->norm_sum, &accumulated_count);
	}
	assert(accumulated_count == samples->count);
}

static void make_noisy_samples(struct samples *samples, double noise_amp)
{
	memset(samples, 0, sizeof(*samples));
	samples->radius = 0.85;
	samples->bias[0] = 0.25;
	samples->bias[1] = -0.18;
	samples->bias[2] = 0.12;
	double transform[3][3] = {
		{1.35, 0.12, -0.07},
		{0.12, 0.75, 0.09},
		{-0.07, 0.09, 1.05},
	};
	memcpy(samples->transform, transform, sizeof(transform));
	unsigned count = 320;
	double accumulated_count = 0;
	samples->count = count;
	uint32_t rng = 0x51a7c321u;
	for (unsigned i = 0; i < count; i++) {
		double point[3];
		sample_point(samples, i, point);
		for (int axis = 0; axis < 3; axis++) {
			rng = rng * 1664525u + 1013904223u;
			double u = ((double)(rng >> 8) / (double)(1u << 24)) * 2.0 - 1.0;
			point[axis] += noise_amp * u;
		}
		magneto_sample(point[0], point[1], point[2], samples->ata, &samples->norm_sum, &accumulated_count);
	}
	assert(accumulated_count == samples->count);
}

static void check_calibration(const float output[4][3], const struct samples *samples, double tol)
{
	double expected_norm = samples->norm_sum / samples->count;
	for (int i = 0; i < 3; i++) {
		assert(fabs(output[0][i] - samples->bias[i]) < tol);
	}
	for (unsigned i = 0; i < (unsigned)samples->count; i++) {
		double point[3], calibrated[3] = {0};
		sample_point(samples, i, point);
		for (int row = 0; row < 3; row++) {
			for (int col = 0; col < 3; col++) {
				calibrated[row] += output[row + 1][col] * (point[col] - output[0][col]);
			}
		}
		double norm = sqrt(calibrated[0] * calibrated[0] + calibrated[1] * calibrated[1]
						   + calibrated[2] * calibrated[2]);
		assert(isfinite(norm));
		assert(fabs(norm - expected_norm) < expected_norm * tol);
	}
}

static int wrap_sym_jacobi(double *A, double *V, int n, int max_sweeps)
{
	unsigned call = ++jacobi_calls;
	if (nested_solve) {
		nested_solve = false;
		struct samples samples;
		float output[4][3];
		make_samples(&samples, 4);
		assert(solve(output, &samples) == 0);
		check_calibration(output, &samples, 2e-5);
	}
	if (call == fail_jacobi_at) {
		return magneto_sym_jacobi(A, V, n, 0);
	}
	int err = magneto_sym_jacobi(A, V, n, max_sweeps);
	if (err == 0) {
		if (call == negative_jacobi_at) {
			for (int i = 0; i < n; i++) {
				A[i * n + i] = -1.0;
			}
		}
		if (call == zero_vectors_at) {
			memset(V, 0, (size_t)n * (size_t)n * sizeof(*V));
		}
		if (call == nonfinite_jacobi_at) {
			A[0] = NAN;
		}
	}
	return err;
}

static int wrap_cholesky_factor(double *A, int n)
{
	if (++cholesky_calls == fail_cholesky_at) {
		return -1;
	}
	return magneto_cholesky_factor(A, n);
}

static void reset_faults(void)
{
	assert(outstanding_allocations == 0);
	jacobi_calls = cholesky_calls = 0;
	fail_jacobi_at = fail_cholesky_at = 0;
	negative_jacobi_at = zero_vectors_at = nonfinite_jacobi_at = 0;
	allocation_failure = nested_solve = false;
}

static void expect_failure(struct samples *samples, int expected_error)
{
	float output[4][3], saved[4][3];
	double saved_ata[100];
	for (int row = 0; row < 4; row++) {
		for (int col = 0; col < 3; col++) {
			output[row][col] = (float)(row * 3 + col + 1) / 16.0f;
		}
	}
	memcpy(saved, output, sizeof(saved));
	memcpy(saved_ata, samples->ata, sizeof(saved_ata));
	int err = solve(output, samples);
	assert(err == expected_error);
	assert(memcmp(output, saved, sizeof(output)) == 0);
	assert(memcmp(samples->ata, saved_ata, sizeof(saved_ata)) == 0);
	assert(outstanding_allocations == 0);
}

static void test_valid(bool dump)
{
	for (unsigned variant = 0; variant < 8; variant++) {
		reset_faults();
		struct samples samples;
		float output[4][3];
		double saved_ata[100];
		make_samples(&samples, variant);
		memcpy(saved_ata, samples.ata, sizeof(saved_ata));
		assert(solve(output, &samples) == 0);
		check_calibration(output, &samples, 2e-5);
		assert(memcmp(samples.ata, saved_ata, sizeof(saved_ata)) == 0);
		assert(outstanding_allocations == 0);
		if (dump) {
			for (int row = 0; row < 4; row++) {
				for (int col = 0; col < 3; col++) {
					printf("%a\n", (double)output[row][col]);
				}
			}
		}
	}
}

static void test_edge_cases(void)
{
	/* Exact sphere (repeated eigenvalues in Q = I). */
	{
		reset_faults();
		struct samples samples;
		memset(&samples, 0, sizeof(samples));
		samples.radius = 0.5;
		samples.bias[0] = 0.1;
		samples.bias[1] = -0.2;
		samples.bias[2] = 0.3;
		samples.transform[0][0] = samples.transform[1][1] = samples.transform[2][2] = 1.0;
		samples.count = 256;
		double acc = 0;
		for (unsigned i = 0; i < 256; i++) {
			double pt[3];
			sample_point(&samples, i, pt);
			magneto_sample(pt[0], pt[1], pt[2], samples.ata, &samples.norm_sum, &acc);
		}
		float output[4][3];
		assert(solve(output, &samples) == 0);
		check_calibration(output, &samples, 2e-5);
	}

	/* High hard-iron offset (|bias| >> radius). */
	{
		reset_faults();
		struct samples samples;
		memset(&samples, 0, sizeof(samples));
		samples.radius = 0.45;
		samples.bias[0] = 18.0;
		samples.bias[1] = -24.0;
		samples.bias[2] = 15.0;
		double t[3][3] = {
			{1.15, 0.05, -0.03},
			{0.05, 0.85, 0.04},
			{-0.03, 0.04, 1.05},
		};
		memcpy(samples.transform, t, sizeof(t));
		samples.count = 300;
		double acc = 0;
		for (unsigned i = 0; i < 300; i++) {
			double pt[3];
			sample_point(&samples, i, pt);
			magneto_sample(pt[0], pt[1], pt[2], samples.ata, &samples.norm_sum, &acc);
		}
		float output[4][3];
		assert(solve(output, &samples) == 0);
		check_calibration(output, &samples, 2e-4);
	}

	/* Near-rank-5 boundary (tiny noise) and full-rank-6 noisy ellipsoid. */
	{
		const double noises[2] = {1e-5, 2e-3};
		const double tols[2] = {2e-4, 2e-2};
		for (int k = 0; k < 2; k++) {
			reset_faults();
			struct samples samples;
			float output[4][3];
			make_noisy_samples(&samples, noises[k]);
			assert(solve(output, &samples) == 0);
			assert(jacobi_calls == 3);
			check_calibration(output, &samples, tols[k]);
		}
	}
}

static void test_invalid(void)
{
	struct samples samples;
	reset_faults();
	make_samples(&samples, 0);
	samples.ata[7] = NAN;
	expect_failure(&samples, -EINVAL);
	make_samples(&samples, 0);
	samples.norm_sum = INFINITY;
	expect_failure(&samples, -EINVAL);
	samples.norm_sum = 1;
	samples.count = 0;
	expect_failure(&samples, -EINVAL);
	samples.count = -1;
	expect_failure(&samples, -EINVAL);
	samples.count = DBL_MAX;
	samples.norm_sum = DBL_MIN;
	expect_failure(&samples, -ERANGE);
	make_samples(&samples, 0);
	samples.norm_sum = DBL_MIN;
	expect_failure(&samples, -ERANGE);
	samples.norm_sum = DBL_MAX / 100;
	expect_failure(&samples, -ERANGE);
	for (int i = 0; i < 100; i++) {
		samples.ata[i] = DBL_MAX;
	}
	samples.norm_sum = 100;
	samples.count = 100;
	expect_failure(&samples, -EDOM);
}

static void test_singular(void)
{
	struct samples samples = {0};
	reset_faults();
	for (int i = 0; i < 128; i++) {
		magneto_sample(0.5, 0.25, 0.125, samples.ata, &samples.norm_sum, &samples.count);
	}
	expect_failure(&samples, -EDOM);
	memset(&samples, 0, sizeof(samples));
	for (int i = 0; i < 128; i++) {
		double angle = i * 0.1;
		magneto_sample(cos(angle), sin(angle), 0, samples.ata, &samples.norm_sum, &samples.count);
	}
	expect_failure(&samples, -EDOM);
}

static void test_allocation(void)
{
	struct samples samples;
	reset_faults();
	make_samples(&samples, 0);
	allocation_failure = true;
	expect_failure(&samples, -ENOMEM);
	allocation_failure = false;
	float output[4][3];
	assert(solve(output, &samples) == 0);
	check_calibration(output, &samples, 2e-5);
	assert(outstanding_allocations == 0);
}

static void test_helpers(void)
{
	/* Exercise all 3 Jacobi stages and both Cholesky stages on rank-6 noisy data. */
	struct samples noisy;
	make_noisy_samples(&noisy, 2e-3);
	for (unsigned stage = 1; stage <= 3; stage++) {
		reset_faults();
		fail_jacobi_at = stage;
		expect_failure(&noisy, -EAGAIN);
		reset_faults();
		negative_jacobi_at = stage;
		expect_failure(&noisy, -EDOM);
		reset_faults();
		zero_vectors_at = stage;
		expect_failure(&noisy, -EDOM);
		reset_faults();
		nonfinite_jacobi_at = stage;
		expect_failure(&noisy, -EDOM);
	}
	for (unsigned stage = 1; stage <= 2; stage++) {
		reset_faults();
		fail_cholesky_at = stage;
		expect_failure(&noisy, -EDOM);
	}

	/* Exercise rank-5 exact path (2 Jacobi stages, 2 Cholesky stages). */
	struct samples exact;
	make_samples(&exact, 0);
	for (unsigned stage = 1; stage <= 2; stage++) {
		reset_faults();
		fail_jacobi_at = stage;
		expect_failure(&exact, -EAGAIN);
		reset_faults();
		negative_jacobi_at = stage;
		expect_failure(&exact, -EDOM);
		reset_faults();
		zero_vectors_at = stage;
		expect_failure(&exact, -EDOM);
		reset_faults();
		nonfinite_jacobi_at = stage;
		expect_failure(&exact, -EDOM);
		reset_faults();
		fail_cholesky_at = stage;
		expect_failure(&exact, -EDOM);
	}
}

static void test_reentrant(void)
{
	struct samples samples;
	float output[4][3];
	reset_faults();
	make_samples(&samples, 0);
	nested_solve = true;
	assert(solve(output, &samples) == 0);
	check_calibration(output, &samples, 2e-5);
	assert(outstanding_allocations == 0);
}

int main(int argc, char **argv)
{
	if (argc == 2 && strcmp(argv[1], "--dump-valid") == 0) {
		test_valid(true);
		return 0;
	}
	const char *selected = argc == 2 ? argv[1] : "all";
	bool all = strcmp(selected, "all") == 0;
	if (all || strcmp(selected, "valid") == 0) test_valid(false);
	if (all || strcmp(selected, "edges") == 0) test_edge_cases();
	if (all || strcmp(selected, "invalid") == 0) test_invalid();
	if (all || strcmp(selected, "singular") == 0) test_singular();
	if (all || strcmp(selected, "allocation") == 0) test_allocation();
	if (all || strcmp(selected, "helpers") == 0) test_helpers();
	if (all || strcmp(selected, "reentrant") == 0) test_reentrant();
	puts("magneto calibration contract passed");
	return 0;
}
