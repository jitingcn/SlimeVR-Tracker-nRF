// magneto 1.4 magnetometer/accelerometer calibration code
// from http://sailboatinstruments.blogspot.com/2011/08/improved-magnetometer-calibration.html

#include <errno.h>
#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>
#include <zephyr/kernel.h>

#include "magneto1_4.h"

/* Each call owns one heap allocation. Only S22a and v1 cross phases:
 * reduction/eigenproblem -> reconstruction. Union members are never live
 * across a phase transition, so speculative/manual fits do not share scratch.
 */
struct magneto_workspace {
	double S22a[24];
	double v1[6];
	union {
		struct {
			double S[36];
			double V[36];
			double B[36];
		} eigen;
		struct {
			double v2[4];
			double U[3];
			double Q[9];
			double L[9];
			double B[3];
			double V3[9];
			double SQ[9];
			double A_1[9];
		} reconstruction;
	} phase;
};

static bool finite_values(const double *values, size_t count)
{
	for (size_t i = 0; i < count; i++) {
		if (!isfinite(values[i])) {
			return false;
		}
	}
	return true;
}

static int magneto_cholesky_factor(double *A, int n)
{
	for (int i = 0; i < n; i++) {
		for (int j = 0; j <= i; j++) {
			double sum = A[i * n + j];
			for (int k = 0; k < j; k++) {
				sum -= A[i * n + k] * A[j * n + k];
			}
			if (i == j) {
				if (!isfinite(sum) || sum <= 0.0) {
					return -1;
				}
				A[i * n + i] = sqrt(sum);
			} else {
				double v = sum / A[j * n + j];
				if (!isfinite(v)) {
					return -1;
				}
				A[i * n + j] = v;
			}
		}
	}
	return 0;
}

static int magneto_cholesky_solve(const double *L, const double *b, double *x, int n)
{
	for (int i = 0; i < n; i++) {
		double sum = b[i];
		for (int k = 0; k < i; k++) {
			sum -= L[i * n + k] * x[k];
		}
		x[i] = sum / L[i * n + i];
		if (!isfinite(x[i])) {
			return -1;
		}
	}
	for (int i = n - 1; i >= 0; i--) {
		double sum = x[i];
		for (int k = i + 1; k < n; k++) {
			sum -= L[k * n + i] * x[k];
		}
		x[i] = sum / L[i * n + i];
		if (!isfinite(x[i])) {
			return -1;
		}
	}
	return 0;
}

static int magneto_sym_jacobi(double *A, double *V, int n, int max_sweeps)
{
	if (max_sweeps <= 0) {
		return -EAGAIN;
	}
	size_t count = (size_t)n * (size_t)n;
	if (!finite_values(A, count)) {
		return -EDOM;
	}

	memset(V, 0, count * sizeof(*V));
	for (int i = 0; i < n; i++) {
		V[i * n + i] = 1.0;
	}

	double scale = 0.0;
	for (size_t i = 0; i < count; i++) {
		double a = fabs(A[i]);
		if (a > scale) {
			scale = a;
		}
	}
	if (!isfinite(scale)) {
		return -EDOM;
	}
	if (scale == 0.0) {
		return 0;
	}

	double inv_scale = 1.0 / scale;
	for (int i = 0; i < n; i++) {
		A[i * n + i] *= inv_scale;
		for (int j = i + 1; j < n; j++) {
			double sym = 0.5 * (A[i * n + j] + A[j * n + i]) * inv_scale;
			A[i * n + j] = sym;
			A[j * n + i] = sym;
		}
	}

	bool converged = false;
	for (int sweep = 0; sweep < max_sweeps; sweep++) {
		double max_off = 0.0;
		for (int p = 0; p < n; p++) {
			for (int q = p + 1; q < n; q++) {
				double apq = fabs(A[p * n + q]);
				if (!isfinite(apq)) {
					return -EDOM;
				}
				if (apq > max_off) {
					max_off = apq;
				}
			}
		}
		if (max_off <= 1e-14) {
			converged = true;
			break;
		}

		for (int p = 0; p < n; p++) {
			for (int q = p + 1; q < n; q++) {
				double apq = A[p * n + q];
				if (fabs(apq) <= 1e-16) {
					continue;
				}
				double tau = (A[q * n + q] - A[p * n + p]) / (2.0 * apq);
				double at = fabs(tau);
				double t;
				if (at > 1e150) {
					t = 0.5 / tau;
				} else if (at > 1.0) {
					double r = 1.0 / at;
					t = (tau >= 0.0 ? 1.0 : -1.0) / (at * (1.0 + sqrt(1.0 + r * r)));
				} else {
					t = (tau >= 0.0 ? 1.0 : -1.0) / (at + sqrt(1.0 + at * at));
				}
				double c = 1.0 / sqrt(1.0 + t * t);
				double s = t * c;
				double tr = s / (1.0 + c);
				double h = t * apq;

				A[p * n + p] -= h;
				A[q * n + q] += h;
				A[p * n + q] = 0.0;
				A[q * n + p] = 0.0;

				for (int k = 0; k < n; k++) {
					if (k != p && k != q) {
						double g = A[k * n + p];
						double y = A[k * n + q];
						double gp = g - s * (y + g * tr);
						double yq = y + s * (g - y * tr);
						A[k * n + p] = gp;
						A[p * n + k] = gp;
						A[k * n + q] = yq;
						A[q * n + k] = yq;
					}
				}
				for (int k = 0; k < n; k++) {
					double g = V[k * n + p];
					double y = V[k * n + q];
					V[k * n + p] = g - s * (y + g * tr);
					V[k * n + q] = y + s * (g - y * tr);
				}
			}
		}
	}

	if (!converged) {
		double max_off = 0.0;
		for (int p = 0; p < n; p++) {
			for (int q = p + 1; q < n; q++) {
				double apq = fabs(A[p * n + q]);
				if (!isfinite(apq)) {
					return -EDOM;
				}
				if (apq > max_off) {
					max_off = apq;
				}
			}
		}
		if (max_off > 1e-14) {
			return -EAGAIN;
		}
	}

	for (int i = 0; i < n; i++) {
		A[i * n + i] *= scale;
		for (int j = i + 1; j < n; j++) {
			A[i * n + j] = 0.0;
			A[j * n + i] = 0.0;
		}
	}

	if (!finite_values(A, count) || !finite_values(V, count)) {
		return -EDOM;
	}
	return 0;
}

static void apply_C(const double x[6], double out[6])
{
	out[0] = 0.5 * (x[1] + x[2]);
	out[1] = 0.5 * (x[0] + x[2]);
	out[2] = 0.5 * (x[0] + x[1]);
	out[3] = -0.25 * x[3];
	out[4] = -0.25 * x[4];
	out[5] = -0.25 * x[5];
}

/* Quadratic form x^T * C^-1 * x for the ellipsoid constraint 4*J2 - I1^2 > 0. */
static double quad_H(const double x[6])
{
	return 2.0 * (x[0] * x[1] + x[1] * x[2] + x[2] * x[0])
		- (x[0] * x[0] + x[1] * x[1] + x[2] * x[2])
		- 4.0 * (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
}

static bool normalize_columns(double *V, int n)
{
	for (int col = 0; col < n; col++) {
		double norm_sq = 0.0;
		for (int row = 0; row < n; row++) {
			double v = V[row * n + col];
			norm_sq += v * v;
		}
		double norm = sqrt(norm_sq);
		if (!isfinite(norm) || norm <= 0.0) {
			return false;
		}
		for (int row = 0; row < n; row++) {
			V[row * n + col] /= norm;
		}
	}
	return true;
}

#ifndef MAGNETO_CHOLESKY_FACTOR
#define MAGNETO_CHOLESKY_FACTOR magneto_cholesky_factor
#endif
#ifndef MAGNETO_SYM_JACOBI
#define MAGNETO_SYM_JACOBI magneto_sym_jacobi
#endif

void magneto_sample(double x, double y, double z, double *ata, double *norm_sum, double *sample_count)
{
	*sample_count += 1.0;
	*norm_sum += sqrt(x * x + y * y + z * z);

	double D[10] = {
		x * x,
		y * y,
		z * z,
		2.0 * y * z,
		2.0 * x * z,
		2.0 * x * y,
		2.0 * x,
		2.0 * y,
		2.0 * z,
		1.0
	};

	for (int i = 0; i < 10; i++) {
		double di = D[i];
		for (int j = i; j < 10; j++) {
			double val = ata[i * 10 + j] + di * D[j];
			ata[i * 10 + j] = val;
			ata[j * 10 + i] = val;
		}
	}
}

int magneto_current_calibration(float BAinv[4][3], double *ata, double norm_sum, double sample_count)
{
	if (BAinv == NULL || ata == NULL || !isfinite(norm_sum) || norm_sum <= 0.0
		|| !isfinite(sample_count) || sample_count <= 0.0 || !finite_values(ata, 100)) {
		return -EINVAL;
	}

	double hm = norm_sum / sample_count;
	if (!isfinite(hm) || hm <= 0.0) {
		return -ERANGE;
	}

	struct magneto_workspace *workspace = k_malloc(sizeof(*workspace));
	if (workspace == NULL) {
		return -ENOMEM;
	}
	int err = -EDOM;

	/* Reuse V[36] for the 4x4 S22 Cholesky factor before eigendecomposition. */
	double *S22 = workspace->phase.eigen.V;
	for (int r = 0; r < 4; r++) {
		for (int c = r; c < 4; c++) {
			double sym = 0.5 * (ata[(6 + r) * 10 + (6 + c)] + ata[(6 + c) * 10 + (6 + r)]);
			S22[r * 4 + c] = sym;
			S22[c * 4 + r] = sym;
		}
	}

	if (MAGNETO_CHOLESKY_FACTOR(S22, 4) < 0) {
		goto cleanup;
	}

	/* Solve S22 * S22a = S12^T column by column (4x6). */
	double *S22a = workspace->S22a;
	for (int j = 0; j < 6; j++) {
		double rhs[4];
		double col[4];
		for (int r = 0; r < 4; r++) {
			rhs[r] = 0.5 * (ata[j * 10 + (6 + r)] + ata[(6 + r) * 10 + j]);
		}
		if (magneto_cholesky_solve(S22, rhs, col, 4) < 0) {
			goto cleanup;
		}
		for (int r = 0; r < 4; r++) {
			S22a[r * 6 + j] = col[r];
		}
	}

	/* Symmetric 6x6 Schur complement S = sym(S11 - S12 * S22a). */
	double *S = workspace->phase.eigen.S;
	double s11_scale = 0.0;
	for (int i = 0; i < 6; i++) {
		for (int j = i; j < 6; j++) {
			double s11 = 0.5 * (ata[i * 10 + j] + ata[j * 10 + i]);
			if (fabs(s11) > s11_scale) {
				s11_scale = fabs(s11);
			}
			double val = s11;
			for (int r = 0; r < 4; r++) {
				double s12_ir = 0.5 * (ata[i * 10 + (6 + r)] + ata[(6 + r) * 10 + i]);
				double s12_jr = 0.5 * (ata[j * 10 + (6 + r)] + ata[(6 + r) * 10 + j]);
				val -= 0.5 * (s12_ir * S22a[r * 6 + j] + s12_jr * S22a[r * 6 + i]);
			}
			S[i * 6 + j] = val;
			S[j * 6 + i] = val;
		}
	}
	if (!finite_values(S22a, 24) || !finite_values(S, 36)) {
		goto cleanup;
	}

	/* Eigendecompose PSD Schur complement S = V * D * V^T. */
	double *V = workspace->phase.eigen.V;
	int jerr = MAGNETO_SYM_JACOBI(S, V, 6, 50);
	if (jerr < 0) {
		err = jerr;
		goto cleanup;
	}
	if (!finite_values(S, 36) || !finite_values(V, 36) || !normalize_columns(V, 6)) {
		goto cleanup;
	}

	double d[6];
	double d_max = 0.0;
	for (int i = 0; i < 6; i++) {
		d[i] = S[i * 6 + i];
		if (!isfinite(d[i])) {
			goto cleanup;
		}
		if (d[i] > d_max) {
			d_max = d[i];
		}
	}
	if (d_max <= 0.0) {
		goto cleanup;
	}

	double neg_tol = fmin(0.01 * d_max, fmax(1e-8 * d_max, 1e-11 * s11_scale));
	double null_tol = fmin(0.01 * d_max, fmax(1e-12 * d_max, 1e-13 * s11_scale));
	int active_idx[6];
	int rank = 0;
	int null_idx = -1;
	for (int i = 0; i < 6; i++) {
		if (d[i] < -neg_tol) {
			goto cleanup;
		}
		if (d[i] > null_tol) {
			active_idx[rank++] = i;
		} else {
			null_idx = i;
		}
	}
	if (rank < 5) {
		goto cleanup;
	}

	double *v1 = workspace->v1;
	bool solved_v1 = false;
	if (rank == 5) {
		double z[6];
		for (int i = 0; i < 6; i++) {
			z[i] = V[i * 6 + null_idx];
		}
		double qh = quad_H(z);
		if (!isfinite(qh) || fabs(qh) <= 1e-11) {
			goto cleanup;
		}
		if (qh > 1e-11) {
			memcpy(v1, z, sizeof(z));
			solved_v1 = true;
		}
	}

	if (!solved_v1) {
		/* Form B = V_r * D_r^(1/2) (6 x rank) and solve symmetric M = B^T * C * B. */
		double *B = workspace->phase.eigen.B;
		for (int j = 0; j < rank; j++) {
			int col = active_idx[j];
			double sd = sqrt(d[col]);
			for (int i = 0; i < 6; i++) {
				B[i * rank + j] = V[i * 6 + col] * sd;
			}
		}

		double *M = S;
		for (int b = 0; b < rank; b++) {
			double col_b[6];
			double cb[6];
			for (int i = 0; i < 6; i++) {
				col_b[i] = B[i * rank + b];
			}
			apply_C(col_b, cb);
			for (int a = 0; a <= b; a++) {
				double sum = 0.0;
				for (int i = 0; i < 6; i++) {
					sum += B[i * rank + a] * cb[i];
				}
				M[a * rank + b] = sum;
				M[b * rank + a] = sum;
			}
		}

		double *U = V;
		jerr = MAGNETO_SYM_JACOBI(M, U, rank, 50);
		if (jerr < 0) {
			err = jerr;
			goto cleanup;
		}
		if (!finite_values(M, (size_t)rank * (size_t)rank)
			|| !finite_values(U, (size_t)rank * (size_t)rank)
			|| !normalize_columns(U, rank)) {
			goto cleanup;
		}

		int best_idx = 0;
		double max_val = M[0];
		double second_val = -DBL_MAX;
		for (int i = 1; i < rank; i++) {
			double ev = M[i * rank + i];
			if (ev > max_val) {
				second_val = max_val;
				max_val = ev;
				best_idx = i;
			} else if (ev > second_val) {
				second_val = ev;
			}
		}
		if (!isfinite(max_val) || max_val <= 0.0
			|| second_val >= max_val - 1e-12 * max_val) {
			goto cleanup;
		}

		double bu[6] = {0};
		for (int j = 0; j < rank; j++) {
			double uj = U[j * rank + best_idx];
			for (int i = 0; i < 6; i++) {
				bu[i] += B[i * rank + j] * uj;
			}
		}
		apply_C(bu, v1);
	}

	/* Normalize v1, verify ellipsoid constraint, and canonicalize sign. */
	{
		double norm_sq = 0.0;
		for (int i = 0; i < 6; i++) {
			norm_sq += v1[i] * v1[i];
		}
		double norm = sqrt(norm_sq);
		if (!isfinite(norm) || norm <= 0.0) {
			goto cleanup;
		}
		for (int i = 0; i < 6; i++) {
			v1[i] /= norm;
		}
		double qh = quad_H(v1);
		if (!isfinite(qh) || qh <= 0.0) {
			goto cleanup;
		}
		if (v1[0] < 0.0) {
			for (int i = 0; i < 6; i++) {
				v1[i] = -v1[i];
			}
		}
	}

	/* Calculate v2 = S22a * v1 (4x1 = 4x6 * 6x1). */
	double *v2 = workspace->phase.reconstruction.v2;
	for (int r = 0; r < 4; r++) {
		double sum = 0.0;
		for (int c = 0; c < 6; c++) {
			sum += S22a[r * 6 + c] * v1[c];
		}
		v2[r] = sum;
	}
	if (!finite_values(v2, 4)) {
		goto cleanup;
	}

	double *U = workspace->phase.reconstruction.U;
	double *Q = workspace->phase.reconstruction.Q;
	Q[0] = v1[0];
	Q[1] = v1[5];
	Q[2] = v1[4];
	Q[3] = v1[5];
	Q[4] = v1[1];
	Q[5] = v1[3];
	Q[6] = v1[4];
	Q[7] = v1[3];
	Q[8] = v1[2];

	U[0] = -v2[0];
	U[1] = -v2[1];
	U[2] = -v2[2];
	double J = -v2[3];

	/* Solve Q * B = -U via Cholesky (no explicit matrix inverse). */
	double *B3 = workspace->phase.reconstruction.B;
	double *L = workspace->phase.reconstruction.L;
	memcpy(L, Q, 9 * sizeof(*L));
	if (MAGNETO_CHOLESKY_FACTOR(L, 3) < 0 || magneto_cholesky_solve(L, U, B3, 3) < 0) {
		goto cleanup;
	}
	B3[0] = -B3[0];
	B3[1] = -B3[1];
	B3[2] = -B3[2];

	double btqb = 0.0;
	for (int i = 0; i < 3; i++) {
		double qb_i = Q[i * 3 + 0] * B3[0] + Q[i * 3 + 1] * B3[1] + Q[i * 3 + 2] * B3[2];
		btqb += B3[i] * qb_i;
	}
	if (!finite_values(B3, 3) || !isfinite(btqb) || !isfinite(btqb - J) || btqb - J <= 0.0) {
		goto cleanup;
	}

	/* Principal symmetric square root SQ = Q^(1/2) via 3x3 symmetric Jacobi. */
	double *V3 = workspace->phase.reconstruction.V3;
	jerr = MAGNETO_SYM_JACOBI(Q, V3, 3, 50);
	if (jerr < 0) {
		err = jerr;
		goto cleanup;
	}
	if (!finite_values(Q, 9) || !finite_values(V3, 9) || !normalize_columns(V3, 3)) {
		goto cleanup;
	}

	double s_root[3];
	for (int i = 0; i < 3; i++) {
		double ev = Q[i * 3 + i];
		if (!isfinite(ev) || ev <= 0.0) {
			goto cleanup;
		}
		s_root[i] = sqrt(ev);
	}

	double *SQ = workspace->phase.reconstruction.SQ;
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			SQ[i * 3 + j] =
				s_root[0] * V3[i * 3 + 0] * V3[j * 3 + 0] +
				s_root[1] * V3[i * 3 + 1] * V3[j * 3 + 1] +
				s_root[2] * V3[i * 3 + 2] * V3[j * 3 + 2];
		}
	}

	double *A_1 = workspace->phase.reconstruction.A_1;
	double hmb = sqrt(btqb - J);
	for (int i = 0; i < 9; i++) {
		A_1[i] = SQ[i] * hm / hmb;
	}

	/* Check the entire candidate before the first caller-visible write. */
	for (int i = 0; i < 3; i++) {
		if (!isfinite(B3[i]) || fabs(B3[i]) > (double)FLT_MAX) {
			err = -ERANGE;
			goto cleanup;
		}
	}
	for (int i = 0; i < 9; i++) {
		if (!isfinite(A_1[i]) || fabs(A_1[i]) > (double)FLT_MAX) {
			err = -ERANGE;
			goto cleanup;
		}
	}
	for (int i = 0; i < 3; i++) {
		if ((float)A_1[i * 3 + i] <= 0.0f) {
			err = -ERANGE;
			goto cleanup;
		}
	}

	for (int i = 0; i < 3; i++) {
		BAinv[0][i] = B3[i];
	}
	for (int i = 0; i < 3; i++) {
		BAinv[i + 1][0] = A_1[i * 3];
		BAinv[i + 1][1] = A_1[i * 3 + 1];
		BAinv[i + 1][2] = A_1[i * 3 + 2];
	}
	err = 0;

cleanup:
	k_free(workspace);
	return err;
}
