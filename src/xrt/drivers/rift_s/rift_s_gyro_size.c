// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Learns how much too little or too much turning the gyroscope of the headset measures.
 * @ingroup drv_rift_s
 */
#include "rift_s_gyro_size.h"

#include "os/os_file.h"
#include "util/u_time.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define N RIFT_S_GYRO_SIZE_VALUES

//! Two poses are compared when they are this far apart.
#define WINDOW_NS (500LL * U_TIME_1MS_IN_NS)
#define WINDOW_MAX_NS (900LL * U_TIME_1MS_IN_NS)
//! With a larger gap between samples the turning isn't known.
#define SAMPLE_GAP_NS (20LL * U_TIME_1MS_IN_NS)
//! Error of a comparison: a part that is always there, and one for each radian of turning.
#define ERROR_RAD 3.5e-4
#define ERROR_SHARE 0.0015
//! What a comparison still counts after each further one. Half after 350, some minutes of moving about.
#define KEEP 0.998
//! A sensor is not worse than this. More means that something else is wrong.
#define LIMIT 0.02f
//! The cameras' own size is no better known: in a simulation with a perfect gyroscope they saw 0.14 % less turning.
//! No number of comparisons makes that better.
#define CAMERAS 0.0015
//! Used once it is this sure, and then followed at most this much a second.
#define SURE_ENOUGH RIFT_S_GYRO_SIZE_SURE_ENOUGH
#define STEP_PER_S 0.0005f

static void
quat_mul(const double a[4], const double b[4], double out[4])
{
	double r[4] = {a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
	               a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
	               a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
	               a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
	double n = 1 / sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]);
	for (int i = 0; i < 4; i++) {
		out[i] = r[i] * n;
	}
}

static void
quat_inverse(const double q[4], double out[4])
{
	out[0] = -q[0], out[1] = -q[1], out[2] = -q[2], out[3] = q[3];
}

static void
quat_matrix(const double q[4], double m[3][3])
{
	const double x = q[0], y = q[1], z = q[2], w = q[3];
	m[0][0] = 1 - 2 * (y * y + z * z), m[0][1] = 2 * (x * y - z * w), m[0][2] = 2 * (x * z + y * w);
	m[1][0] = 2 * (x * y + z * w), m[1][1] = 1 - 2 * (x * x + z * z), m[1][2] = 2 * (y * z - x * w);
	m[2][0] = 2 * (x * z - y * w), m[2][1] = 2 * (y * z + x * w), m[2][2] = 1 - 2 * (x * x + y * y);
}

static void
quat_exp(const double v[3], double out[4])
{
	const double a = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
	const double s = a > 1e-9 ? sin(a / 2) / a : 0.5;
	out[0] = v[0] * s, out[1] = v[1] * s, out[2] = v[2] * s, out[3] = cos(a / 2);
}

static void
quat_log(const double q[4], double out[3])
{
	const double sign = q[3] < 0 ? -1 : 1;
	const double s = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
	const double k = s > 1e-9 ? 2 * atan2(s, sign * q[3]) / s : 2;
	for (int i = 0; i < 3; i++) {
		out[i] = sign * q[i] * k;
	}
}

static double
length(const double v[3])
{
	return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

//! Turning on from @p s at the rate @p rate for @p dt seconds.
static struct rift_s_gyro_size_sample
turned_on(const struct rift_s_gyro_size_sample *s, const double rate[3], double dt)
{
	struct rift_s_gyro_size_sample out = *s;
	double v[3], half[3], step[4], mid[4], m[3][3];
	for (int i = 0; i < 3; i++) {
		v[i] = rate[i] * dt, half[i] = v[i] / 2;
	}
	quat_exp(v, step);
	quat_mul(s->q, step, out.q);
	quat_exp(half, step);
	quat_mul(s->q, step, mid);
	quat_matrix(mid, m);
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			out.turned[i] += m[i][j] * v[j];
			out.frames[i][j] += m[i][j] * dt;
		}
	}
	return out;
}

static bool
turning_at(const struct rift_s_gyro_size *g, int64_t ts_ns, struct rift_s_gyro_size_sample *out)
{
	uint32_t low = 0, high = g->count; // How many samples ago: the first that isn't later than ts_ns.
#define AGO(n) g->samples[(g->last + RIFT_S_GYRO_SIZE_SAMPLES - (n)) % RIFT_S_GYRO_SIZE_SAMPLES]
	while (low < high) {
		uint32_t mid = (low + high) / 2;
		if (AGO(mid).ts_ns <= ts_ns) {
			high = mid;
		} else {
			low = mid + 1;
		}
	}
	if (low == g->count || low == 0) {
		return false; // Too old, or not all samples up to it have come yet.
	}
	const struct rift_s_gyro_size_sample *a = &AGO(low), *b = &AGO(low - 1);
#undef AGO
	const double share = (double)(ts_ns - a->ts_ns) / (double)(b->ts_ns - a->ts_ns);
	double rate[3], middle[3];
	for (int i = 0; i < 3; i++) {
		rate[i] = a->rate[i] + (b->rate[i] - a->rate[i]) * share;
		middle[i] = (a->rate[i] + rate[i]) / 2;
	}
	*out = turned_on(a, middle, (double)(ts_ns - a->ts_ns) / U_TIME_1S_IN_NS);
	memcpy(out->rate, rate, sizeof(rate));
	out->ts_ns = ts_ns;
	return true;
}

//! Solve for the values, and how sure the size is.
static bool
solve(const struct rift_s_gyro_size *g, double x[N], double *out_variance)
{
	double m[N][N + 2];
	for (int i = 0; i < N; i++) {
		memcpy(m[i], g->normal[i], sizeof(g->normal[i]));
		m[i][N] = g->right[i];
		m[i][N + 1] = i == 0 ? 1 : 0;
	}
	for (int c = 0; c < N; c++) {
		int best = c;
		for (int r = c + 1; r < N; r++) {
			if (fabs(m[r][c]) > fabs(m[best][c])) {
				best = r;
			}
		}
		if (!(fabs(m[best][c]) > 1e-12)) {
			return false;
		}
		for (int k = 0; k < N + 2; k++) {
			double t = m[c][k];
			m[c][k] = m[best][k], m[best][k] = t;
		}
		for (int r = 0; r < N; r++) {
			if (r == c) {
				continue;
			}
			const double f = m[r][c] / m[c][c];
			for (int k = c; k < N + 2; k++) {
				m[r][k] -= f * m[c][k];
			}
		}
	}
	for (int i = 0; i < N; i++) {
		x[i] = m[i][N] / m[i][i];
	}
	*out_variance = m[0][N + 1] / m[0][0];
	return true;
}

//! What is known without any comparison: about nothing of the size, the others small.
static void
add_beforehand(struct rift_s_gyro_size *g, double learned, double sure, double share)
{
	const double weight = share / (sure * sure);
	g->normal[0][0] += weight;
	g->right[0] += weight * learned;
	for (int i = 1; i < 4; i++) {
		g->normal[i][i] += share / (0.05 * 0.05);
	}
	g->normal[4][4] += share / (0.003 * 0.003);
}

void
rift_s_gyro_size_init(struct rift_s_gyro_size *g, float learned, float sure)
{
	memset(g, 0, sizeof(*g));
	if (!isfinite(learned) || !(sure > 0) || fabsf(learned) > LIMIT) {
		learned = 0, sure = 0.01f;
	}
	g->misfit = 1;
	g->learned = learned;
	g->sure = sure;
	g->now = sure <= SURE_ENOUGH ? learned : 0;
	// The temperature may be another one now.
	add_beforehand(g, learned, fmax(sure, 0.003), 1);
}

void
rift_s_gyro_size_imu(struct rift_s_gyro_size *g, int64_t ts_ns, const struct xrt_vec3 *gyro)
{
	const double rate[3] = {gyro->x, gyro->y, gyro->z};
	struct rift_s_gyro_size_sample next = {.ts_ns = ts_ns, .q = {0, 0, 0, 1}};
	if (g->count > 0) {
		const struct rift_s_gyro_size_sample *last = &g->samples[g->last];
		if (ts_ns <= last->ts_ns) {
			return;
		}
		if (ts_ns - last->ts_ns > SAMPLE_GAP_NS) {
			g->count = 0;
			g->have_pose = false;
		} else {
			const double dt = (double)(ts_ns - last->ts_ns) / U_TIME_1S_IN_NS;
			double middle[3];
			for (int i = 0; i < 3; i++) {
				middle[i] = (last->rate[i] + rate[i]) / 2;
			}
			next = turned_on(last, middle, dt);
			next.ts_ns = ts_ns;

			const float to = g->sure <= SURE_ENOUGH ? g->learned : g->now;
			const float step = STEP_PER_S * (float)dt;
			g->now += fminf(step, fmaxf(-step, to - g->now));
		}
	}
	memcpy(next.rate, rate, sizeof(rate));
	g->last = (g->last + 1) % RIFT_S_GYRO_SIZE_SAMPLES;
	g->samples[g->last] = next;
	if (g->count < RIFT_S_GYRO_SIZE_SAMPLES) {
		g->count++;
	}
}

static void
compare(struct rift_s_gyro_size *g,
        const struct rift_s_gyro_size_sample *a,
        const struct rift_s_gyro_size_sample *b,
        const double seen[4])
{
	double inverse[4], measured[4], turn[3], difference[3], frame[3][3], rot[3][3];
	quat_inverse(a->q, inverse);
	quat_mul(inverse, b->q, measured);
	quat_log(measured, turn);
	quat_matrix(a->q, frame);
	quat_matrix(measured, rot);
	quat_inverse(measured, inverse);
	quat_mul(seen, inverse, inverse);
	quat_log(inverse, difference);

	double row[3][N] = {0};
	for (int i = 0; i < 3; i++) {
		for (int k = 0; k < 3; k++) {
			row[i][0] += frame[k][i] * (b->turned[k] - a->turned[k]);
			row[i][4] += rot[i][k] * b->rate[k];
			for (int j = 0; j < 3; j++) {
				row[i][1 + j] += frame[k][i] * (b->frames[k][j] - a->frames[k][j]);
			}
		}
		row[i][4] -= a->rate[i];
	}

	double x[N], variance;
	if (!solve(g, x, &variance)) {
		return;
	}
	double error[3];
	for (int i = 0; i < 3; i++) {
		error[i] = difference[i];
		for (int j = 0; j < N; j++) {
			error[i] -= row[i][j] * x[j];
		}
	}
	const double thought = hypot(ERROR_RAD, ERROR_SHARE * length(turn));
	const double off = length(error) / thought;
	// At first the values themselves may be off, and a correction by the room or a lost picture says nothing.
	const double allowed = g->used < 40 ? 30 : 6 * sqrt(fmax(1, g->misfit));
	if (!(off < allowed)) {
		g->refused++;
		// All of them: then it is the values that are wrong.
		if (++g->refused_in_a_row > 40) {
			const uint32_t refused = g->refused;
			rift_s_gyro_size_init(g, 0, 0.01f);
			g->refused = refused;
		}
		return;
	}
	g->refused_in_a_row = 0;
	g->used++;
	g->misfit += (off * off / 3 - g->misfit) * fmax(0.01, 1.0 / (g->used + 1));

	const double weight = 1 / (thought * thought);
	for (int i = 0; i < N; i++) {
		for (int j = 0; j < N; j++) {
			g->normal[i][j] *= KEEP;
			for (int k = 0; k < 3; k++) {
				g->normal[i][j] += weight * row[k][i] * row[k][j];
			}
		}
		g->right[i] *= KEEP;
		for (int k = 0; k < 3; k++) {
			g->right[i] += weight * row[k][i] * difference[k];
		}
	}
	// So that a head that keeps still doesn't make them unknown.
	add_beforehand(g, 0, 0.01, 1 - KEEP);

	if (solve(g, x, &variance) && fabs(x[0]) < LIMIT) {
		g->learned = (float)x[0];
		// Twice, because neighbouring comparisons share a pose and with it its error.
		g->sure = (float)hypot(CAMERAS, 2 * sqrt(variance * fmax(0.25, g->misfit)));
		g->later_s = (float)x[4];
	} else {
		g->sure = 0.01f;
	}
}

void
rift_s_gyro_size_pose(struct rift_s_gyro_size *g, int64_t ts_ns, const struct xrt_quat *orientation)
{
	const double q[4] = {orientation->x, orientation->y, orientation->z, orientation->w};
	if (g->have_pose && ts_ns - g->pose_ns < WINDOW_NS && ts_ns > g->pose_ns) {
		return;
	}
	struct rift_s_gyro_size_sample a, b;
	if (g->have_pose && ts_ns > g->pose_ns && ts_ns - g->pose_ns <= WINDOW_MAX_NS) {
		if (!turning_at(g, ts_ns, &b)) {
			return; // The next one will do.
		}
		if (turning_at(g, g->pose_ns, &a)) {
			double inverse[4], seen[4];
			quat_inverse(g->pose_q, inverse);
			quat_mul(inverse, q, seen);
			compare(g, &a, &b, seen);
		}
	}
	g->have_pose = true;
	g->pose_ns = ts_ns;
	memcpy(g->pose_q, q, sizeof(q));
}

void
rift_s_gyro_size_lost(struct rift_s_gyro_size *g)
{
	g->have_pose = false;
}

bool
rift_s_gyro_size_load(const char *path, float *out_learned, float *out_sure)
{
	FILE *file = fopen(path, "r");
	if (file == NULL) {
		return false;
	}
	float learned, sure;
	const int count = fscanf(file, "size_percent=%f sure_percent=%f", &learned, &sure);
	fclose(file);
	learned /= 100, sure /= 100;
	if (count != 2 || !isfinite(learned) || fabsf(learned) >= LIMIT || !(sure > 0) || sure > 0.01f) {
		return false;
	}
	*out_learned = learned;
	*out_sure = sure;
	return true;
}

bool
rift_s_gyro_size_save(const char *path, float learned, float sure)
{
	char temp[1100];
	snprintf(temp, sizeof(temp), "%s.tmp", path);
	FILE *file = fopen(temp, "w");
	if (file == NULL) {
		return false;
	}
	fprintf(file, "size_percent=%.3f sure_percent=%.3f\n", learned * 100, sure * 100);
	return fclose(file) == 0 && os_file_replace(temp, path);
}
