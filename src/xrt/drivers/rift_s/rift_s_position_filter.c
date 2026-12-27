// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Controller position/velocity filter driven by IMU acceleration and corrected by optical fixes.
 *
 * A Kalman filter with state [position, velocity, acceleration bias] for each axis
 * and the world-frame IMU acceleration as control input. Optical fixes arrive tens of
 * milliseconds after their capture time; they are fused at capture time and the retained IMU
 * inputs are replayed, as the Windows tracker does for delayed vision.
 * @ingroup drv_rift_s
 */
#include "rift_s_position_filter.h"

#include <math.h>
#include <string.h>

#define INITIAL_VELOCITY_VARIANCE (0.5 * 0.5)
#define INITIAL_BIAS_VARIANCE (0.5 * 0.5)
//! Three-axis chi-square bound of an innovation the coasting uncertainty explains, 99 %.
#define COAST_INNOVATION_CHI2 11.345
//! Longest single integration step; larger gaps are dropped radio packets.
#define MAX_STEP_S 0.05
//! Time constants: of the low-passed sensors, of their variation, and of how long a motion counts.
#define SENSOR_MEAN_S 0.2
#define SENSOR_VARIATION_S 0.1
#define MOTION_DECAY_S 0.3
//! The bias of a controller that lies still is what the accelerometer reads.
#define STILL_BIAS_S 0.2
//! Uncertainty of velocity and bias when a still controller starts to move.
#define STILL_VELOCITY_VARIANCE (0.03 * 0.03)
#define STILL_ACCEL_VARIANCE (0.05 * 0.05)
//! Largest mean acceleration, beyond the known bias, of a controller that lies still.
#define STILL_MAX_ACCEL 0.3
#define STILL_MAX_GYRO 0.1
//! Weight of a new innovation in the mean one.
#define STRAIN_WEIGHT 0.2

static bool
finite_position(const struct xrt_vec3 *p)
{
	return isfinite(p->x) && isfinite(p->y) && isfinite(p->z);
}

static struct rift_s_position_filter_input *
input_at(struct rift_s_position_filter *f, unsigned int i)
{
	return &f->history[(f->history_start + i) % RIFT_S_POSITION_FILTER_HISTORY];
}

static double
length3(double x, double y, double z)
{
	return sqrt(x * x + y * y + z * z);
}

//! Process noise at @p t, after this much motion lately. Without fixes, errors that they would show pile up.
static void
motion_noise(const struct rift_s_position_filter *f, timepoint_ns t, double motion, double *out_accel, double *out_bias)
{
	*out_accel = f->accel_noise_density;
	*out_bias = f->bias_random_walk;
	if (f->always_restless || f->strained || f->track_updates < RIFT_S_POSITION_FILTER_SETTLED_FIXES ||
	    t - f->last_fix_ns > T_CONSTELLATION_TRACK_MAX_GAP_NS) {
		return;
	}
	const double by_motion = RIFT_S_POSITION_FILTER_ACCEL_NOISE_PER_MOTION * motion;
	*out_accel = fmin(*out_accel, RIFT_S_POSITION_FILTER_CALM_ACCEL_NOISE_DENSITY + by_motion * by_motion);
	*out_bias = fmin(*out_bias, RIFT_S_POSITION_FILTER_CALM_BIAS_RANDOM_WALK +
	                                f->bias_random_walk * *out_accel / f->accel_noise_density);
}

static void
propagate_still(struct rift_s_position_filter_state *s, const double a[3], double walk, double dt)
{
	for (int i = 0; i < 3; i++) {
		s->x[i][1] = 0;
		s->x[i][2] += (a[i] - s->x[i][2]) * fmin(dt / STILL_BIAS_S, 1);
		for (int j = 0; j < 3; j++) {
			const double position = s->P[i][j][0][0];
			memset(s->P[i][j], 0, sizeof(s->P[i][j]));
			s->P[i][j][0][0] = position;
		}
		s->P[i][i][0][0] += walk * dt;
		s->P[i][i][1][1] = STILL_VELOCITY_VARIANCE;
		s->P[i][i][2][2] = STILL_ACCEL_VARIANCE;
	}
}

static void
propagate(const struct rift_s_position_filter *f,
          struct rift_s_position_filter_state *s,
          const struct rift_s_position_filter_input *in,
          timepoint_ns t)
{
	double dt = (double)(t - s->t) / U_TIME_1S_IN_NS;
	s->t = t;
	if (dt <= 0) {
		return;
	}
	if (dt > MAX_STEP_S) {
		dt = MAX_STEP_S;
	}
	const double a[3] = {in->accel.x, in->accel.y, in->accel.z};
	if (in->still) {
		propagate_still(s, a, f->strained ? RIFT_S_POSITION_FILTER_STRAINED_WALK : RIFT_S_POSITION_FILTER_STILL_WALK,
		                dt);
		return;
	}
	double accel_noise, bias_walk;
	motion_noise(f, t, in->motion, &accel_noise, &bias_walk);
	const double F[3][3] = {{1, dt, -0.5 * dt * dt}, {0, 1, -dt}, {0, 0, 1}};
	for (int axis = 0; axis < 3; axis++) {
		double *x = s->x[axis];
		double u = a[axis] - x[2];
		x[0] += x[1] * dt + 0.5 * u * dt * dt;
		x[1] += u * dt;

		for (int other = axis; other < 3; other++) {
			double FP[3][3] = {{0}};
			double(*P)[3] = s->P[axis][other];
			for (int i = 0; i < 3; i++)
				for (int j = 0; j < 3; j++)
					for (int k = i; k < 3; k++)
						FP[i][j] += F[i][k] * P[k][j];
			for (int i = 0; i < 3; i++)
				for (int j = 0; j < 3; j++) {
					double v = 0;
					for (int k = j; k < 3; k++)
						v += FP[i][k] * F[j][k];
					P[i][j] = v;
				}
			if (other != axis) {
				for (int i = 0; i < 3; i++)
					for (int j = 0; j < 3; j++)
						s->P[other][axis][j][i] = P[i][j];
				continue;
			}
			P[0][0] += accel_noise * dt * dt * dt / 3;
			P[0][1] += accel_noise * dt * dt / 2;
			P[1][0] += accel_noise * dt * dt / 2;
			P[1][1] += accel_noise * dt;
			P[2][2] += bias_walk * dt;
		}
	}
}

static void
init_state(struct rift_s_position_filter_state *s, timepoint_ns t, const struct xrt_vec3 *z, const double r[9])
{
	const double zz[3] = {z->x, z->y, z->z};
	s->t = t;
	memset(s->P, 0, sizeof(s->P));
	for (int axis = 0; axis < 3; axis++) {
		s->x[axis][0] = zz[axis];
		s->x[axis][1] = 0;
		s->x[axis][2] = 0;
		for (int other = 0; other < 3; other++) {
			s->P[axis][other][0][0] = 0.5 * (r[3 * axis + other] + r[3 * other + axis]);
		}
		s->P[axis][axis][1][1] = INITIAL_VELOCITY_VARIANCE;
		s->P[axis][axis][2][2] = INITIAL_BIAS_VARIANCE;
	}
}

/* Inverse of the covariance of a position innovation. False when it has none, which a wrong covariance
 * of the fix can cause. */
static bool
innovation_information(const struct rift_s_position_filter_state *s, const double r[9], double out[3][3])
{
	double S[3][3];
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			S[i][j] = 0.5 * (s->P[i][j][0][0] + s->P[j][i][0][0] + r[3 * i + j] + r[3 * j + i]);
	double cofactor[3][3];
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++) {
			const int a = (i + 1) % 3, b = (i + 2) % 3, c = (j + 1) % 3, d = (j + 2) % 3;
			cofactor[i][j] = S[a][c] * S[b][d] - S[a][d] * S[b][c];
		}
	const double det = S[0][0] * cofactor[0][0] + S[0][1] * cofactor[0][1] + S[0][2] * cofactor[0][2];
	if (!(S[0][0] > 0) || !(cofactor[2][2] > 0) || !(det > 0)) {
		return false;
	}
	for (int i = 0; i < 3; i++)
		for (int j = 0; j < 3; j++)
			out[i][j] = cofactor[j][i] / det;
	return true;
}

static void
update(struct rift_s_position_filter_state *s, const struct xrt_vec3 *z, const double r[9])
{
	const double innovation[3] = {z->x - s->x[0][0], z->y - s->x[1][0], z->z - s->x[2][0]};
	double information[3][3];
	if (!innovation_information(s, r, information)) {
		init_state(s, s->t, z, r);
		return;
	}
	// K[axis][state][measured axis], and the rows of P that belong to the positions.
	double K[3][3][3], rows[3][3][3];
	for (int axis = 0; axis < 3; axis++)
		for (int i = 0; i < 3; i++)
			for (int m = 0; m < 3; m++) {
				rows[m][axis][i] = s->P[m][axis][0][i];
				K[axis][i][m] = 0;
				for (int k = 0; k < 3; k++)
					K[axis][i][m] += s->P[axis][k][i][0] * information[k][m];
			}
	for (int axis = 0; axis < 3; axis++)
		for (int i = 0; i < 3; i++)
			for (int m = 0; m < 3; m++) {
				s->x[axis][i] += K[axis][i][m] * innovation[m];
				for (int other = 0; other < 3; other++)
					for (int j = 0; j < 3; j++)
						s->P[axis][other][i][j] -= K[axis][i][m] * rows[m][other][j];
			}
	for (int axis = 0; axis < 3; axis++)
		for (int other = axis; other < 3; other++)
			for (int i = 0; i < 3; i++)
				for (int j = 0; j < 3; j++) {
					const double v = 0.5 * (s->P[axis][other][i][j] + s->P[other][axis][j][i]);
					s->P[axis][other][i][j] = s->P[other][axis][j][i] = v;
				}
}

/* What the sensors say about the motion: how fast it is, and if the controller lies still. A hand never holds
 * a controller as still as a table does. */
static void
watch_sensors(struct rift_s_position_filter *f, timepoint_ns t, const struct xrt_vec3 *accel)
{
	const double a[3] = {accel->x, accel->y, accel->z}, w[3] = {f->gyro.x, f->gyro.y, f->gyro.z};
	const double b[3] = {f->state.x[0][2], f->state.x[1][2], f->state.x[2][2]};
	const double dt = (double)(t - f->sensors.t) / U_TIME_1S_IN_NS;
	const bool restart = f->sensors.t == 0 || dt > MAX_STEP_S;
	f->sensors.t = t;
	const double speed = length3(a[0] - b[0], a[1] - b[1], a[2] - b[2]) + length3(w[0], w[1], w[2]);
	if (restart) {
		f->sensors.accel = *accel;
		f->sensors.gyro = f->gyro;
		f->sensors.accel_sq = f->sensors.gyro_sq = 0;
		f->sensors.quiet_since = t;
		f->sensors.motion = fmax(speed, f->sensors.motion);
		f->sensors.still = false;
		return;
	}
	f->sensors.motion = fmax(speed, f->sensors.motion * exp(-dt / MOTION_DECAY_S));

	const struct xrt_vec3 da = {accel->x - f->sensors.accel.x, accel->y - f->sensors.accel.y,
	                            accel->z - f->sensors.accel.z};
	const struct xrt_vec3 dw = {f->gyro.x - f->sensors.gyro.x, f->gyro.y - f->sensors.gyro.y,
	                            f->gyro.z - f->sensors.gyro.z};
	const double da2 = (double)da.x * da.x + (double)da.y * da.y + (double)da.z * da.z;
	const double dw2 = (double)dw.x * dw.x + (double)dw.y * dw.y + (double)dw.z * dw.z;
	const float mean = (float)(dt / (dt + SENSOR_MEAN_S));
	f->sensors.accel.x += da.x * mean;
	f->sensors.accel.y += da.y * mean;
	f->sensors.accel.z += da.z * mean;
	f->sensors.gyro.x += dw.x * mean;
	f->sensors.gyro.y += dw.y * mean;
	f->sensors.gyro.z += dw.z * mean;
	const double variation = dt / (dt + SENSOR_VARIATION_S);
	f->sensors.accel_sq += (da2 - f->sensors.accel_sq) * variation;
	f->sensors.gyro_sq += (dw2 - f->sensors.gyro_sq) * variation;

	const double accel_limit = RIFT_S_POSITION_FILTER_STILL_ACCEL, gyro_limit = RIFT_S_POSITION_FILTER_STILL_GYRO;
	const bool quiet =
	    f->sensors.accel_sq < accel_limit * accel_limit && f->sensors.gyro_sq < gyro_limit * gyro_limit &&
	    length3(f->sensors.accel.x - b[0], f->sensors.accel.y - b[1], f->sensors.accel.z - b[2]) < STILL_MAX_ACCEL &&
	    length3(w[0], w[1], w[2]) < STILL_MAX_GYRO &&
	    // The variation takes a moment to notice that the controller was picked up.
	    da2 < 25 * accel_limit * accel_limit && dw2 < 25 * gyro_limit * gyro_limit;
	if (!quiet) {
		f->sensors.quiet_since = t;
	}
	f->sensors.still = !f->always_restless &&
	                   t - f->sensors.quiet_since >= RIFT_S_POSITION_FILTER_STILL_AFTER_NS &&
	                   f->track_updates >= RIFT_S_POSITION_FILTER_SETTLED_FIXES;
}

//! Fixes that keep to one side of the estimate say that the sensors mislead it. Noise changes sides.
static void
watch_innovation(struct rift_s_position_filter *f, const struct xrt_vec3 *innovation, const double r[9])
{
	const double d[3] = {innovation->x, innovation->y, innovation->z};
	for (int i = 0; i < 3; i++) {
		f->mean_innovation[i] += STRAIN_WEIGHT * (d[i] - f->mean_innovation[i]);
	}
	const double mean = length3(f->mean_innovation[0], f->mean_innovation[1], f->mean_innovation[2]);
	const double limit = fmax(RIFT_S_POSITION_FILTER_STRAIN_M, 2 * sqrt(r[0] + r[4] + r[8]));
	if (!f->strained && mean > limit) {
		f->strains++;
	}
	f->strained = mean > (f->strained ? 0.5 * limit : limit);
}

void
rift_s_position_filter_reset(struct rift_s_position_filter *f)
{
	memset(f, 0, sizeof(*f));
	f->accel_noise_density = RIFT_S_POSITION_FILTER_ACCEL_NOISE_DENSITY;
	f->bias_random_walk = RIFT_S_POSITION_FILTER_BIAS_RANDOM_WALK;
}

void
rift_s_position_filter_imu(struct rift_s_position_filter *f, timepoint_ns t, const struct xrt_vec3 *accel_world)
{
	if (!f->initialized || t <= f->state.t) {
		f->last_input.accel = *accel_world;
		return;
	}
	watch_sensors(f, t, accel_world);
	const struct rift_s_position_filter_input now = {
	    .accel = *accel_world,
	    .motion = f->sensors.motion,
	    .still = f->sensors.still,
	};
	if (f->suspended) {
		f->state.t = t;
	} else {
		propagate(f, &f->state, &now, t);
	}
	f->last_input = now;
	if (f->history_count == RIFT_S_POSITION_FILTER_HISTORY) {
		f->history_start = (f->history_start + 1) % RIFT_S_POSITION_FILTER_HISTORY;
		f->history_count--;
	}
	struct rift_s_position_filter_input *in = input_at(f, f->history_count++);
	in->t = t;
	in->accel = now.accel;
	in->motion = now.motion;
	in->still = now.still;
	in->after = f->state;
}

// Continue from @p s (at or before the IMU input @p first) through the retained inputs.
static void
replay(struct rift_s_position_filter *f, struct rift_s_position_filter_state s, unsigned int first)
{
	for (unsigned int i = first; i < f->history_count; i++) {
		struct rift_s_position_filter_input *in = input_at(f, i);
		propagate(f, &s, in, in->t);
		in->after = s;
	}
	f->state = s;
}

/* Count @p position towards replacing the estimate; true once enough consecutive candidates agree. They agree when
 * they are near each other, or when they moved as the estimate did: that one is in the wrong place, but its
 * velocity still follows a swinging hand. */
static bool
confirm_candidate(struct rift_s_position_filter *f,
                  timepoint_ns capture,
                  const struct xrt_vec3 *position,
                  const struct xrt_vec3 *estimate,
                  float reset_distance_m,
                  bool *out_moved_as_estimate)
{
	*out_moved_as_estimate = false;
	// The same picture searched again says nothing new. It must not start the count over either.
	if (f->candidate_count > 0 && capture == f->candidate_t) {
		return false;
	}
	bool consistent = false;
	if (f->candidate_count > 0 && capture > f->candidate_t &&
	    capture - f->candidate_t <= RIFT_S_POSITION_FILTER_CONFIRM_GAP_NS) {
		struct xrt_vec3 d = {position->x - f->candidate_position.x, position->y - f->candidate_position.y,
		                     position->z - f->candidate_position.z};
		const float moved = sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
		consistent = moved <= reset_distance_m;
		if (!f->suspended) {
			d.x -= estimate->x - f->candidate_estimate.x;
			d.y -= estimate->y - f->candidate_estimate.y;
			d.z -= estimate->z - f->candidate_estimate.z;
			const float unexplained = sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
			const bool same = unexplained <= RIFT_S_POSITION_FILTER_SAME_MOTION_M;
			consistent |= same;
			// A resting hand must not take over the velocity of an estimate that has drifted.
			*out_moved_as_estimate = same && unexplained < moved;
		}
	}
	f->candidate_count = consistent ? f->candidate_count + 1 : 1;
	f->candidate_position = *position;
	f->candidate_estimate = *estimate;
	f->candidate_t = capture;
	return f->candidate_count >= RIFT_S_POSITION_FILTER_CONFIRM_FIXES;
}

/* While coasting without optical fixes, the estimate drifts by its own predicted uncertainty. A fix
 * within that drift corrects the estimate; holding it as a wrong fit would keep the drifted one.
 * Constellation has confirmed the track again after such a gap. The covariance of a track
 * that never settled says nothing about a wrong first fix, so it still needs confirmation. */
static bool
explained_by_coasting(const struct rift_s_position_filter *f,
                      const struct rift_s_position_filter_state *s,
                      timepoint_ns capture,
                      const struct xrt_vec3 *innovation,
                      const double covariance[9])
{
	if (f->track_updates < RIFT_S_POSITION_FILTER_SETTLED_FIXES ||
	    capture - f->last_fix_ns <= T_CONSTELLATION_TRACK_MAX_GAP_NS) {
		return false;
	}
	const double d[3] = {innovation->x, innovation->y, innovation->z};
	double information[3][3], chi2 = 0;
	if (!innovation_information(s, covariance, information)) {
		return false;
	}
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			chi2 += d[i] * information[i][j] * d[j];
		}
	}
	return chi2 <= COAST_INNOVATION_CHI2;
}

static enum rift_s_position_fix_result
position_filter_fix(struct rift_s_position_filter *f,
                           timepoint_ns capture,
                           const struct xrt_vec3 *position,
                           const double covariance[9],
                           float reset_distance_m,
                           bool confirmed_reacquire)
{
	// Optical age loss has already passed Constellation's track confirmation.
	// A clock discontinuity still needs independent filter confirmation.
	confirmed_reacquire = confirmed_reacquire && !f->suspended;
	// First retained input after the capture time.
	unsigned int next = 0;
	while (next < f->history_count && input_at(f, next)->t <= capture) {
		next++;
	}
	// A fix needs the state at or before its capture time; the oldest retained input only has
	// the state after it.
	bool reset = !f->initialized || f->suspended || confirmed_reacquire;
	bool stale = f->history_count != 0 ? next == 0 : capture < f->state.t;
	if (f->initialized && stale) {
		f->stale++;
		return RIFT_S_POSITION_FIX_STALE;
	}

	struct rift_s_position_filter_state s = f->state;
	struct xrt_vec3 estimate = {(float)f->state.x[0][0], (float)f->state.x[1][0], (float)f->state.x[2][0]};
	bool moved_as_estimate = false;
	if (!reset) {
		s = next > 0 ? input_at(f, next - 1)->after : f->state;
		const struct rift_s_position_filter_input *in = next < f->history_count ? input_at(f, next) : &f->last_input;
		propagate(f, &s, in, capture);
		estimate = (struct xrt_vec3){(float)s.x[0][0], (float)s.x[1][0], (float)s.x[2][0]};
		struct xrt_vec3 innovation = {(float)(position->x - s.x[0][0]), (float)(position->y - s.x[1][0]),
		                              (float)(position->z - s.x[2][0])};
		float distance =
		    sqrtf(innovation.x * innovation.x + innovation.y * innovation.y + innovation.z * innovation.z);
		if (!(distance <= reset_distance_m) &&
		    !explained_by_coasting(f, &s, capture, &innovation, covariance)) {
			f->gated++;
			reset = true;
		} else {
			f->innovation_sq_sum += (double)distance * distance;
			f->innovation_count++;
			watch_innovation(f, &innovation, covariance);
		}
	}
	if (reset && f->initialized && !confirmed_reacquire &&
	    !confirm_candidate(f, capture, position, &estimate, reset_distance_m, &moved_as_estimate)) {
		f->rejected++;
		return RIFT_S_POSITION_FIX_PENDING;
	}
	f->candidate_count = 0;
	if (reset) {
		const struct rift_s_position_filter_state coasted = s;
		init_state(&s, capture, position, covariance);
		// Starting again from a standstill would lose a hand that is in the middle of a swing.
		for (int axis = 0; moved_as_estimate && axis < 3; axis++) {
			s.x[axis][1] = coasted.x[axis][1];
		}
		f->resets++;
		f->track_updates = 1;
		memset(f->mean_innovation, 0, sizeof(f->mean_innovation));
		f->strained = false;
	} else {
		update(&s, position, covariance);
		f->updates++;
		f->track_updates++;
		f->still_updates += f->sensors.still;
	}
	f->initialized = true;
	f->last_fix_ns = capture;
	f->last_fix_position = *position;
	f->last_fix_state = s;
	f->suspended = false;
	// Inputs before the capture keep their states; later ones are replayed from the fused state.
	replay(f, s, next);
	return reset ? RIFT_S_POSITION_FIX_RESET : RIFT_S_POSITION_FIX_UPDATED;
}

enum rift_s_position_fix_result
rift_s_position_filter_fix(struct rift_s_position_filter *f,
                           timepoint_ns capture,
                           const struct xrt_vec3 *position,
                           const double covariance[9],
                           float reset_distance_m)
{
	return position_filter_fix(f, capture, position, covariance, reset_distance_m, false);
}

enum rift_s_position_fix_result
rift_s_position_filter_reacquire(struct rift_s_position_filter *f,
                                 timepoint_ns capture,
                                 const struct xrt_vec3 *position,
                                 const double covariance[9],
                                 float reset_distance_m)
{
	return position_filter_fix(f, capture, position, covariance, reset_distance_m, true);
}

void
rift_s_position_filter_suspend(struct rift_s_position_filter *f)
{
	if (!f->initialized || f->suspended) {
		return;
	}
	f->suspended = true;
	for (int axis = 0; axis < 3; axis++) {
		f->state.x[axis][1] = 0;
	}
}

void
rift_s_position_filter_predict(const struct rift_s_position_filter *f,
                               timepoint_ns t,
                               time_duration_ns max_horizon_ns,
                               struct xrt_vec3 *out_position,
                               struct xrt_vec3 *out_velocity)
{
	time_duration_ns ahead = t - f->state.t;
	if (ahead < 0 || f->suspended) {
		ahead = 0;
	} else if (ahead > max_horizon_ns) {
		ahead = max_horizon_ns;
	}
	double dt = (double)ahead / U_TIME_1S_IN_NS;
	const struct rift_s_position_filter_state *s = &f->state;
	out_velocity->x = (float)s->x[0][1];
	out_velocity->y = (float)s->x[1][1];
	out_velocity->z = (float)s->x[2][1];
	out_position->x = (float)(s->x[0][0] + s->x[0][1] * dt);
	out_position->y = (float)(s->x[1][0] + s->x[1][1] * dt);
	out_position->z = (float)(s->x[2][0] + s->x[2][1] * dt);
}

bool
rift_s_position_filter_at(const struct rift_s_position_filter *f, timepoint_ns t, struct xrt_vec3 *out_position)
{
	if (!f->initialized || f->suspended) {
		return false;
	}
	// The camera thread asks for the last tens of milliseconds, so search from the newest input.
	unsigned int next = f->history_count;
	while (next > 0 && f->history[(f->history_start + next - 1) % RIFT_S_POSITION_FILTER_HISTORY].t > t) {
		next--;
	}
	struct rift_s_position_filter_state s;
	if (next > 0) {
		s = f->history[(f->history_start + next - 1) % RIFT_S_POSITION_FILTER_HISTORY].after;
	} else if (f->history_count == 0 && t >= f->state.t) {
		s = f->state;
	} else {
		return false;
	}
	if (f->last_fix_ns != 0 && f->last_fix_ns <= t && f->last_fix_ns >= s.t) {
		s = f->last_fix_state;
	}
	if (t - s.t > (time_duration_ns)(MAX_STEP_S * U_TIME_1S_IN_NS)) {
		return false;
	}
	const struct rift_s_position_filter_input *in =
	    next < f->history_count ? &f->history[(f->history_start + next) % RIFT_S_POSITION_FILTER_HISTORY]
	                            : &f->last_input;
	propagate(f, &s, in, t);
	*out_position = (struct xrt_vec3){(float)s.x[0][0], (float)s.x[1][0], (float)s.x[2][0]};
	return finite_position(out_position);
}

void
rift_s_tracking_loss_durations(uint32_t vision_updates,
                               uint32_t reliable_updates,
                               time_duration_ns *out_position,
                               time_duration_ns *out_velocity)
{
	double position_s = 0, velocity_s = 0;
	if (reliable_updates > 20) {
		position_s = 3.0;
		velocity_s = 5.0;
	} else if (vision_updates > 10) {
		position_s = 2.0;
		velocity_s = 4.0;
	} else if (vision_updates > 2) {
		position_s = 0.5;
		velocity_s = 0.5;
	} else if (vision_updates >= 1) {
		position_s = 0.25;
		velocity_s = 0.25;
	}
	*out_position = (time_duration_ns)(position_s * U_TIME_1S_IN_NS);
	*out_velocity = (time_duration_ns)(velocity_s * U_TIME_1S_IN_NS);
}

static void
turn(const double r[3][3], const double in[3], double out[3])
{
	for (int i = 0; i < 3; i++) {
		out[i] = r[i][0] * in[0] + r[i][1] * in[1] + r[i][2] * in[2];
	}
}

static void
turn_vec3(const double r[3][3], struct xrt_vec3 *v)
{
	const double in[3] = {v->x, v->y, v->z};
	double out[3];
	turn(r, in, out);
	*v = (struct xrt_vec3){(float)out[0], (float)out[1], (float)out[2]};
}

static void
move_vec3(const double r[3][3], const struct xrt_vec3 *by, struct xrt_vec3 *v)
{
	turn_vec3(r, v);
	*v = (struct xrt_vec3){v->x + by->x, v->y + by->y, v->z + by->z};
}

static void
move_state(const double r[3][3], const struct xrt_vec3 *by, struct rift_s_position_filter_state *s)
{
	const double move[3] = {by->x, by->y, by->z};
	for (int k = 0; k < 3; k++) {
		const double in[3] = {s->x[0][k], s->x[1][k], s->x[2][k]};
		double out[3];
		turn(r, in, out);
		for (int i = 0; i < 3; i++) {
			s->x[i][k] = out[i] + (k == 0 ? move[i] : 0);
		}
	}
	double turned[3][3][3][3];
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			for (int k = 0; k < 9; k++) {
				double sum = 0;
				for (int a = 0; a < 3; a++) {
					for (int b = 0; b < 3; b++) {
						sum += r[i][a] * r[j][b] * s->P[a][b][k / 3][k % 3];
					}
				}
				turned[i][j][k / 3][k % 3] = sum;
			}
		}
	}
	memcpy(s->P, turned, sizeof(turned));
}

void
rift_s_position_filter_move_world(struct rift_s_position_filter *f, const struct xrt_pose *new_from_old)
{
	const struct xrt_quat *q = &new_from_old->orientation;
	const struct xrt_vec3 *by = &new_from_old->position;
	const double yaw = 2 * atan2(q->y, q->w), c = cos(yaw), s = sin(yaw);
	const double r[3][3] = {{c, 0, s}, {0, 1, 0}, {-s, 0, c}};
	if (!isfinite(yaw) || !finite_position(by)) {
		return;
	}
	move_state(r, by, &f->state);
	move_state(r, by, &f->last_fix_state);
	for (unsigned int i = 0; i < f->history_count; i++) {
		struct rift_s_position_filter_input *in = input_at(f, i);
		turn_vec3(r, &in->accel);
		move_state(r, by, &in->after);
	}
	turn_vec3(r, &f->last_input.accel);
	turn_vec3(r, &f->sensors.accel);
	const double mean[3] = {f->mean_innovation[0], f->mean_innovation[1], f->mean_innovation[2]};
	turn(r, mean, f->mean_innovation);
	move_vec3(r, by, &f->last_fix_position);
	// The next fix is seen in the corrected frame and could not confirm one from before.
	move_vec3(r, by, &f->candidate_position);
	move_vec3(r, by, &f->candidate_estimate);
}
