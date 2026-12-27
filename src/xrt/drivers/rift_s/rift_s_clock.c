// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Steady mapping of the headset's clock to the computer's.
 * @ingroup drv_rift_s
 */

#include "rift_s_clock.h"

#include "util/u_logging.h"

#include <string.h>

//! Eight of these are looked back on.
#define BUCKET_NS (500 * (time_duration_ns)U_TIME_1MS_IN_NS)
//! Crystals are good to about 50 ppm each. Room for that, and little more.
#define SLEW_PPM 150
//! In the first seconds the quickest report is still being found, so move faster.
#define SLEW_START_PPM 2000
//! At the very start take the quickest report as it is. Tracking hasn't begun then.
#define SETTLE_BUCKETS 2
//! Further off than this isn't drift: the headset's clock or the computer's was set anew.
#define JUMP_NS (20 * (time_duration_ns)U_TIME_1MS_IN_NS)
//! A gap in the reports this long makes the past useless.
#define GAP_NS (5 * (time_duration_ns)U_TIME_1S_IN_NS)
#define LOG_NS (60 * (time_duration_ns)U_TIME_1S_IN_NS)

static void
start(struct rift_s_clock *c, time_duration_ns offset_ns, timepoint_ns local_ns)
{
	c->valid = true;
	c->offset_ns = c->average_ns = offset_ns;
	c->bucket = 0;
	c->bucket_count = 1;
	c->bucket_start_ns = local_ns;
	c->quickest_ns[0] = offset_ns;
	c->last_ns = local_ns;
	memset(&c->log, 0, sizeof(c->log));
}

static void
log_reports(struct rift_s_clock *c, time_duration_ns seen_ns, timepoint_ns local_ns)
{
	if (c->log.count == 0) {
		c->log.start_ns = local_ns;
		c->log.first_offset_ns = c->offset_ns;
		c->log.average_low_ns = c->log.average_high_ns = c->average_ns;
	}
	time_duration_ns late_ns = seen_ns - c->offset_ns;
	c->log.count++;
	c->log.sum_ns += late_ns;
	c->log.max_ns = late_ns > c->log.max_ns ? late_ns : c->log.max_ns;
	c->log.over_2ms += late_ns > 2 * (time_duration_ns)U_TIME_1MS_IN_NS;
	c->log.over_8ms += late_ns > 8 * (time_duration_ns)U_TIME_1MS_IN_NS;

	time_duration_ns average_ns = c->average_ns;
	c->log.average_low_ns = average_ns < c->log.average_low_ns ? average_ns : c->log.average_low_ns;
	c->log.average_high_ns = average_ns > c->log.average_high_ns ? average_ns : c->log.average_high_ns;

	if (local_ns - c->log.start_ns < LOG_NS) {
		return;
	}
	// Always, because the default level of the log is warning.
	U_LOG_IFL_I(U_LOGGING_INFO,
	            "Headset clock over %.0f s: reports=%u late_average_ms=%.2f late_longest_ms=%.1f over_2ms=%u over_8ms=%u "
	            "mapping_moved_ms=%.3f, a running average would have moved between %.2f and %.2f ms",
	            (double)(local_ns - c->log.start_ns) / U_TIME_1S_IN_NS, c->log.count,
	            (double)c->log.sum_ns / c->log.count / U_TIME_1MS_IN_NS, (double)c->log.max_ns / U_TIME_1MS_IN_NS,
	            c->log.over_2ms, c->log.over_8ms,
	            (double)(c->offset_ns - c->log.first_offset_ns) / U_TIME_1MS_IN_NS,
	            (double)(c->log.average_low_ns - c->offset_ns) / U_TIME_1MS_IN_NS,
	            (double)(c->log.average_high_ns - c->offset_ns) / U_TIME_1MS_IN_NS);
	memset(&c->log, 0, sizeof(c->log));
}

time_duration_ns
rift_s_clock_push(struct rift_s_clock *c, uint64_t device_ns, timepoint_ns local_ns)
{
	time_duration_ns seen_ns = local_ns - (timepoint_ns)device_ns;
	if (!c->valid || local_ns < c->last_ns || local_ns - c->last_ns > GAP_NS) {
		time_duration_ns before_ns = c->offset_ns;
		bool jumped = c->valid;
		start(c, seen_ns, local_ns);
		return jumped ? seen_ns - before_ns : 0;
	}
	time_duration_ns passed_ns = local_ns - c->last_ns;
	c->last_ns = local_ns;
	c->average_ns += (seen_ns - c->average_ns) / 20;

	if (local_ns - c->bucket_start_ns >= BUCKET_NS) {
		c->bucket = (c->bucket + 1) % RIFT_S_CLOCK_BUCKETS;
		c->bucket_count += c->bucket_count < RIFT_S_CLOCK_BUCKETS;
		c->bucket_start_ns = local_ns;
		c->quickest_ns[c->bucket] = seen_ns;
	} else if (seen_ns < c->quickest_ns[c->bucket]) {
		c->quickest_ns[c->bucket] = seen_ns;
	}

	time_duration_ns quickest_ns = seen_ns;
	for (uint32_t i = 0; i < c->bucket_count; i++) {
		quickest_ns = c->quickest_ns[i] < quickest_ns ? c->quickest_ns[i] : quickest_ns;
	}

	// The clocks no longer fit. Late reports alone can't do this: one quick report in seconds is enough.
	time_duration_ns error_ns = quickest_ns - c->offset_ns;
	if (error_ns < -JUMP_NS || (error_ns > JUMP_NS && c->bucket_count == RIFT_S_CLOCK_BUCKETS)) {
		start(c, quickest_ns, local_ns);
		return error_ns;
	}

	bool starting = c->bucket_count < RIFT_S_CLOCK_BUCKETS;
	time_duration_ns most_ns = passed_ns * (starting ? SLEW_START_PPM : SLEW_PPM) / 1000000;
	if (c->bucket_count <= SETTLE_BUCKETS) {
		c->offset_ns = quickest_ns;
	} else {
		c->offset_ns += error_ns > most_ns ? most_ns : error_ns < -most_ns ? -most_ns : error_ns;
	}

	log_reports(c, seen_ns, local_ns);
	return 0;
}

void
rift_s_clock_reset(struct rift_s_clock *c)
{
	memset(c, 0, sizeof(*c));
}
