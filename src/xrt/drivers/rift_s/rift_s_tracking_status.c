// Copyright 2026, Van Aarde Krynauw and OpenRift contributors
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Tells the menu how head tracking is doing, in `rift-s-tracking-status.txt`.
 * @ingroup drv_rift_s
 */
#include "rift_s_tracking_status.h"

#include "os/os_file.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void
rift_s_tracking_status_init(struct rift_s_tracking_status *s)
{
	memset(s, 0, sizeof(*s));
	s->picture_ms = s->picture_ms_worst = s->left_out_per_min = s->corrections_per_min = s->light = NAN;
	for (int i = 0; i < RIFT_S_TRACKING_STATUS_CAMERAS; i++) {
		s->points[i] = NAN;
		s->cameras[i] = (struct rift_s_tracking_status_camera){NAN, NAN, NAN, NAN, NAN};
	}
}

float
rift_s_tracking_status_light(float exposure, float gain, float min_product, float max_product)
{
	const float product = exposure * gain;
	if (!(product > 0) || !(min_product > 0) || !(max_product > min_product)) {
		return NAN;
	}
	return fminf(100, fmaxf(0, 100 * logf(max_product / product) / logf(max_product / min_product)));
}

static void
put(FILE *file, const char *key, float value, int decimals)
{
	if (isfinite(value)) {
		fprintf(file, "%s=%.*f\n", key, decimals, value);
	} else {
		fprintf(file, "%s=-\n", key);
	}
}

bool
rift_s_tracking_status_write(const struct rift_s_tracking_status *s, const char *dir)
{
	char path[1024], temp[1030];
	if (dir != NULL) {
		snprintf(path, sizeof(path), "%s/rift-s-tracking-status.txt", dir);
	} else {
#ifdef XRT_OS_WINDOWS
		const char *local = getenv("LOCALAPPDATA");
		snprintf(path, sizeof(path), "%s/monado/rift-s-tracking-status.txt", local != NULL ? local : ".");
#else
		const char *home = getenv("HOME");
		snprintf(path, sizeof(path), "%s/rift-s-tracking-status.txt", home != NULL ? home : ".");
#endif
	}
	snprintf(temp, sizeof(temp), "%s.tmp", path);
	FILE *file = fopen(temp, "w");
	if (file == NULL) {
		return false;
	}
	fprintf(file, "updated=%lld\nangles=%s\n", (long long)s->updated_s, s->angles != NULL ? s->angles : "-");
	for (int i = 0; i < RIFT_S_TRACKING_STATUS_CAMERAS; i++) {
		const struct rift_s_tracking_status_camera *c = &s->cameras[i];
		const struct
		{
			const char *name;
			float value;
			int decimals;
		} values[] = {{"turn_deg", c->turn_deg, 2},
		              {"sure_deg", c->sure_deg, 2},
		              {"views", c->views, 0},
		              {"error_before_px", c->error_before_px, 2},
		              {"error_after_px", c->error_after_px, 2}};
		for (size_t k = 0; k < ARRAY_SIZE(values); k++) {
			char key[40];
			snprintf(key, sizeof(key), "camera.%d.%s", i, values[k].name);
			put(file, key, values[k].value, values[k].decimals);
		}
	}
	fprintf(file, "missing=%s\n", s->missing != NULL ? s->missing : "-");
	put(file, "picture_ms", s->picture_ms, 0);
	put(file, "picture_ms_worst", s->picture_ms_worst, 0);
	put(file, "left_out_per_min", s->left_out_per_min, 0);
	put(file, "corrections_per_min", s->corrections_per_min, 0);
	fprintf(file, "points=");
	for (int i = 0; i < RIFT_S_TRACKING_STATUS_CAMERAS; i++) {
		if (isfinite(s->points[i])) {
			fprintf(file, "%s%.0f", i > 0 ? "/" : "", s->points[i]);
		} else {
			fprintf(file, "%s-", i > 0 ? "/" : "");
		}
	}
	fprintf(file, "\n");
	put(file, "light", s->light, 0);
	fprintf(file, "room=%s\n", s->room != NULL ? s->room : "-");
	return fclose(file) == 0 && os_file_replace(temp, path);
}
