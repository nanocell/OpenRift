// Copyright 2026, lbgos
// SPDX-License-Identifier: BSL-1.0
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include "xrt/xrt_config_os.h"

// Commands carry the monotonic time at which they were sent. That clock restarts with the PC, but on Windows
// the file does not go away. A command from the future is from before the restart: it must neither run nor
// raise the last ID, which would block every later command.
static inline bool
rift_s_world_command_is_new(uint64_t id, uint64_t last_id, uint64_t now_ns)
{
	return id > last_id && id <= now_ns;
}

// Same-user native setup guard and tracker exchange only command IDs/status. Maps live in config.
static inline void
rift_s_world_control_path(const char *name, char *out, size_t size)
{
#ifdef XRT_OS_WINDOWS
	const char *runtime = getenv("LOCALAPPDATA");
	snprintf(out, size, "%s/monado/rifts-world-%s", runtime ? runtime : ".", name);
#else
	const char *runtime = getenv("XDG_RUNTIME_DIR");
	if (runtime && runtime[0]) snprintf(out, size, "%s/monado-rifts-world-%s", runtime, name);
	else snprintf(out, size, "/run/user/%u/monado-rifts-world-%s", (unsigned)getuid(), name);
#endif
}
