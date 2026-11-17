/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Copyright (C) 2026, Ideas on Board Oy
 */

#pragma once

#include_next <linux/v4l2-subdev.h>

/*
 * Is the route immutable? The ACTIVE flag of an immutable route may not be
 * unset.
 */
#define V4L2_SUBDEV_ROUTE_FL_IMMUTABLE		(1U << 1)
