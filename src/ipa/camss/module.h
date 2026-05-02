/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS Image Processing Algorithm module
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Based on the Software ISP IPA which is:
 * Copyright (C) 2024 Red Hat, Inc.
 */

#pragma once

#include <libcamera/controls.h>

#include <libcamera/ipa/camss_ipa_interface.h>

#include "libcamera/internal/software_isp/swisp_stats.h"

#include <libipa/module.h>

#include "camss_params.h"
#include "ipa_context.h"

namespace libcamera {

namespace ipa::camss {

using Module = ipa::Module<IPAContext, IPAFrameContext, IPAConfigInfo,
			   CamssParams, SwIspStats>;

} /* namespace ipa::camss */

} /* namespace libcamera */
