/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS Image Processing Algorithm module
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Based on the Software ISP IPA which is:
 * Copyright (C) 2024-2025, Red Hat Inc.
 */

#include "blc.h"

#include <numeric>

#include <libcamera/base/log.h>

#include "control_ids.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(IPACamssBL)

BlackLevel::BlackLevel()
{
}

int BlackLevel::init([[maybe_unused]] IPAContext &context,
		     const ValueNode &tuningData)
{
	auto blackLevel = tuningData["blackLevel"].get<int16_t>();
	if (blackLevel.has_value())
		definedLevel_ = blackLevel.value();

	return 0;
}

int BlackLevel::configure(IPAContext &context,
			  [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	if (definedLevel_.has_value())
		context.configuration.blc.level = definedLevel_.value();
	else if (context.camHelper && context.camHelper->blackLevel().has_value())
		context.configuration.blc.level = context.camHelper->blackLevel().value();
	else
		context.configuration.blc.level = 16384;

	return 0;
}

void BlackLevel::prepare([[maybe_unused]] IPAContext &context,
			 [[maybe_unused]] const uint32_t frame,
			 [[maybe_unused]] IPAFrameContext &frameContext,
			 [[maybe_unused]] CamssParams *params)
{
	/* The blacklevel is passed to the OPE as AWB pre-gain sub-traction */
}

void BlackLevel::process(IPAContext &context,
			 [[maybe_unused]] const uint32_t frame,
			 [[maybe_unused]] IPAFrameContext &frameContext,
			 [[maybe_unused]] const SwIspStats *stats,
			 ControlList &metadata)
{
	/* Assign each of the R G G B channels as the same black level. */
	const int32_t blackLevel = context.configuration.blc.level;
	const int32_t blackLevels[] = {
		blackLevel, blackLevel, blackLevel, blackLevel
	};
	metadata.set(controls::SensorBlackLevels, blackLevels);
}

REGISTER_IPA_ALGORITHM(BlackLevel, "BlackLevel")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
