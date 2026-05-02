/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS Image Processing Algorithm module
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Based on the Software ISP IPA which is:
 * Copyright (C) 2024, Ideas On Board
 * Copyright (C) 2024-2026, Red Hat Inc.
 */

#include "adjust.h"

#include <array>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/ipa_helpers.h"

namespace libcamera {

namespace ipa::camss::algorithms {

constexpr float kDefaultGamma = 2.2f;
constexpr float kDefaultContrast = 1.0f;
constexpr float kDefaultSaturation = 1.0f;

LOG_DEFINE_CATEGORY(IPACamssAdjust)

int Adjust::init(IPAContext &context, [[maybe_unused]] const ValueNode &tuningData)
{
	context.ctrlMap[&controls::Gamma] =
		ControlInfo(0.1f, 10.0f, kDefaultGamma);
	context.ctrlMap[&controls::Contrast] =
		ControlInfo(0.0f, 2.0f, kDefaultContrast);
	context.ctrlMap[&controls::Saturation] =
		ControlInfo(0.0f, 2.0f, kDefaultSaturation);

	return 0;
}

int Adjust::configure(IPAContext &context,
		      [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	context.activeState.adjust.gamma = kDefaultGamma;
	context.activeState.adjust.contrast = kDefaultContrast;
	context.activeState.adjust.saturation = kDefaultSaturation;
	context.activeState.adjust.updateGlut = true;

	return 0;
}

void Adjust::queueRequest(typename Module::Context &context,
			  [[maybe_unused]] const uint32_t frame,
			  [[maybe_unused]] typename Module::FrameContext &frameContext,
			  const ControlList &controls)
{
	const auto &gamma = controls.get(controls::Gamma);
	if (gamma.has_value() && context.activeState.adjust.gamma != gamma.value()) {
		context.activeState.adjust.gamma = gamma.value();
		context.activeState.adjust.updateGlut = true;
		LOG(IPACamssAdjust, Debug) << "Setting gamma to " << gamma.value();
	}

	const auto &contrast = controls.get(controls::Contrast);
	if (contrast.has_value() && context.activeState.adjust.contrast != contrast.value()) {
		context.activeState.adjust.contrast = contrast.value();
		context.activeState.adjust.updateGlut = true;
		LOG(IPACamssAdjust, Debug) << "Setting contrast to " << contrast.value();
	}

	const auto &saturation = controls.get(controls::Saturation);
	if (saturation.has_value()) {
		context.activeState.adjust.saturation = saturation.value();
		LOG(IPACamssAdjust, Debug) << "Setting saturation to " << saturation.value();
	}
}

void Adjust::prepare(IPAContext &context,
		     [[maybe_unused]] const uint32_t frame,
		     IPAFrameContext &frameContext,
		     CamssParams *params)
{
	frameContext.gamma = context.activeState.adjust.gamma;
	frameContext.contrast = context.activeState.adjust.contrast;
	frameContext.saturation = context.activeState.adjust.saturation;

	IpaHelpers::applySaturation<float>(context.activeState.combinedMatrix,
					   context.activeState.adjust.saturation);

	if (!context.activeState.adjust.updateGlut)
		return;

	const double contrastExp = tan(std::clamp(context.activeState.adjust.contrast * M_PI_4,
						  0.0, M_PI_2 - 0.00001));
	constexpr double kGlutMax = 255; /* 255 is 1.0 with v1.5 GLUT */

	std::array<double, CAMSS_GLUT_SIZE_V1_5> gammaTable;
	IpaHelpers::calculateGammaContrastTable<double>(
		1.0 / context.activeState.adjust.gamma, contrastExp,
		kGlutMax, gammaTable);

	auto gammaLut = params->block<CamssBlocks::GlutV1_5>();
	gammaLut.setEnabled(true);
	for (int i = 0; i < CAMSS_GLUT_SIZE_V1_5; i++) {
		uint16_t val = gammaTable[i];
		gammaLut->glut[i] = val;
		gammaLut->blut[i] = val;
		gammaLut->rlut[i] = val;
	}

	context.activeState.adjust.updateGlut = false;
}

void Adjust::process([[maybe_unused]] IPAContext &context,
		     [[maybe_unused]] const uint32_t frame,
		     IPAFrameContext &frameContext,
		     [[maybe_unused]] const SwIspStats *stats,
		     ControlList &metadata)
{
	metadata.set(controls::Gamma, frameContext.gamma);
	metadata.set(controls::Contrast, frameContext.contrast);
	metadata.set(controls::Saturation, frameContext.saturation);
}

REGISTER_IPA_ALGORITHM(Adjust, "Adjust")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
