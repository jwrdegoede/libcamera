/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS Image Processing Algorithm module
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Based on the Software ISP IPA which is:
 * Copyright (C) 2024-2026 Red Hat Inc.
 */

#include "awb.h"

#include <stdint.h>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(IPACamssAwb)

namespace ipa::camss::algorithms {

/*
 * \todo Replace it with a proper Lux algorithm
 */
static constexpr unsigned int kDefaultLux = 500;

class CamssAwbStats final : public AwbStats
{
public:
	CamssAwbStats() = default;

	CamssAwbStats(const RGB<double> &rgbMeans)
	{
		rgbMeans_ = rgbMeans;

		rg_ = rgbMeans_.r() / rgbMeans_.g();
		bg_ = rgbMeans_.b() / rgbMeans_.g();
	}

	double computeColourError(const RGB<double> &gains) const override
	{
		/*
		 * Compute the sum of the squared colour error (non-greyness) as
		 * it appears in the log likelihood equation.
		 */
		double deltaR = gains.r() * rg_ - 1.0;
		double deltaB = gains.b() * bg_ - 1.0;
		double delta2 = deltaR * deltaR + deltaB * deltaB;

		return delta2;
	}

	RGB<double> rgbMeans() const override
	{
		return rgbMeans_;
	}

	bool valid() const override
	{
		/* Minimum mean value below which AWB can't operate. */
		constexpr double minValue = 0.2;

		return rgbMeans_.r() > minValue || rgbMeans_.g() > minValue ||
		       rgbMeans_.b() > minValue;
	}

private:
	RGB<double> rgbMeans_;
	double rg_;
	double bg_;
};

/**
 * \copydoc libcamera::ipa::Algorithm::init
 */
int Awb::init(IPAContext &context, const ValueNode &tuningData)
{
	return awbAlgo_.init(tuningData, context.ctrlMap);
}

/**
 * \copydoc libcamera::ipa::Algorithm::configure
 */
int Awb::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	return awbAlgo_.configure(context.activeState.awb);
}

/**
 * \copydoc libcamera::ipa::Algorithm::queueRequest
 */
void Awb::queueRequest(IPAContext &context, const uint32_t frame,
		       IPAFrameContext &frameContext,
		       const ControlList &controls)
{
	awbAlgo_.queueRequest(context.activeState.awb, frame, frameContext.awb,
			      controls);
}

/**
 * \copydoc libcamera::ipa::Algorithm::prepare
 */
void Awb::prepare(IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  CamssParams *params)
{
	awbAlgo_.prepare(context.activeState.awb, frameContext.awb);

	auto awbGains = params->block<CamssBlocks::AwbGainsV1_4>();
	awbGains.setEnabled(true);
	/* Convert gains to 15uQ10 and store */
	awbGains->r_gain = std::clamp(frameContext.awb.gains.r(), 0.0, 31.0) * 1024;
	awbGains->g_gain = std::clamp(frameContext.awb.gains.g(), 0.0, 31.0) * 1024;
	awbGains->b_gain = std::clamp(frameContext.awb.gains.b(), 0.0, 31.0) * 1024;
	/* Blacklevel already is in 0-65535 (u16) range, store directly */
	awbGains->r_sub = context.configuration.blc.level;
	awbGains->g_sub = context.configuration.blc.level;
	awbGains->b_sub = context.configuration.blc.level;
	/* Unused */
	awbGains->r_add = 0;
	awbGains->g_add = 0;
	awbGains->b_add = 0;
}

CamssAwbStats Awb::calculateRgbMeans(IPAContext &context,
				     const SwIspStats *stats) const
{
	if (!stats->valid)
		return {};

	const uint8_t blackLevel = context.configuration.blc.level;

	const uint64_t nPixels = stats->numPixels_;

	/*
	 * In the unlikely case where all pixels are saturated, return invalid
	 * statistics. This shouldn't happen in normal conditions but can be
	 * triggered by severe over-exposure.
	 */
	if (!nPixels)
		return {};

	/*
	 * Black level must be subtracted to get the correct AWB ratios, they
	 * would be off if they were computed from the whole brightness range
	 * rather than from the sensor range.
	 */
	const uint64_t offset = blackLevel * nPixels;
	const uint64_t minValid = 1;

	/*
	 * Make sure the sums are at least minValid, while preventing unsigned
	 * integer underflow.
	 */
	const RGB<uint64_t> sum = stats->sum_.max(offset + minValid) - offset;

	RGB<double> rgbMeans = { { static_cast<double>(sum.r()) / nPixels,
				   static_cast<double>(sum.g()) / nPixels,
				   static_cast<double>(sum.b()) / nPixels } };

	return CamssAwbStats(rgbMeans);
}

/**
 * \copydoc libcamera::ipa::Algorithm::process
 */
void Awb::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, const SwIspStats *stats,
		  ControlList &metadata)
{
	CamssAwbStats awbStats = calculateRgbMeans(context, stats);

	awbAlgo_.process(context.activeState.awb, frameContext.awb, awbStats,
			 kDefaultLux, metadata);
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
