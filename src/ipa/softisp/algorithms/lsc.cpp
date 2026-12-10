/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Lens shading correction
 */

#include "lsc.h"

#include <libcamera/base/log.h>

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspLsc)

int Lsc::init(IPAContext &context, const ValueNode &tuningData)
{
	auto &tuningGridSize = tuningData["gridSize"];
	if (tuningGridSize.isEmpty()) {
		/* Just for backward compatibility, should be erroneous otherwise. */
		gridSize_ = defaultGridSize_;
	} else {
		if (!tuningGridSize.isDictionary()) {
			LOG(IPASoftIspLsc, Error)
				<< "Invalid LSC grid size specification in the tuning file";
			return -1;
		}
		auto gridWidth = tuningGridSize["width"].get<unsigned int>();
		auto gridHeight = tuningGridSize["height"].get<unsigned int>();
		if (!gridWidth || !gridHeight ||
		    gridWidth <= 1 || gridWidth > DebayerParams::kLscMaxGridSize ||
		    gridHeight <= 1 || gridHeight > DebayerParams::kLscMaxGridSize) {
			LOG(IPASoftIspLsc, Error)
				<< "LSC grid values in the tuning file missing or out of range "
				<< "(1-" << DebayerParams::kLscMaxGridSize << ")";
			return -1;
		}
		gridSize_ = Size(gridWidth.value(), gridHeight.value());
	}

	int ret = lscAlgo_.init(tuningData, context.ctrlMap,
				{ .keys = { "r", "g", "b" },
				  .numHSamples = gridSize_.width,
				  .numVSamples = gridSize_.height,
				  .sensorSize = context.sensorInfo.activeArea.size() });
	if (ret)
		return ret;

	context.lscGridSize = gridSize_;

	return 0;
}

int Lsc::configure(IPAContext &context,
		   [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	std::vector<double> gridPosX, gridPosY;
	for (unsigned int i = 0; i < gridSize_.width; i++)
		gridPosX.push_back(static_cast<double>(i) / (gridSize_.width - 1));
	for (unsigned int i = 0; i < gridSize_.height; i++)
		gridPosY.push_back(static_cast<double>(i) / (gridSize_.height - 1));

	return lscAlgo_.configure(context.activeState.lsc,
				  context.sensorInfo.analogCrop,
				  gridPosX, gridPosY);
}

void Lsc::prepare([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  DebayerParams *params)
{
	unsigned int ct = frameContext.awb.colourTemperature;
	constexpr unsigned int minTemperatureChange = 100;

	if (!frameContext.lsc.enabled) {
		if (lastAppliedCt_ != 0) {
			params->lscLut = DebayerParams::identityLscLut;
			params->lscLutVersion++;
			lastAppliedCt_ = 0;

			LOG(IPASoftIspLsc, Debug)
				<< "LSC disabled (version " << params->lscLutVersion << ")";
		}
		return;
	}

	if (utils::abs_diff(ct, lastAppliedCt_) < minTemperatureChange)
		return;

	const auto &set = lscAlgo_.interpolateComponents(ct);

	const auto &red = set.at("r");
	const auto &green = set.at("g");
	const auto &blue = set.at("b");

	DebayerParams::LscLookupTable &lut = params->lscLut;
	for (unsigned int i = 0, j = 0; i < gridSize_.width * gridSize_.height; i++) {
		lut[j++] = red[i];
		lut[j++] = green[i];
		lut[j++] = blue[i];
		lut[j++] = 0; /* padding */
	}
	params->lscLutVersion++;

	LOG(IPASoftIspLsc, Debug)
		<< "LSC updated to version " << params->lscLutVersion
		<< " and temperature " << ct << " (was " << lastAppliedCt_ << ")";

	lastAppliedCt_ = ct;
}

void Lsc::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	lscAlgo_.queueRequest(context.activeState.lsc, frameContext.lsc,
			      controls);
}

void Lsc::process([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] const SwIspStats *stats,
		  ControlList &metadata)
{
	lscAlgo_.process(frameContext.lsc, metadata);
}

REGISTER_IPA_ALGORITHM(Lsc, "Lsc")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
