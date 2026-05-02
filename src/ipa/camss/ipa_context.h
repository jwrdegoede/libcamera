/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS Image Processing Algorithm module
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Based on the Software ISP IPA which is:
 * Copyright (C) 2024-2026 Red Hat, Inc.
 */

#pragma once

#include <array>
#include <memory>
#include <optional>
#include <stdint.h>

#include <libcamera/controls.h>

#include "libcamera/internal/matrix.h"
#include "libcamera/internal/vector.h"

#include <libipa/agc.h>
#include <libipa/awb.h>
#include <libipa/camera_sensor_helper.h>
#include <libipa/ccm.h>
#include <libipa/fc_queue.h>

#include "core_ipa_interface.h"

namespace libcamera {

namespace ipa::camss {

struct IPASessionConfiguration {
	ipa::agc::Session agc;
	struct {
		uint16_t level;
	} blc;
};

struct IPAActiveState {
	ipa::awb::ActiveState awb;
	ipa::ccm::ActiveState ccm;
	ipa::agc::ActiveState agc;

	Matrix<float, 3, 3> combinedMatrix;

	struct {
		float gamma;
		/* 0..2 range, 1.0 = normal */
		float contrast;
		float saturation;
		bool updateGlut;
	} adjust;
};

struct IPAFrameContext : public FrameContext {
	ipa::awb::FrameContext awb;
	ipa::ccm::FrameContext ccm;
	ipa::agc::FrameContext agc;

	struct {
		uint32_t exposure;
		double gain;
	} sensor;

	float gamma;
	float contrast;
	float saturation;
};

struct IPAContext {
	IPAContext(unsigned int frameContextSize)
		: frameContexts(frameContextSize)
	{
	}

	IPACameraSensorInfo sensorInfo;
	ControlInfoMap sensorControls;
	std::unique_ptr<CameraSensorHelper> camHelper;
	IPASessionConfiguration configuration;
	IPAActiveState activeState;
	FCQueue<IPAFrameContext> frameContexts;
	ControlInfoMap::Map ctrlMap;
};

} /* namespace ipa::camss */

} /* namespace libcamera */
