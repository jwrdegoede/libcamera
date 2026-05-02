/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS Image Processing Algorithm module
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Based on the Software ISP IPA which is:
 * Copyright (C) 2024-2025 Red Hat Inc.
 */

#pragma once

#include <libcamera/controls.h>

#include "libcamera/internal/value_node.h"

#include "camss/ipa_context.h"
#include "libipa/awb.h"
#include "libipa/fixedpoint.h"

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class CamssAwbStats;

class Awb : public Algorithm
{
public:
	Awb() = default;
	~Awb() = default;

	int init(IPAContext &context,
		 const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;

	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     CamssParams *params) override;
	void process(IPAContext &context,
		     const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	CamssAwbStats calculateRgbMeans(IPAContext &context,
					const SwIspStats *stats) const;

	/*
	 * There actually is no Q register format for Camss, but allow the
	 * colour gains to range in the [0.0f, 3.999f] interval, which seems
	 * reasonable.
	 */
	AwbAlgorithm<UQ<2, 8>> awbAlgo_;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
