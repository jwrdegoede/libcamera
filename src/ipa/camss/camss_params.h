/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS ISP Parameters
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#pragma once

#include <stdint.h>

#include <linux/qcom/camss-config.h>
#include <linux/videodev2.h>

#include <libipa/v4l2_params.h>

namespace libcamera {

namespace ipa::camss {

enum class CamssBlocks : uint16_t {
	AwbGainsV1_4,
	ChromaEnhV1_2,
	ColorCorrectV1_3,
	GlutV1_5,
};

namespace details {

template<CamssBlocks B>
struct block_type {
};

#define CAMSS_DEFINE_BLOCK_TYPE(id, cfgType, blkType)                    \
	template<>                                                       \
	struct block_type<CamssBlocks::id> {                             \
		using type = struct camss_params_##cfgType;              \
		static constexpr camss_params_block_type blockType =     \
			camss_params_block_type::CAMSS_PARAMS_##blkType; \
	}

CAMSS_DEFINE_BLOCK_TYPE(AwbGainsV1_4, wb_gain_v1_4, WB_GAIN_V1_4);
CAMSS_DEFINE_BLOCK_TYPE(ChromaEnhV1_2, chroma_enhan_v1_2, CHROMA_ENHAN_V1_2);
CAMSS_DEFINE_BLOCK_TYPE(ColorCorrectV1_3, color_correct_v1_3, COLOR_CORRECT_V1_3);
CAMSS_DEFINE_BLOCK_TYPE(GlutV1_5, glut_v1_5, GLUT_V1_5);

struct param_traits {
	using id_type = CamssBlocks;

	template<id_type Id>
	using id_to_details = block_type<Id>;
};

} /* namespace details */

class CamssParams : public V4L2Params<details::param_traits>
{
public:
	CamssParams(std::span<uint8_t> data)
		: V4L2Params(data, V4L2_ISP_PARAMS_VERSION_V1)
	{
	}
};

} /* namespace ipa::camss */

} /* namespace libcamera */
