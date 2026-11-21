/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Various helper function templates for IPAs and the software ISP,
 * these are not in libipa because of software ISP use.
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#pragma once

#include <cmath>
#include <span>

#include "libcamera/internal/matrix.h"

namespace libcamera {

class IpaHelpers
{
public:
	template<typename T>
	static void calculateGammaContrastTable(const double gamma,
						const double contrastExp,
						const double max,
						std::span<T> gammaTable)
	{
		const double divisor = gammaTable.size() - 1.0;
		for (unsigned int i = 0; i < gammaTable.size(); i++) {
			double normalized = i / divisor;
			/* Convert 0..2 to 0..infinity; avoid actual inifinity at tan(pi/2) */
			/* Apply simple S-curve */
			if (normalized < 0.5)
				normalized = 0.5 * std::pow(normalized / 0.5, contrastExp);
			else
				normalized = 1.0 - 0.5 * std::pow((1.0 - normalized) / 0.5, contrastExp);
			gammaTable[i] = max * std::pow(normalized, gamma);
		}
	}

	template<typename T>
	static void applySaturation(Matrix<T, 3, 3> &matrix, T saturation)
	{
		/* https://en.wikipedia.org/wiki/YCbCr#ITU-R_BT.601_conversion */
		const Matrix<T, 3, 3> rgb2ycbcr{
			{ 0.256788235294, 0.504129411765, 0.0979058823529,
			  -0.148223529412, -0.290992156863, 0.439215686275,
			  0.439215686275, -0.367788235294, -0.0714274509804 }
		};
		const Matrix<T, 3, 3> ycbcr2rgb{
			{ 1.16438356164, 0, 1.59602678571,
			  1.16438356164, -0.391762290094, -0.812967647235,
			  1.16438356164, 2.01723214285, 0 }
		};
		const Matrix<T, 3, 3> saturationMatrix{
			{ 1, 0, 0,
			  0, saturation, 0,
			  0, 0, saturation }
		};
		matrix = ycbcr2rgb * saturationMatrix * rgb2ycbcr * matrix;
	}
};

} /* namespace libcamera */
