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
};

} /* namespace libcamera */
