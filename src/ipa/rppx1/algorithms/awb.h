/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Ideas On Board
 *
 * RPP-X1 auto white balance algorithm
 */

#pragma once

#include "libipa/awb.h"
#include "libipa/fixedpoint.h"

#include "algorithm.h"

namespace libcamera {

namespace ipa::rppx1::algorithms {

class RppX1AwbStats;

class Awb : public Algorithm
{
public:
	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPACameraSensorInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     RppX1Params *params,
		     bool initialize) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const RppX1Stats *stats,
		     ControlList &metadata) override;

private:
	using GainQ = UQ<6, 12>;

	RppX1AwbStats calculateRgbMeans(const IPAFrameContext &frameContext,
					const rppx1_wbmeas_stats &awb) const;

	AwbAlgorithm<GainQ> awbAlgo_;
};

} /* namespace ipa::rppx1::algorithms */

} /* namespace libcamera */
