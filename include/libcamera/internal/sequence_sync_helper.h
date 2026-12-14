/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Ideas on Board
 *
 * Sequence sync helper
 */

#pragma once

#include <optional>
#include <queue>

#include <libcamera/base/log.h>

namespace libcamera {

class SequenceSyncHelper
{
public:
	int dequeue(size_t sequence);
	int cancelBuffer();
	int correction();
	size_t nextSequence();
	void queue(uint32_t expectedSequence);
	void reset();

private:
	struct FrameInfo {
		size_t expectedSequence;
		int correction;
	};

	std::queue<FrameInfo> frameInfos_;
	std::optional<uint32_t> lastPushedSequence_;
	int correctionToApply_ = 0;
	int expectedOffset_ = 0;
};

} /* namespace libcamera */
