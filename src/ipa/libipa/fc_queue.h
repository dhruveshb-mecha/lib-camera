/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2022, Google Inc.
 *
 * IPA Frame context queue
 */

#pragma once

#include <stdint.h>
#include <vector>

#include <libcamera/base/log.h>
#include <libcamera/controls.h>

namespace libcamera {

LOG_DECLARE_CATEGORY(FCQueue)

namespace ipa {

template<typename T>
class FCQueue;

struct FrameContext {
	uint32_t frame() const { return frame_; }

private:
	template<typename T> friend class FCQueue;
	uint32_t frame_;
};

template<typename T>
class FCQueue
{
public:
	using InitCallback = std::function<void(T &, const ControlList &)>;

	FCQueue(unsigned int size)
		: contexts_(size)
	{
	}

	void setInitCallback(const InitCallback &cb)
	{
		initCallback_ = cb;
	}

	void clear()
	{
		for (T &ctx : contexts_) {
			ctx.frame_ = 0;
		}
		initialized_ = false;
	}

	T &getOrInitContext(unsigned int frame, const ControlList &controls = {})
	{
		T &fc = contexts_[frame % contexts_.size()];
		FrameContext &frameContext = fc;

		/*
		 * For frame 0, it is impossible check if it was initialized by
		 * checking frame == frameContext.frame_ because all frame_
		 * members get set to zero on clear().
		 */
		if (!initialized_) {
			if (frame != 0)
				LOG(FCQueue, Error)
					<< "First FCQueue context was not frame 0."
					<< " This needs checking.";
			fc = {};
			frameContext.frame_ = frame;
			initCallback_(fc, controls);
			initialized_ = true;
			return fc;
		}

		/*
		 * If the IPA algorithms try to access a frame context slot which
		 * has been already overwritten by a newer context, it means the
		 * frame context queue has overflowed and the desired context
		 * has been forever lost. The pipeline handler shall avoid
		 * queueing more requests to the IPA than the frame context
		 * queue size.
		 */
		if (frame < frameContext.frame_)
			LOG(FCQueue, Fatal) << "Frame context for " << frame
					    << " has been overwritten by "
					    << frameContext.frame_;

		if (frame == frameContext.frame_) {
			if (!controls.empty()) {
				/* Too late to apply the controls. Store them for later. */
				LOG(FCQueue, Warning)
					<< "Request underrun. Controls for frame "
					<< frame << " are delayed ";
				controlsToApply_.merge(controls,
						       ControlList::MergePolicy::OverwriteExisting);
			}
			LOG(FCQueue, Debug) << "Got " << frame;
			return fc;
		}

		const ControlList *controls2 = &controls;
		if (!controlsToApply_.empty()) {
			LOG(FCQueue, Debug) << "Applied late controls on frame" << frame;
			controlsToApply_.merge(controls, ControlList::MergePolicy::OverwriteExisting);
			controls2 = &controlsToApply_;
		}

		LOG(FCQueue, Debug) << "Init " << frame;

		fc = {};
		frameContext.frame_ = frame;
		initCallback_(fc, *controls2);
		controlsToApply_.clear();

		return fc;
	}

private:
	std::vector<T> contexts_;
	InitCallback initCallback_;
	ControlList controlsToApply_;
	bool initialized_;
};

} /* namespace ipa */

} /* namespace libcamera */
