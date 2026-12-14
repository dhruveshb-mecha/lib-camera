/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Ideas on Board.
 *
 * Helper to synchronize buffer sequences
 */

#include "libcamera/internal/sequence_sync_helper.h"

#include <libcamera/base/log.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(SequenceSyncHelper)

/**
 * \file sequence_sync_helper.h
 * \class SequenceSyncHelper
 * \brief Helper to synchronize buffer sequences
 *
 * On a V4L2 buffer the sequence number is not known until the buffer is
 * dequeued. To pre-plan regulation it is however necessary to estimate the
 * sequence number of a buffer before queueing the buffer (or multiple buffers).
 * By the time a difference between the expected and observed sequence number
 * for a buffer is detected in most cases multiple additional buffers are
 * already queued to the kernel and all of them therefore carry the same error.
 * Simply adding the observed difference on dequeue therefore doesn't help and
 * leads to oscillations. This class tracks the sequence corrections over time
 * and helps in keeping the sequence numbers in sync.
 */

/**
 * \brief Tell the sync helper that a buffer was dequeued
 * \param sequence The sequence number of the buffer
 *
 * This function needs to be called when a buffer was dequeued successfully. The
 * sync helper calculates necessary corrections and keeps track of corrections
 * already applied. If a buffer gets cancelled, cancelBuffer() must be called
 * instead.
 *
 * \return The correction to add when queuing the next buffer to resynchronize
 */
int SequenceSyncHelper::dequeue(size_t sequence)
{
	/*
	 * For every frame a correction (which can also be 0) is pushed to the
	 * corrections_ vector. So if we received a frame, it must be non-empty.
	 */
	ASSERT(!frameInfos_.empty());
	auto &info = frameInfos_.front();
	int diff = static_cast<int64_t>(sequence) - info.expectedSequence;
	int corr = info.correction;

	expectedOffset_ -= corr;
	int necessaryCorrection = diff - expectedOffset_;
	correctionToApply_ += necessaryCorrection;

	LOG(SequenceSyncHelper, Debug)
		<< "Sync buffer "
		<< "expected: " << info.expectedSequence
		<< " actual: " << sequence
		<< " correction: " << corr
		<< " expectedOffset: " << expectedOffset_
		<< " correctionToApply " << correctionToApply_;

	expectedOffset_ += necessaryCorrection;
	frameInfos_.pop();

	return necessaryCorrection;
}

/**
 * \brief Tell the sync helper that a buffer was cancelled
 *
 * This function needs to be called when a buffer was cancelled.
 */
int SequenceSyncHelper::cancelBuffer()
{
	int corr = frameInfos_.front().correction;
	correctionToApply_ += corr;
	frameInfos_.pop();
	return corr;
}

/**
 * \brief Get the necessary correction
 *
 * Get the correction that must be applied to the sequence numbers to
 * synchronize.
 *
 * \return The correction to apply
 */
int SequenceSyncHelper::correction()
{
	return correctionToApply_;
}

/**
 * \brief Get the next sequence
 *
 * Get the next sequence number. This will be the last sequence number pushed
 * incremented by one and necessary corrections added.
 *
 * \return The next sequence number
 */
size_t SequenceSyncHelper::nextSequence()
{
	if (!lastPushedSequence_.has_value())
		return 0;

	return lastPushedSequence_.value() + 1 + correctionToApply_;
}

/**
 * \brief Tell the sync helper that a buffer was queued
 * \param expectedSequence The expected sequence number of that buffer
 *
 * This must be called for every frame that gets pushed into the queue. In most
 * cases sequence can be nextSequence().
 */
void SequenceSyncHelper::queue(uint32_t expectedSequence)
{
	int correction = 0;
	if (lastPushedSequence_.has_value()) {
		correction = expectedSequence - static_cast<int64_t>(*lastPushedSequence_ + 1);
		correctionToApply_ -= correction;
		LOG(SequenceSyncHelper, Debug)
			<< "Push correction " << correction
			<< " correctionToApply " << correctionToApply_;
	}

	frameInfos_.push({ expectedSequence, correction });
	lastPushedSequence_ = expectedSequence;
}

/**
 * \brief Reset the sync helper
 */
void SequenceSyncHelper::reset()
{
	frameInfos_ = {};
	correctionToApply_ = 0;
	expectedOffset_ = 0;
}

} /* namespace libcamera */
