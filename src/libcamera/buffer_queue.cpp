/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Ideas on Board
 *
 * BufferQueue implementation
 */

#include "libcamera/internal/buffer_queue.h"

#include <libcamera/base/log.h>

namespace libcamera {

LOG_DEFINE_CATEGORY(BufferQueue)

/**
 * \struct BufferQueueDelegate
 * \brief Abstract class that defines the delegate interface for the BufferQueue
 *
 * The BufferQueue needs to have access to the buffer handling functions of the
 * object that wraps the underlying device. This is implemented by means of a
 * delegate that is passed into the buffer queue at construction time. In most
 * cases the \a BufferQueueDelegate template is sufficient.
 *
 * \fn BufferQueueDelegate::allocateBuffers
 * \copydoc V4L2VideoDevice::allocateBuffers
 *
 * \fn BufferQueueDelegate::importBuffers
 * \copydoc V4L2VideoDevice::importBuffers
 *
 * \fn BufferQueueDelegate::releaseBuffers
 * \copydoc V4L2VideoDevice::releaseBuffers
 *
 * \fn BufferQueueDelegate::queueBuffer
 * \brief Queue a buffer to the device
 * \param[in] buffer The buffer to be queued
 *
 * Call queueBuffer on the underlying device.
 *
 * \see V4L2VideoDevice::queueBuffer
 *
 * \var BufferQueueDelegate::bufferReady
 * \copydoc V4L2VideoDevice::bufferReady
 *
 * \struct SimpleBufferQueueDelegate
 * \brief Template implementation of the BufferQueueDelegate interface
 *
 * This class implements the BufferQueueDelegate interface and forwards it
 * to an object that provides the same functions (like V4L2VideoDevice).
 *
 * A pointer (or a moveable object that implements the -> operator) to the
 * target object is passed in at construction time. The user is responsible for
 * ensuring that the target object exists for the whole lifetime of the
 * delegate.
 *
 * \fn SimpleBufferQueueDelegate::SimpleBufferQueueDelegate
 * \param target The target to delegate to
 *
 * \class BufferQueue
 * \brief Helper class to handle buffer queues
 *
 * Handling buffer queues is a common task when dealing with V4L2 video devices.
 * Depending on the specific use case, additional functionality may be required:
 * - Support for internally allocated and imported buffers
 * - Estimation of the sequence number that a buffer will have after dequeuing
 * - Correction for errors in that sequence scheme due to frames being dropped
 *   in the kernel.
 * - Optional addition of a preparation stage for buffers before being queued
 *   to the device
 * - Optional addition of a postprocessing stage after dequeueing
 *
 * This class encapsulates these functionalities in one component. To support
 * arbitrary V4L2VideoDevice like classes, the actual access to the buffer
 * related functions is handled through the BufferQueueDelegate interface
 * with SimpleBufferQueueDelegate providing a default implementation that works
 * with the V4L2VideDevice class.
 *
 * On construction time, it must be specified if a preparation stage and/or a
 * postprocessing stage shall be added.
 *
 * Internally there are 4 queues, holding buffers in each of the following 4
 * states: Idle, Preparing, Capturing, Postprocessing.
 *
 * After creation of the BufferQueue it is important to route all buffer related
 * actions through the queue. That is:
 * 1. Allocation/import of buffers
 * 2. Queueing buffers
 * 3. Releasing buffers
 * 4. Handling the bufferReady signal.
 *
 * The callable functions depend on the flags passed to the constructor and are
 * shown on the following state diagram.
 *
 *  *------*
 *  | Idle |
 *  *------*
 *     |                         +----------------+
 *     +--- prepareBuffer() ---->|  Preparing     |
 *     |                         +----------------+
 *     |                                  |
 *   (no prepare stage)           preparedBuffer()
 *     |                                  |
 *     |                         +----------------+
 *     \--- queueBuffer() ------>| Capturing      |
 *                               +----------------+
 *     /--- buffer was cancelled ------/  |
 *     |                                  |
 *     |                         +----------------+
 *     |                         | Postprocessing | --> bufferReady signal
 *     |                         +----------------+
 *     |/--(no postprocess stage)------/  |
 *     |                                  | postprocessedBuffer()
 *     | /--------------------------------/
 *  *------*
 *  | Idle |
 *  *------*
 *
 * Notes:
 * - If buffers are not allocated by the queue but imported they never end up in
 *   the idle queue but are passed in by prepareBuffer()/queueBuffer() and leave
 *   the Queue after postprocessing.
 * - If a preparing stage is used, queueBuffer can not be called.
 * - If the postprocessing stage is disabled, it will still be used while
 *   emitting the bufferReady signal but the transition to idle happens
 *   automatically afterwards.
 */

/**
 * \enum BufferQueue::State
 * \brief The states a buffer can be in
 *
 * \var BufferQueue::Idle
 * \brief Buffer is not queued
 *
 * \var BufferQueue::Preparing
 * \brief Buffer is being prepared for queueing
 *
 * \var BufferQueue::Capturing
 * \brief Buffer has been queued
 *
 * \var BufferQueue::Postprocessing
 * \brief Buffer being postprocessed
 */

/**
 * \enum BufferQueue::Flags
 * \brief Flags for a BufferQueue
 *
 * \var BufferQueue::HasPrepareStage
 * \brief The queue has a prepare stage
 *
 * \var BufferQueue::HasPostprocessStage
 * \brief The queue has a postprocess stage
 */

/**
 * \brief Construct a BufferQueue
 * \param[in] delegate The delegate
 * \param[in] flags Optional flags
 * \param[in] name Optional name
 *
 * Construct a buffer queue using the given delegate to forward the buffer
 * handling to. The default queue has only Idle and Capturing states. This can
 * be changed using the \a flags parameter, to either add a prepare stage, a
 * postprocessing stage or both.
 */
BufferQueue::BufferQueue(std::unique_ptr<BufferQueueDelegate> &&delegate,
			 int flags, std::string name)
	: nextSequence_(0), name_(std::move(name)), ownsBuffers_(false),
	  hasBuffers_(false), flags_(flags), delegate_(std::move(delegate))
{
	delegate_->bufferReady.connect(this, &BufferQueue::onBufferReady);
}

/**
 * \brief Allocate buffers
 * \param[in] count The number of buffers to allocate
 *
 * This function allocates \a count buffers by calling allocateBuffers() on the
 * delegate and forwarding the return value. A non negative return code is
 * treated as success. The buffers are owned by the BufferQueue.
 *
 * \return The value returned by the BufferQueueDelegate::allocateBuffers()
 */
int BufferQueue::allocateBuffers(unsigned int count)
{
	ASSERT(!hasBuffers_);
	buffers_.clear();
	int ret = delegate_->allocateBuffers(count, &buffers_);
	if (ret < 0)
		return ret;

	for (const auto &buffer : buffers_)
		bufferState_[State::Idle].push_back(buffer.get());

	hasBuffers_ = true;
	ownsBuffers_ = true;
	return ret;
}

/**
 * \brief Import buffers
 * \param[in] count The number of buffers to import
 *
 * This function imports \a count buffers by calling importBuffers() on the
 * delegate and forwarding the return value. A non negative return code is
 * treated as success.
 *
 * \return The value returned by the BufferQueueDelegate::importBuffers()
 */
int BufferQueue::importBuffers(unsigned int count)
{
	int ret = delegate_->importBuffers(count);
	if (ret < 0)
		return ret;

	hasBuffers_ = true;
	ownsBuffers_ = false;
	return 0;
}

/**
 * \brief Get the necessary correction
 *
 * \return The offset to add to resynchronise
 */
int BufferQueue::sequenceCorrection()
{
	return syncHelper_.correction();
}

/**
 * \brief Get the sequence number of the next buffer
 *
 * \return The sequence number including necessary corrections
 */
uint32_t BufferQueue::nextSequence()
{
	return nextSequence_ + syncHelper_.correction();
}

/**
 * \brief Move the next buffer to Preparing state
 * \param[out] sequence A pointer to a variable into which to store the expected
 * sequence number of the buffer
 *
 * This function moves the front buffer from the "Idle" queue to "Preparing"
 * queue. If \a sequence is provided it is set to the expected sequence number
 * of that buffer.
 *
 * \note This function must only be called if the queue has a Preparing state and
 * owns the buffers.
 *
 * \return 0 on success, a negative error code otherwise
 */
int BufferQueue::prepareBuffer(std::optional<uint32_t> sequence)
{
	ASSERT(hasBuffers_);
	ASSERT(ownsBuffers_);
	ASSERT(flags_ & HasPrepareStage);
	ASSERT(!bufferState_[State::Idle].empty());

	FrameBuffer *buffer = bufferState_[State::Idle].front();
	return prepareBuffer(buffer, sequence);
}

/**
 * \brief Move a buffer to Preparing state
 * \param[in] buffer The buffer
 * \param[out] sequence A pointer to a variable into which to store the expected
 * sequence number of the buffer
 *
 * This function moves \a buffer to the "Preparing" queue. If \a sequence is
 * provided it is set to the expected sequence number of that buffer.
 *
 * \note This function must only be called if the queue has a Preparing state. If
 * the queue owns the buffer, \a buffer must point to the front buffer of the
 * idle queue.
 *
 * \return 0 on success, a negative error code otherwise
 */
int BufferQueue::prepareBuffer(FrameBuffer *buffer, std::optional<uint32_t> sequence)
{
	ASSERT(flags_ & HasPrepareStage);

	return internalPrepareBuffer(buffer, sequence);
}

/**
 * \brief Exit Preparing state
 *
 * This function pops the frontmost buffer from the Preparing queue and queues
 * it on the underlying device by calling queueBuffer() on the delegate.
 *
 * \note This function must only be called if the queue has a Preparing state.
 *
 * \return 0 on success, a negative error code otherwise
 */
int BufferQueue::prepareBufferDone()
{
	ASSERT(flags_ & HasPrepareStage);

	return internalPreparedBuffer(true);
}

/**
 * \brief Exit Preparing state with failure
 *
 * This function pops the frontmost buffer from the Preparing queue and returns
 * it to the Idle queue without queuing it to the underlying device.
 *
 * \note This function must only be called if the queue has a Preparing state.
 *
 * \return 0 on success, a negative error code otherwise
 */
int BufferQueue::prepareBufferFailed()
{
	ASSERT(flags_ & HasPrepareStage);

	return internalPreparedBuffer(false);
}

/**
 * \brief Queue the next buffer
 * \param[out] sequence The expected sequence of the buffer
 *
 * This function queues the front buffer from the idle queue to the underlying
 * device by calling queueBuffer() on the delegate. If \a sequence is provided
 * it is set to the expected sequence number of that buffer.
 *
 * \note This function must only be called if the queue does not have a Preparing
 * state and owns the buffers.
 *
 * \return 0 on success, a negative error code otherwise
 */
int BufferQueue::queueBuffer(std::optional<uint32_t> sequence)
{
	ASSERT(hasBuffers_);
	ASSERT(ownsBuffers_);

	auto &src = bufferState_[State::Idle];
	ASSERT(!src.empty());

	return queueBuffer(src.front(), sequence);
}

/**
 * \brief Queue a buffer
 * \param[in] buffer The buffer
 * \param[out] sequence The expected sequence of the buffer
 *
 * This function queues \a buffer to the underlying device ba calling
 * queueBuffer() on the delegate. If \a sequence is provided it is set to the
 * expected sequence number of that buffer.
 *
 * \note This function must only be called if the queue does not have a Preparing
 * state. If the queue owns the buffers, \a buffer must point to the front
 * buffer of the idle queue.
 *
 * \return 0 on success, a negative error code otherwise
 */
int BufferQueue::queueBuffer(FrameBuffer *buffer, std::optional<uint32_t> sequence)
{
	ASSERT(!(flags_ & HasPrepareStage));
	return internalPrepareBuffer(buffer, sequence);
}

/**
 * \brief Exit Postprocessing state
 *
 * This function pops the frontmost buffer from the "Postprocessing" queue and
 * puts it back to the idle queue in the case that the buffers are owned by the
 * queue.
 *
 * \note This function must only be called if the queue has a Preparing state.
 */
void BufferQueue::postprocessedBuffer()
{
	ASSERT(hasBuffers_);
	ASSERT(flags_ & HasPostprocessStage);
	return internalPostprocessedBuffer();
}

/**
 * \brief Release buffers
 *
 * This function releases the allocated or imported buffers by calling
 * releaseBuffers() on the delegate.
 *
 * \return 0 on success, a negative error code otherwise
 */
int BufferQueue::releaseBuffers()
{
	ASSERT(count(State::Idle) == buffers_.size());
	ASSERT(empty(State::Preparing) && empty(State::Capturing) && empty(State::Postprocessing));

	bufferState_[State::Idle] = {};
	buffers_.clear();
	hasBuffers_ = false;
	syncHelper_.reset();
	nextSequence_ = 0;
	expectedSequence_.clear();

	return delegate_->releaseBuffers();
}

/**
 * \brief Check if queue is empty
 * \param[in] state The state
 *
 * \return True if the queue for the given state is empty, false otherwise
 */
bool BufferQueue::empty(BufferQueue::State state) const
{
	return bufferState_[state].empty();
}

/**
 * \brief Get the number of buffers of a queue
 * \param[in] state The state
 *
 * \return The number of buffers in that state
 */
size_t BufferQueue::count(BufferQueue::State state) const
{
	return bufferState_[state].size();
}

/**
 * \brief Get the front buffer of a queue
 * \param[in] state The state
 *
 * \return The front buffer of the queue, or null otherwise
 */
FrameBuffer *BufferQueue::front(BufferQueue::State state)
{
	if (empty(state))
		return nullptr;
	return bufferState_[state].front();
}

/**
 * \brief Get the expected sequence for a buffer
 * \param[in] buffer The buffer
 *
 * \return The expected sequence
 */
unsigned int BufferQueue::expectedSequence(FrameBuffer *buffer) const
{
	auto it = expectedSequence_.find(buffer);
	ASSERT(it != expectedSequence_.end());
	return it->second;
}

/**
 * \brief Get the allocated buffers
 *
 * \return The buffers owned by the queue
 */
const std::vector<std::unique_ptr<FrameBuffer>> &BufferQueue::buffers() const
{
	return buffers_;
}

/**
 * \var BufferQueue::bufferReady
 * \brief A Signal emitted when a framebuffer completes
 *
 * When this signal is emitted the buffer will be in Postprocessing state. If
 * the queue was constructed without a postprocessing stage, the buffer will
 * automatically move to the idle state after the signal was emitted. Otherwise
 * it will stay in postprocessing state until postprocessedBuffer() is called.
 */
void BufferQueue::onBufferReady(FrameBuffer *buffer)
{
	auto &meta = buffer->metadata();
	auto &src = bufferState_[State::Capturing];
	ASSERT(!src.empty());

	/*
	 * V4L2 does not guarantee that buffers are dequeued in order. We expect
	 * drivers to usually do so, and therefore warn, if a buffer is returned
	 * out of order. After streamoff V4L2VideoDevice returns the buffers in
	 * arbitrary order so there is no warning needed in that case.
	 */
	auto srcPos = std::find(src.begin(), src.end(), buffer);
	ASSERT(srcPos != src.end());

	if (srcPos != src.begin() &&
	    meta.status != FrameMetadata::FrameCancelled)
		LOG(BufferQueue, Warning) << ": Dequeued buffer out of order " << buffer;

	if (meta.status == FrameMetadata::FrameCancelled) {
		syncHelper_.cancelBuffer();
		if (ownsBuffers_) {
			/* Move buffer to Idle queue */
			auto &dst = bufferState_[State::Idle];
			dst.splice(dst.end(), src, srcPos);
		} else {
			src.erase(srcPos);
		}
	} else {
		/* Move buffer to Postprocessing queue */
		syncHelper_.dequeue(meta.sequence);
		auto &dst = bufferState_[State::Postprocessing];
		dst.splice(dst.end(), src, srcPos);
	}

	bufferReady.emit(buffer);

	if (!(flags_ & HasPostprocessStage) &&
	    meta.status != FrameMetadata::FrameCancelled)
		internalPostprocessedBuffer();
}

int BufferQueue::internalPrepareBuffer(FrameBuffer *buffer, std::optional<uint32_t> sequence)
{
	ASSERT(hasBuffers_);

	uint32_t seq = sequence.value_or(nextSequence());
	auto &src = bufferState_[State::Idle];
	auto &dst = bufferState_[State::Preparing];

	if (ownsBuffers_) {
		ASSERT(!src.empty());
		ASSERT(src.front() == buffer);
	}

	LOG(BufferQueue, Debug) << ":Buffer prepare: "
				<< buffer;

	expectedSequence_[buffer] = seq;

	if (ownsBuffers_)
		dst.splice(dst.end(), src, src.begin());
	else
		dst.push_back(buffer);

	nextSequence_ = seq + 1;

	if (!(flags_ & HasPrepareStage))
		return internalPreparedBuffer(true);

	return 0;
}

int BufferQueue::internalPreparedBuffer(bool successful)
{
	auto &src = bufferState_[State::Preparing];
	ASSERT(!src.empty());

	FrameBuffer *buffer = src.front();
	int ret = 0;

	/* Only queue if the preparation was successful */
	if (successful) {
		ret = delegate_->queueBuffer(buffer);
		if (ret < 0)
			LOG(BufferQueue, Error) << "Failed to queue buffer: "
						<< strerror(-ret);
	}

	if (!successful || ret < 0) {
		if (ownsBuffers_) {
			auto &dst = bufferState_[State::Idle];
			dst.splice(dst.end(), src, src.begin());
		} else {
			src.pop_front();
		}
		return ret;
	} else {
		syncHelper_.queue(expectedSequence_[buffer]);
	}

	auto &dst = bufferState_[State::Capturing];
	dst.splice(dst.end(), src, src.begin());

	LOG(BufferQueue, Debug) << " Queued buffer: " << buffer;

	return 0;
}

void BufferQueue::internalPostprocessedBuffer()
{
	auto &src = bufferState_[State::Postprocessing];
	auto &dst = bufferState_[State::Idle];
	ASSERT(!src.empty());

	if (ownsBuffers_)
		dst.splice(dst.end(), src, src.begin());
	else
		src.pop_front();
}

} /* namespace libcamera */
