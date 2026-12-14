/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Ideas on Board
 *
 * Buffer queue helper
 */

#pragma once

#include <map>
#include <memory>
#include <optional>

#include <libcamera/base/log.h>
#include <libcamera/base/signal.h>

#include <libcamera/framebuffer.h>

#include "sequence_sync_helper.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(RkISP1Schedule)

struct BufferQueueDelegate {
	virtual ~BufferQueueDelegate() = default;
	virtual int allocateBuffers(unsigned int count,
				    std::vector<std::unique_ptr<FrameBuffer>> *buffers) = 0;
	virtual int importBuffers(unsigned int count) = 0;
	virtual int releaseBuffers() = 0;

	virtual int queueBuffer(FrameBuffer *buffer) = 0;

	Signal<FrameBuffer *> bufferReady;
};

template<typename T>
struct SimpleBufferQueueDelegate : public BufferQueueDelegate {
	SimpleBufferQueueDelegate(T &&target) : target_(target)
	{
		target_->bufferReady.connect(this, [this](FrameBuffer *buffer) {
			this->bufferReady.emit(buffer);
		});
	}

	~SimpleBufferQueueDelegate()
	{
		target_->bufferReady.disconnect(this);
	}

	int allocateBuffers(unsigned int count,
			    std::vector<std::unique_ptr<FrameBuffer>> *buffers) override
	{
		return target_->allocateBuffers(count, buffers);
	}

	int importBuffers(unsigned int count) override
	{
		return target_->importBuffers(count);
	}

	int queueBuffer(FrameBuffer *buffer) override
	{
		return target_->queueBuffer(buffer);
	}

	int releaseBuffers() override
	{
		return target_->releaseBuffers();
	}

private:
	T target_;
};

class BufferQueue : protected Loggable
{
public:
	enum class State {
		Idle = 0,
		Preparing,
		Capturing,
		Postprocessing
	};

	enum Flags {
		HasPrepareStage = 1,
		HasPostprocessStage = 2
	};

	BufferQueue(std::unique_ptr<BufferQueueDelegate> &&delegate, int flags = 0, std::string name = {});

	int allocateBuffers(unsigned int count);
	int importBuffers(unsigned int count);
	int releaseBuffers();

	int sequenceCorrection();
	uint32_t nextSequence();

	int prepareBuffer(std::optional<uint32_t> sequence = std::nullopt);
	int prepareBuffer(FrameBuffer *buffer, std::optional<uint32_t> sequence = std::nullopt);
	int prepareBufferDone();
	int prepareBufferFailed();

	int queueBuffer(std::optional<uint32_t> sequence = std::nullopt);
	int queueBuffer(FrameBuffer *buffer, std::optional<uint32_t> sequence = std::nullopt);

	void postprocessedBuffer();

	bool empty(State state) const;
	size_t count(State state) const;
	FrameBuffer *front(State state);

	unsigned int expectedSequence(FrameBuffer *buffer) const;
	const std::vector<std::unique_ptr<FrameBuffer>> &buffers() const;

	Signal<FrameBuffer *> bufferReady;
protected:
	std::string logPrefix() const override { return name_; }

private:
	/*
	 * This basically implements a
	 * std::map<State, std::list<FrameBuffer *>>
	 * backed by an array and therefore direct indexing
	 */
	using StateMapBase = std::array<std::list<FrameBuffer *>, utils::to_underlying(State::Postprocessing) + 1>;
	class StateMap : public StateMapBase
	{
	public:
		StateMap::value_type &operator[](State e)
		{
			return StateMapBase::operator[](utils::to_underlying(e));
		}
		const StateMap::value_type &operator[](State e) const
		{
			return StateMapBase::operator[](utils::to_underlying(e));
		}
	};

	void onBufferReady(FrameBuffer *buffer);

	int internalPrepareBuffer(FrameBuffer *buffer, std::optional<uint32_t> sequence);
	int internalPreparedBuffer(bool successful);
	void internalPostprocessedBuffer();

	StateMap bufferState_;
	std::map<FrameBuffer *, unsigned int> expectedSequence_;
	std::vector<std::unique_ptr<FrameBuffer>> buffers_;
	SequenceSyncHelper prepareSyncHelper_;
	SequenceSyncHelper syncHelper_;
	uint32_t nextSequence_;
	std::string name_;
	bool ownsBuffers_;
	bool hasBuffers_;
	int flags_;
	std::unique_ptr<BufferQueueDelegate> delegate_;
};

} /* namespace libcamera */
