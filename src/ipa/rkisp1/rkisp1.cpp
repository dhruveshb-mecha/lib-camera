/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2019, Google Inc.
 *
 * RkISP1 Image Processing Algorithms
 */

#include <algorithm>
#include <functional>
#include <stdint.h>
#include <string.h>

#include <linux/rkisp1-config.h>
#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/framebuffer.h>
#include <libcamera/request.h>

#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>
#include <libcamera/ipa/rkisp1_ipa_interface.h>

#include "libcamera/internal/formats.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/yaml_parser.h"

#include "algorithms/algorithm.h"
#include "libipa/agc.h"

#include "ipa_context.h"
#include "params.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(IPARkISP1)

namespace ipa::rkisp1 {

/* Maximum number of frame contexts to be held */
static constexpr uint32_t kMaxFrameContexts = 16;

class IPARkISP1 : public IPARkISP1Interface, public Module
{
public:
	IPARkISP1();

	int init(const IPASettings &settings, unsigned int hwRevision,
		 uint32_t supportedBlocks,
		 const IPACameraSensorInfo &sensorInfo,
		 const ControlInfoMap &sensorControls,
		 ControlInfoMap *ipaControls) override;
	void start(const ControlList &controls, const uint32_t paramBufferId,
		   StartResult *result) override;
	void stop() override;

	int configure(const IPAConfigInfo &ipaConfig,
		      const std::map<uint32_t, IPAStream> &streamConfig,
		      ControlInfoMap *ipaControls) override;
	void mapBuffers(const std::vector<IPABuffer> &buffers) override;
	void unmapBuffers(const std::vector<unsigned int> &ids) override;

	void queueRequest(const uint32_t frame, const ControlList &controls) override;
	void computeParams(const uint32_t frame, const uint32_t bufferId) override;
	void processStats(const uint32_t frame, const uint32_t bufferId,
			  const ControlList &sensorControls) override;

protected:
	std::string logPrefix() const override;

private:
	uint32_t computeParamsInternal(IPAFrameContext &frameContext, const uint32_t bufferId);

	void updateControls(ControlInfoMap *ipaControls);
	ControlList getSensorControls(const IPAFrameContext &context);
	void queueRequest(IPAFrameContext &frameContext,
			  const ControlList &controls);

	std::map<unsigned int, FrameBuffer> buffers_;
	std::map<unsigned int, MappedFrameBuffer> mappedBuffers_;

	/* Local parameter storage */
	struct IPAContext context_;
	bool initializeParams_;
	uint32_t lastParamsComputed_;
};

namespace {

const IPAHwSettings ipaHwSettingsV10{
	RKISP1_CIF_ISP_AE_MEAN_MAX_V10,
	RKISP1_CIF_ISP_HIST_BIN_N_MAX_V10,
	RKISP1_CIF_ISP_HISTOGRAM_WEIGHT_GRIDS_SIZE_V10,
	RKISP1_CIF_ISP_GAMMA_OUT_MAX_SAMPLES_V10,
	0,
	false,
};

const IPAHwSettings ipaHwSettingsIMX8MP{
	RKISP1_CIF_ISP_AE_MEAN_MAX_V10,
	RKISP1_CIF_ISP_HIST_BIN_N_MAX_V10,
	RKISP1_CIF_ISP_HISTOGRAM_WEIGHT_GRIDS_SIZE_V10,
	RKISP1_CIF_ISP_GAMMA_OUT_MAX_SAMPLES_V10,
	0,
	true,
};

const IPAHwSettings ipaHwSettingsV12{
	RKISP1_CIF_ISP_AE_MEAN_MAX_V12,
	RKISP1_CIF_ISP_HIST_BIN_N_MAX_V12,
	RKISP1_CIF_ISP_HISTOGRAM_WEIGHT_GRIDS_SIZE_V12,
	RKISP1_CIF_ISP_GAMMA_OUT_MAX_SAMPLES_V12,
	0,
	false,
};

/* List of controls handled by the RkISP1 IPA */
const ControlInfoMap::Map rkisp1Controls{
	{ &controls::DebugMetadataEnable, ControlInfo(false, true, false) },
	{ &controls::draft::NoiseReductionMode, ControlInfo(controls::draft::NoiseReductionModeValues) },
};

} /* namespace */

IPARkISP1::IPARkISP1()
	: context_(kMaxFrameContexts)
{
	context_.frameContexts.setInitCallback(
		[this](IPAFrameContext &fc, const ControlList &c) {
			this->queueRequest(fc, c);
		});
}

std::string IPARkISP1::logPrefix() const
{
	return "rkisp1";
}

int IPARkISP1::init(const IPASettings &settings, unsigned int hwRevision,
		    uint32_t supportedBlocks,
		    const IPACameraSensorInfo &sensorInfo,
		    const ControlInfoMap &sensorControls,
		    ControlInfoMap *ipaControls)
{
	/* \todo Add support for other revisions */
	switch (hwRevision) {
	case RKISP1_V10:
		context_.hw = ipaHwSettingsV10;
		break;
	case RKISP1_V_IMX8MP:
		context_.hw = ipaHwSettingsIMX8MP;
		break;
	case RKISP1_V12:
		context_.hw = ipaHwSettingsV12;
		break;
	default:
		LOG(IPARkISP1, Error)
			<< "Hardware revision " << hwRevision
			<< " is currently not supported";
		return -ENODEV;
	}
	context_.hw.supportedBlocks = supportedBlocks;

	LOG(IPARkISP1, Debug) << "Hardware revision is " << hwRevision;

	context_.sensorInfo = sensorInfo;
	context_.sensorControls = sensorControls;

	context_.camHelper = CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!context_.camHelper) {
		LOG(IPARkISP1, Error)
			<< "Failed to create camera sensor helper for "
			<< settings.sensorModel;
		return -ENODEV;
	}

	/* Load the tuning data file. */
	File file(settings.configurationFile);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		int ret = file.error();
		LOG(IPARkISP1, Error)
			<< "Failed to open configuration file "
			<< settings.configurationFile << ": " << strerror(-ret);
		return ret;
	}

	std::unique_ptr<ValueNode> data = YamlParser::parse(file);
	if (!data)
		return -EINVAL;

	unsigned int version = (*data)["version"].get<uint32_t>(0);
	if (version != 1) {
		LOG(IPARkISP1, Error)
			<< "Invalid tuning file version " << version;
		return -EINVAL;
	}

	if (!data->contains("algorithms")) {
		LOG(IPARkISP1, Error)
			<< "Tuning file doesn't contain any algorithm";
		return -EINVAL;
	}

	int ret = createAlgorithms(context_, (*data)["algorithms"]);
	if (ret)
		return ret;

	/* Initialize controls. */
	updateControls(ipaControls);

	return 0;
}

void IPARkISP1::start(const ControlList &controls, const uint32_t paramBufferId,
		      StartResult *result)
{
	IPAFrameContext *frameContext = context_.frameContexts.getOrInitContext(0, controls);
	ASSERT(frameContext);
	initializeParams_ = true;
	lastParamsComputed_ = 0;

	if (paramBufferId != 0)
		result->paramBufferBytesUsed = computeParamsInternal(*frameContext,
								     paramBufferId);
	else
		result->paramBufferBytesUsed = 0;

	result->controls = getSensorControls(*frameContext);
	result->code = 0;
}

void IPARkISP1::stop()
{
	context_.frameContexts.clear();
}

int IPARkISP1::configure(const IPAConfigInfo &ipaConfig,
			 const std::map<uint32_t, IPAStream> &streamConfig,
			 ControlInfoMap *ipaControls)
{
	context_.sensorInfo = ipaConfig.sensorInfo;
	context_.sensorControls = ipaConfig.sensorControls;

	/* Clear the IPA context before the streaming session. */
	context_.configuration = {};
	context_.activeState = {};
	context_.frameContexts.clear();

	context_.configuration.paramFormat = ipaConfig.paramFormat;

	context_.configuration.sensor.size = context_.sensorInfo.outputSize;

	context_.configuration.raw = std::any_of(streamConfig.begin(), streamConfig.end(),
		[](auto &cfg) -> bool {
			PixelFormat pixelFormat{ cfg.second.pixelFormat };
			const PixelFormatInfo &format = PixelFormatInfo::info(pixelFormat);
			return format.colourEncoding == PixelFormatInfo::ColourEncodingRAW;
		});

	for (const auto &a : algorithms()) {
		Algorithm *algo = static_cast<Algorithm *>(a.get());

		/* Disable algorithms that don't support raw formats. */
		algo->disabled_ = context_.configuration.raw && !algo->supportsRaw_;
		if (algo->disabled_)
			continue;

		int ret = algo->configure(context_, context_.sensorInfo);
		if (ret)
			return ret;
	}

	updateControls(ipaControls);

	return 0;
}

void IPARkISP1::mapBuffers(const std::vector<IPABuffer> &buffers)
{
	for (const IPABuffer &buffer : buffers) {
		/* A buffer id of 0 is considered invalid */
		ASSERT(buffer.id != 0);

		auto elem = buffers_.emplace(std::piecewise_construct,
					     std::forward_as_tuple(buffer.id),
					     std::forward_as_tuple(buffer.planes));
		const FrameBuffer &fb = elem.first->second;

		MappedFrameBuffer mappedBuffer(&fb, MappedFrameBuffer::MapFlag::ReadWrite);
		if (!mappedBuffer.isValid()) {
			LOG(IPARkISP1, Fatal) << "Failed to mmap buffer: "
					      << strerror(mappedBuffer.error());
		}

		mappedBuffers_.emplace(buffer.id, std::move(mappedBuffer));
	}
}

void IPARkISP1::unmapBuffers(const std::vector<unsigned int> &ids)
{
	for (unsigned int id : ids) {
		const auto fb = buffers_.find(id);
		if (fb == buffers_.end())
			continue;

		mappedBuffers_.erase(id);
		buffers_.erase(id);
	}
}

void IPARkISP1::queueRequest(const uint32_t frame, const ControlList &controls)
{
	context_.debugMetadata.enableByControl(controls);
	context_.frameContexts.getOrInitContext(frame, controls);
}

void IPARkISP1::queueRequest(IPAFrameContext &frameContext,
			     const ControlList &controls)
{
	for (const auto &a : algorithms()) {
		Algorithm *algo = static_cast<Algorithm *>(a.get());
		if (algo->disabled_)
			continue;
		algo->queueRequest(context_, frameContext.frame(), frameContext, controls);
	}
}

uint32_t IPARkISP1::computeParamsInternal(IPAFrameContext &frameContext, const uint32_t bufferId)
{
	RkISP1Params params(context_.configuration.paramFormat,
			    mappedBuffers_.at(bufferId).planes()[0]);

	unsigned int frame = frameContext.frame();

	/*
	 * In the corner case that the previous params buffer was not computed
	 * (due to resynchronization), there is a risk that a change was missed
	 * and not sent to the kernel. This can have quite negative side
	 * effects, if e.g. a lsc table was not written. To mitigate that, run
	 * over all missed frames and apply them in turn or do a full
	 * reinitialization if too many frames were missed.
	 */
	while (!initializeParams_ && lastParamsComputed_ + 1 < frame) {
		lastParamsComputed_++;
		IPAFrameContext *fc = context_.frameContexts.getOrInitContext(lastParamsComputed_);
		if (!fc || frame - lastParamsComputed_ > 3) {
			LOG(IPARkISP1, Warning)
				<< "Collect missed params for frame: "
				<< frame << " with full reinitialization";
			initializeParams_ = true;
			break;
		}

		LOG(IPARkISP1, Warning) << "Collect missed params for frame: "
					<< lastParamsComputed_;
		for (const auto &algo : algorithms())
			algo->prepare(context_, lastParamsComputed_, *fc,
				      &params, false);
	}

	for (const auto &algo : algorithms())
		algo->prepare(context_, frame, frameContext,
			      &params, initializeParams_);

	lastParamsComputed_ = std::max(frame, lastParamsComputed_);
	initializeParams_ = false;

	return params.bytesused();
}

void IPARkISP1::computeParams(const uint32_t frame, const uint32_t bufferId)
{
	IPAFrameContext *frameContext = context_.frameContexts.getOrInitContext(frame);

	if (!frameContext) {
		LOG(IPARkISP1, Error) << "Failed to compute params for frame: "
				      << frame;
		initializeParams_ = true;
		if (bufferId != 0)
			paramsComputed.emit(frame, bufferId, 0);
		return;
	}

	if (bufferId != 0) {
		uint32_t size = computeParamsInternal(*frameContext, bufferId);
		paramsComputed.emit(frame, bufferId, size);
	}

	ControlList ctrls = getSensorControls(*frameContext);
	setSensorControls.emit(frame, ctrls);
}

void IPARkISP1::processStats(const uint32_t frame, const uint32_t bufferId,
			     const ControlList &sensorControls)
{
	IPAFrameContext *frameContext = context_.frameContexts.getOrInitContext(frame);
	ControlList metadata(controls::controls);

	if (!frameContext) {
		LOG(IPARkISP1, Error) << "Failed to process stats for frame: "
				      << frame;
		metadataReady.emit(frame, bufferId, metadata);
		return;
	}

	if (frame > lastParamsComputed_) {
		LOG(IPARkISP1, Debug) << "Process stats on frame " << frame
				      << " without prior compute params";
	}

	/*
	 * In raw capture mode, the ISP is bypassed and no statistics buffer is
	 * provided.
	 */
	const rkisp1_stat_buffer *stats = nullptr;
	if (bufferId != 0)
		stats = reinterpret_cast<rkisp1_stat_buffer *>(
			mappedBuffers_.at(bufferId).planes()[0].data());

	std::tie(frameContext->sensor.exposure, frameContext->sensor.gain) =
		agc::extractControls(sensorControls, context_.camHelper.get());

	for (const auto &a : algorithms()) {
		Algorithm *algo = static_cast<Algorithm *>(a.get());
		if (algo->disabled_)
			continue;
		algo->process(context_, frame, *frameContext, stats, metadata);
	}

	context_.debugMetadata.moveEntries(metadata);
	metadataReady.emit(frame, bufferId, metadata);
}

void IPARkISP1::updateControls(ControlInfoMap *ipaControls)
{
	ControlInfoMap::Map ctrlMap = rkisp1Controls;

	ctrlMap.insert(context_.ctrlMap.begin(), context_.ctrlMap.end());
	*ipaControls = ControlInfoMap(std::move(ctrlMap), controls::controls);
}

ControlList IPARkISP1::getSensorControls(const IPAFrameContext &frameContext)
{
	uint32_t exposure = frameContext.agc.exposure;
	uint32_t vblank = frameContext.agc.vblank;

	LOG(IPARkISP1, Debug)
		<< "Controls for frame " << frameContext.frame()
		<< ": exposure " << exposure
		<< ", gain " << frameContext.agc.gain
		<< ", vblank " << vblank;

	ControlList ctrls(context_.sensorControls);
	agc::prepareControls(ctrls, context_.camHelper.get(), frameContext.agc);
	return ctrls;
}

} /* namespace ipa::rkisp1 */

/*
 * External IPA module interface
 */

extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	1,
	"rkisp1",
};

IPAInterface *ipaCreate()
{
	return new ipa::rkisp1::IPARkISP1();
}
}

} /* namespace libcamera */
