/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS Image Processing Algorithm module
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * Based on the Software ISP IPA which is:
 * Copyright (C) 2023, Linaro Ltd
 */

#include <chrono>
#include <stdint.h>
#include <sys/mman.h>

#include <linux/v4l2-controls.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>
#include <libcamera/base/shared_fd.h>

#include <libcamera/control_ids.h>
#include <libcamera/controls.h>

#include <libcamera/ipa/camss_ipa_interface.h>
#include <libcamera/ipa/ipa_interface.h>
#include <libcamera/ipa/ipa_module_info.h>

#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/software_isp/swisp_stats.h"
#include "libcamera/internal/yaml_parser.h"

#include "algorithms/adjust.h"
#include "libipa/agc.h"
#include "libipa/camera_sensor_helper.h"

#include "module.h"

namespace libcamera {
LOG_DEFINE_CATEGORY(IPACamss)

using namespace std::literals::chrono_literals;

namespace ipa::camss {

/* Maximum number of frame contexts to be held */
static constexpr uint32_t kMaxFrameContexts = 16;

class IPACamss : public ipa::camss::IPACamssInterface, public Module
{
public:
	IPACamss()
		: context_(kMaxFrameContexts)
	{
	}

	~IPACamss();

	int init(const IPASettings &settings,
		 const SharedFD &fdStats,
		 const IPACameraSensorInfo &sensorInfo,
		 const ControlInfoMap &sensorControls,
		 ControlInfoMap *ipaControls) override;
	int configure(const IPAConfigInfo &configInfo,
		      ControlInfoMap *ipaControls) override;

	void mapBuffers(const std::vector<IPABuffer> &buffers) override;
	void unmapBuffers(const std::vector<unsigned int> &ids) override;

	int start() override;
	void stop() override;

	void queueRequest(const uint32_t frame, const ControlList &controls) override;
	void computeParams(const uint32_t frame, const uint32_t bufferId) override;
	void processStats(const uint32_t frame, const uint32_t bufferId,
			  const ControlList &sensorControls) override;

protected:
	std::string logPrefix() const override;

private:
	void updateExposure(double exposureMSV);

	SwIspStats *stats_;
	std::map<unsigned int, MappedFrameBuffer> buffers_;

	/* Local parameter storage */
	struct IPAContext context_;
};

IPACamss::~IPACamss()
{
	if (stats_)
		munmap(stats_, sizeof(SwIspStats));
}

int IPACamss::init(const IPASettings &settings,
		   const SharedFD &fdStats,
		   const IPACameraSensorInfo &sensorInfo,
		   const ControlInfoMap &sensorControls,
		   ControlInfoMap *ipaControls)
{
	context_.camHelper = CameraSensorHelperFactoryBase::create(settings.sensorModel);
	if (!context_.camHelper) {
		LOG(IPACamss, Warning)
			<< "Failed to create camera sensor helper for "
			<< settings.sensorModel;
	}

	context_.sensorInfo = sensorInfo;
	context_.sensorControls = sensorControls;

	/* Load the tuning data file */
	File file(settings.configurationFile);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		int ret = file.error();
		LOG(IPACamss, Error)
			<< "Failed to open configuration file "
			<< settings.configurationFile << ": " << strerror(-ret);
		return ret;
	}

	std::unique_ptr<ValueNode> data = YamlParser::parse(file);
	if (!data)
		return -EINVAL;

	/* \todo Use the IPA configuration file for real. */
	unsigned int version = (*data)["version"].get<uint32_t>(0);
	LOG(IPACamss, Debug) << "Tuning file version " << version;

	if (!data->contains("algorithms")) {
		LOG(IPACamss, Error) << "Tuning file doesn't contain algorithms";
		return -EINVAL;
	}

	int ret = createAlgorithms(context_, (*data)["algorithms"]);
	if (ret)
		return ret;

	if (!fdStats.isValid()) {
		LOG(IPACamss, Error) << "Invalid Statistics handle";
		return -ENODEV;
	}

	{
		void *mem = mmap(nullptr, sizeof(SwIspStats), PROT_READ,
				 MAP_SHARED, fdStats.get(), 0);
		if (mem == MAP_FAILED) {
			LOG(IPACamss, Error) << "Unable to map Statistics";
			return -errno;
		}

		stats_ = static_cast<SwIspStats *>(mem);
	}

	ControlInfoMap::Map ctrlMap = context_.ctrlMap;
	*ipaControls = ControlInfoMap(std::move(ctrlMap), controls::controls);

	return 0;
}

int IPACamss::configure(const IPAConfigInfo &configInfo, ControlInfoMap *ipaControls)
{
	context_.sensorControls = configInfo.sensorControls;

	/* Clear the IPA context before the streaming session. */
	context_.configuration = {};
	context_.activeState = {};
	context_.frameContexts.clear();

	for (const auto &algo : algorithms()) {
		int ret = algo->configure(context_, configInfo);
		if (ret)
			return ret;
	}

	*ipaControls = { ControlInfoMap::Map(context_.ctrlMap), controls::controls };

	return 0;
}

/**
 * \brief Map the parameters and stats buffers allocated in the pipeline handler
 * \param[in] buffers The buffers to map
 */
void IPACamss::mapBuffers(const std::vector<IPABuffer> &buffers)
{
	for (const IPABuffer &buffer : buffers) {
		const FrameBuffer fb(buffer.planes);
		buffers_.emplace(buffer.id,
				 MappedFrameBuffer(&fb, MappedFrameBuffer::MapFlag::ReadWrite));
	}
}

/**
 * \brief Unmap the parameters and stats buffers
 * \param[in] ids The IDs of the buffers to unmap
 */
void IPACamss::unmapBuffers(const std::vector<unsigned int> &ids)
{
	for (unsigned int id : ids) {
		auto it = buffers_.find(id);
		if (it == buffers_.end())
			continue;

		buffers_.erase(it);
	}
}

int IPACamss::start()
{
	return 0;
}

void IPACamss::stop()
{
	context_.frameContexts.clear();
}

void IPACamss::queueRequest(const uint32_t frame, const ControlList &controls)
{
	IPAFrameContext &frameContext = context_.frameContexts.alloc(frame);

	for (const auto &algo : algorithms())
		algo->queueRequest(context_, frame, frameContext, controls);
}

/**
 * \brief Fill and return a buffer with ISP processing parameters for a frame
 * \param[in] frame The frame number
 * \param[in] bufferId ID of the parameter buffer to fill
 *
 * Algorithms are expected to fill the given parameter buffer based on the most
 * recent statistics processing done by processStats().
 */
void IPACamss::computeParams(const uint32_t frame, const uint32_t bufferId)
{
	context_.activeState.combinedMatrix = Matrix<float, 3, 3>::identity();

	CamssParams params(buffers_.at(bufferId).planes()[0]);
	IPAFrameContext &frameContext = context_.frameContexts.get(frame);
	for (const auto &algo : algorithms())
		algo->prepare(context_, frame, frameContext, &params);

	/*
	 * a[] contains green input contributions to GBR output
	 * b[] contains blue input contributions to GBR output
	 * c[] contains red input contributions to GBR output
	 * k[] contains offset for GBR output
	 */
	auto colorCorrect = params.block<CamssBlocks::ColorCorrectV1_3>();
	colorCorrect.setEnabled(true);
	colorCorrect->qfactor = 1; /* Select 12sQ8 format for matrix values */
	colorCorrect->a[0] = std::clamp(context_.activeState.combinedMatrix[1][1], -8.0f, 7.9f) * 256;
	colorCorrect->a[1] = std::clamp(context_.activeState.combinedMatrix[2][1], -8.0f, 7.9f) * 256;
	colorCorrect->a[2] = std::clamp(context_.activeState.combinedMatrix[0][1], -8.0f, 7.9f) * 256;
	colorCorrect->b[0] = std::clamp(context_.activeState.combinedMatrix[1][2], -8.0f, 7.9f) * 256;
	colorCorrect->b[1] = std::clamp(context_.activeState.combinedMatrix[2][2], -8.0f, 7.9f) * 256;
	colorCorrect->b[2] = std::clamp(context_.activeState.combinedMatrix[0][2], -8.0f, 7.9f) * 256;
	colorCorrect->c[0] = std::clamp(context_.activeState.combinedMatrix[1][0], -8.0f, 7.9f) * 256;
	colorCorrect->c[1] = std::clamp(context_.activeState.combinedMatrix[2][0], -8.0f, 7.9f) * 256;
	colorCorrect->c[2] = std::clamp(context_.activeState.combinedMatrix[0][0], -8.0f, 7.9f) * 256;
	colorCorrect->k[0] = 0;
	colorCorrect->k[1] = 0;
	colorCorrect->k[2] = 0;

	paramsComputed.emit(frame, params.bytesused());

	LOG(IPACamss, Debug) << "computed params for frame " << frame
			     << " next frame exposure "
			     << utils::Duration(frameContext.agc.exposure *
						context_.configuration.agc.lineDuration)
			     << " analogue-gain " << frameContext.agc.gain
			     << " vblank " << frameContext.agc.vblank;

	ControlList ctrls(context_.sensorControls);
	agc::prepareControls(ctrls, context_.camHelper.get(), frameContext.agc);
	setSensorControls.emit(ctrls);
}

/**
 * \brief Process statistics provided by the pipeline-handler
 * \param[in] frame The frame number
 * \param[in] bufferId ID of the statistics buffer
 * \param[in] sensorControls Sensor control values during capture of the frame
 *
 * Process statistics for the given frame. Stats are passed to each algorithm
 * module to run their calculations and update their state accordingly.
 */
void IPACamss::processStats(const uint32_t frame,
			    [[maybe_unused]] const uint32_t bufferId,
			    const ControlList &sensorControls)
{
	IPAFrameContext &frameContext = context_.frameContexts.get(frame);

	std::tie(frameContext.sensor.exposure, frameContext.sensor.gain) =
		agc::extractControls(sensorControls, context_.camHelper.get());

	LOG(IPACamss, Debug) << "processing stats for frame " << frame
			     << " with exposure "
			     << utils::Duration(frameContext.sensor.exposure *
						context_.configuration.agc.lineDuration)
			     << " gain " << frameContext.sensor.gain;

	ControlList metadata(controls::controls);
	for (const auto &algo : algorithms())
		algo->process(context_, frame, frameContext, stats_, metadata);
	metadataReady.emit(frame, metadata);
}

std::string IPACamss::logPrefix() const
{
	return "IPACamss";
}

} /* namespace ipa::camss */

/*
 * External IPA module interface
 */
extern "C" {
const struct IPAModuleInfo ipaModuleInfo = {
	IPA_MODULE_API_VERSION,
	0,
	"camss",
};

IPAInterface *ipaCreate()
{
	return new ipa::camss::IPACamss();
}

} /* extern "C" */

} /* namespace libcamera */
