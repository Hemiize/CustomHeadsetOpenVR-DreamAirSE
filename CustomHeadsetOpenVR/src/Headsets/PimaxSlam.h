// Modified by hemiize, December 2026. What changed and why is in README.md.
#pragma once
#include "BaseHeadset.h"
#include "../Helpers/PimaxCommon.h"
#include <atomic>
#include <chrono>
#include <thread>

class PimaxSlamDriver : public BaseHeadsetShim, public PimaxCommon {
public:
	PimaxSlamDriver();
	virtual bool IsDesiredHeadset(std::string model, vr::PropertyContainerHandle_t container) override;

	virtual Config::BaseHeadsetConfig& GetConfig() override;
	virtual Config::BaseHeadsetConfig& GetConfigOld() override;

	virtual void PosTrackedDeviceGetComponent(const char*& pchComponentNameAndVersion, void*& returnComponent) override;
	virtual void PosTrackedDeviceActivate(uint32_t& unObjectId, vr::EVRInitError& returnValue) override;
	virtual void SubDeactivate() override;
	virtual void RunFrame() override;
	virtual void RunPvrBackground() override;
	virtual void HandleEvent(const vr::VREvent_t& event) override;

	void StartPvrTracking();
	void StopPvrTracking();

private:
	void PvrTrackingThread();
	void PvrInputThread();

	std::thread pvrTrackingThread;
	std::thread pvrInputThread;
	std::atomic<bool> pvrTrackingRunning;

	// only used by RunPvrBackground()
	std::chrono::steady_clock::time_point nextConfigWrite = {};
	std::chrono::steady_clock::time_point nextControllerCheck = {};
	std::chrono::steady_clock::time_point nextButtonRefresh = {};
	bool sentSystemClick = false;
	bool sentDoubleTap = false;
};
