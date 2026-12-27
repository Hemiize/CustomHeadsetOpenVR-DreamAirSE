// Modified by hemiize, December 2026. What changed and why is in README.md.
#include "PimaxSlam.h"

#ifdef PVR_EXISTS

#include "../Helpers/EyeTrackingOutput.h"
#include "../Helpers/PimaxCamera.h"
#include "../Helpers/PimaxHandTracking.h"
#include "../Helpers/MiscHelper.h"
#include "../Helpers/PoseFilter.h"
#include "../Helpers/PoseJumpSmoother.h"
#include "../Helpers/PoseNudgeSmoother.h"
#include "../Helpers/PoseOrigin.h"
#include "../Helpers/PosePause.h"
#include "../Helpers/PoseReachLimit.h"
#include "../Helpers/PoseTurnRate.h"
#include "../Helpers/PoseVelocity.h"
#include "../Helpers/PoseVelocityOffset.h"
#include "../Helpers/vr_blockqueue.h"

#include <DirectXMath.h>
#include <algorithm>
#include <filesystem>
#include <memory>
#include <optional>
#include "nlohmann/json.hpp"
#include <PVR_Math.h>
#include <shared_mutex>

// Matches driver_aapvr.
static constexpr uint64_t k_UniverseId = 30;

// Copies of the settings for the tracking thread, which must not read the config while it is being reloaded.
static std::atomic<bool> s_usePimaxVelocity = false;
static std::atomic<bool> s_smoothControllerJumps = true;
static std::atomic<double> s_controllerSmoothing = 1;
static std::atomic<bool> s_recenterPlayspace = true;

// Outlives the tracking thread, which starts anew with every session. Only used by that thread.
static PoseOrigin s_origin;

// Fills in the velocities of a pose. velocityOffset is optional.
static void SetPoseVelocity(vr::DriverPose_t& pose, const pvrPoseStatef& state, double pvrNow, PoseVelocity& poseVelocity,
	PoseTurnRate& turnRate, PoseVelocityOffset* velocityOffset = nullptr, float (*correctedVelocity)[3] = nullptr) {
	const bool usePimaxVelocity = s_usePimaxVelocity;
	const float orientation[4] = {
		state.ThePose.Orientation.x, state.ThePose.Orientation.y, state.ThePose.Orientation.z, state.ThePose.Orientation.w };
	const float reportedTurn[3] = { state.AngularVelocity.x, state.AngularVelocity.y, state.AngularVelocity.z };
	turnRate.Update(state.TimeInSeconds, orientation, reportedTurn);
	for (int i = 0; i < 3; i++) {
		pose.vecAngularVelocity[i] = usePimaxVelocity ? reportedTurn[i] : turnRate.velocity[i];
	}

	const float position[3] = { state.ThePose.Position.x, state.ThePose.Position.y, state.ThePose.Position.z };
	const float reported[3] = { state.LinearVelocity.x, state.LinearVelocity.y, state.LinearVelocity.z };
	float corrected[3] = { reported[0], reported[1], reported[2] };
	if (velocityOffset) {
		velocityOffset->Update(state.TimeInSeconds, position, orientation, turnRate.current, corrected);
	}
	if (correctedVelocity) {
		std::copy_n(corrected, 3, *correctedVelocity);
	}
	// Also follow a position that is only a guess, so that the correction is noticed once it is tracked again.
	poseVelocity.Update(state.TimeInSeconds, pvrNow, position, corrected);
	for (int i = 0; i < 3; i++) {
		pose.vecVelocity[i] = usePimaxVelocity ? reported[i] : poseVelocity.prediction[i];
	}
}

// Turns the orientation by a rotation vector in room axes.
static void TurnPose(vr::DriverPose_t& pose, const double (&turn)[3], double share) {
	const double x = turn[0] * share / 2, y = turn[1] * share / 2, z = turn[2] * share / 2;
	const double half = std::sqrt(x * x + y * y + z * z), scale = half > 1e-9 ? std::sin(half) / half : 1, w = std::cos(half);
	const vr::HmdQuaternion_t q = pose.qRotation, t = { w, x * scale, y * scale, z * scale };
	pose.qRotation.w = t.w * q.w - t.x * q.x - t.y * q.y - t.z * q.z;
	pose.qRotation.x = t.w * q.x + t.x * q.w + t.y * q.z - t.z * q.y;
	pose.qRotation.y = t.w * q.y - t.x * q.z + t.y * q.w + t.z * q.x;
	pose.qRotation.z = t.w * q.z + t.x * q.y - t.y * q.x + t.z * q.w;
}

// Call after the velocities have been updated for the same state. velocity is the one that belongs to the position.
static void FilterHead(vr::DriverPose_t& pose, const pvrPoseStatef& state, const float (&velocity)[3], const PoseVelocity& poseVelocity,
	const PoseTurnRate& turnRate, HeadFilter& filter) {
	if (s_usePimaxVelocity) {
		filter.Reset();
		return;
	}
	HeadFilter::Input input = {};
	input.time = state.TimeInSeconds;
	const vr::HmdQuaternion_t& q = pose.qRotation;
	const double length = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
	if (!(length > 0.5)) {
		filter.Reset();
		return;
	}
	const double orientation[4] = { q.x / length, q.y / length, q.z / length, q.w / length };
	std::copy_n(orientation, 4, input.orientation);
	for (int i = 0; i < 3; i++) {
		input.position[i] = pose.vecPosition[i];
		input.velocity[i] = velocity[i];
		input.turnRate[i] = turnRate.current[i];
	}
	const bool isTracked = (state.StatusFlags & pvrStatus_PositionTracked) != 0;
	filter.Update(input, isTracked && poseVelocity.ReportsVelocity(), isTracked && turnRate.sensorShare == 1);
	const double share = filter.share, turnShare = filter.turnShare;
	for (int i = 0; i < 3; i++) {
		pose.vecPosition[i] += filter.offset[i] * share;
		pose.vecVelocity[i] += (filter.velocity[i] - pose.vecVelocity[i]) * share;
		pose.vecAngularVelocity[i] += (filter.turnRate[i] - pose.vecAngularVelocity[i]) * turnShare;
	}
	TurnPose(pose, filter.turnOffset, turnShare);
}

// A driver for Pimax Crystal controllers.
class PimaxCrystalControllerDriver : public vr::ITrackedDeviceServerDriver {
public:
	PimaxCrystalControllerDriver(vr::ETrackedControllerRole role) :
		role(role), poseVelocity(Name(role)), turnRate(Name(role)), jumpSmoother(Name(role)), reachLimit(Name(role)) {
	}

	vr::EVRInitError Activate(uint32_t unObjectId) override {
		resendBattery = true;
		deviceIndex = unObjectId;

		const bool isLeft = role == vr::TrackedControllerRole_LeftHand;

		const vr::PropertyContainerHandle_t container =
			vr::VRProperties()->TrackedDeviceToPropertyContainer(deviceIndex);

		vr::VRProperties()->SetInt32Property(container, vr::Prop_ControllerRoleHint_Int32, role);

		// Purely emulate an Oculus Touch controller for compatibility.
		vr::VRProperties()->SetStringProperty(container, vr::Prop_TrackingSystemName_String, "oculus");
		vr::VRProperties()->SetStringProperty(container, vr::Prop_ManufacturerName_String, "Oculus");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_ModelNumber_String, isLeft ? "Oculus Quest2 (Left Controller)" : "Oculus Quest2 (Right Controller)");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_InputProfilePath_String, "{oculus}/input/touch_profile.json");
		vr::VRProperties()->SetStringProperty(container, vr::Prop_ControllerType_String, "oculus_touch");
		if(k_UniverseId){
			vr::VRProperties()->SetUint64Property(container, vr::Prop_CurrentUniverseId_Uint64, k_UniverseId);
		}

		{
			using json = nlohmann::json;
			using namespace DirectX;

			std::filesystem::path renderModelPath = "{aapvr}/rendermodels/";
			std::string renderModel = isLeft ? "crystal_controller_left" : "crystal_controller_right";
			renderModelPath /= renderModel;

			vr::VRProperties()->SetStringProperty(
				container, vr::Prop_RenderModelName_String, renderModelPath.string().c_str());

			XMMATRIX originToGrip = XMMatrixIdentity();

			// SteamVR expects the pose at the origin of the render model.
			// Retrieve the tip transform from the rendermodel, and reverse it.
			const uint32_t length = vr::VRResources()->LoadSharedResource(
				(renderModelPath / (renderModel + ".json")).string().c_str(), nullptr, 0);
			std::string content;
			content.resize(length);
			vr::VRResources()->LoadSharedResource(
				(renderModelPath / (renderModel + ".json")).string().c_str(), content.data(), length);
			try {
				const auto modelJson = json::parse(content.cbegin(), content.cend(), nullptr, true, true);
				const auto componentLocal = modelJson["components"]["tip"]["component_local"];
				const auto orientation = componentLocal["rotate_xyz"].get<std::vector<float>>();
				const auto origin = componentLocal["origin"].get<std::vector<float>>();

				XMMATRIX poseOffset = XMMatrixRotationRollPitchYaw(
					orientation[0] * 3.1415926f / 180,
					orientation[1] * 3.1415926f / 180,
					orientation[2] * 3.1415926f / 180);
				poseOffset.r[3] = XMVectorSet(origin[0], origin[1], origin[2], 1.f);
				poseOffset = XMMatrixInverse(nullptr, poseOffset);
				XMVECTOR scale;
				XMMatrixDecompose(&scale, &modelRotation, &modelPosition, poseOffset);
			}
			catch (std::exception& exc) {
				DriverLog("Error parsing render model %s: %s", renderModel.c_str(), exc.what());
			}
		}

		// Setup the icons.
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceOff_String, "{aapvr}/icons/crystal_controller_status_off.png");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceSearching_String, "{aapvr}/icons/crystal_controller_status_searching.gif");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceSearchingAlert_String, "{aapvr}/icons/crystal_controller_status_searching_alert.gif");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceReady_String, "{aapvr}/icons/crystal_controller_status_ready.png");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceReadyAlert_String, "{aapvr}/icons/crystal_controller_status_ready_alert.png");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceNotReady_String, "{aapvr}/icons/crystal_controller_status_error.png");
		vr::VRProperties()->SetStringProperty(
			container, vr::Prop_NamedIconPathDeviceAlertLow_String, "{aapvr}/icons/crystal_controller_status_ready_low.png");

		// Create the input components.
		vr::VRDriverInput()->CreateScalarComponent(container,
			"/input/trigger/value",
			&components[ComponentTrigger],
			vr::VRScalarType_Absolute,
			vr::VRScalarUnits_NormalizedOneSided);
		vr::VRProperties()->SetInt32Property(
			container, vr::Prop_Axis1Type_Int32, vr::EVRControllerAxisType::k_eControllerAxis_Trigger);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/trigger/click", &components[ComponentTriggerClick]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/trigger/touch", &components[ComponentTriggerTouch]);
		vr::VRDriverInput()->CreateScalarComponent(container,
			"/input/grip/value",
			&components[ComponentGrip],
			vr::VRScalarType_Absolute,
			vr::VRScalarUnits_NormalizedOneSided);
		vr::VRProperties()->SetInt32Property(
			container, vr::Prop_Axis3Type_Int32, vr::EVRControllerAxisType::k_eControllerAxis_Trigger);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/grip/click", &components[ComponentGripClick]);

		vr::VRDriverInput()->CreateScalarComponent(container,
			"/input/joystick/x",
			&components[ComponentThumbstickX],
			vr::VRScalarType_Absolute,
			vr::VRScalarUnits_NormalizedTwoSided);
		vr::VRDriverInput()->CreateScalarComponent(container,
			"/input/joystick/y",
			&components[ComponentThumbstickY],
			vr::VRScalarType_Absolute,
			vr::VRScalarUnits_NormalizedTwoSided);
		vr::VRProperties()->SetInt32Property(
			container, vr::Prop_Axis2Type_Int32, vr::EVRControllerAxisType::k_eControllerAxis_Joystick);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/joystick/click", &components[ComponentThumbstickClick]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/joystick/touch", &components[ComponentThumbstickTouch]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/thumbrest/touch", &components[ComponentThumbrestTouch]);

		// The input profile does not support the system button on the right hand, however it still appears to work
		// in SteamVR to invoke the dashboard. It's a happy accident.
		vr::VRDriverInput()->CreateBooleanComponent(
			container, "/input/system/click", &components[ComponentMenu]);

		vr::VRDriverInput()->CreateBooleanComponent(
			container, isLeft ? "/input/y/click" : "/input/b/click", &components[ComponentButton1]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, isLeft ? "/input/y/touch" : "/input/b/touch", &components[ComponentButton1Touch]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, isLeft ? "/input/x/click" : "/input/a/click", &components[ComponentButton2]);
		vr::VRDriverInput()->CreateBooleanComponent(
			container, isLeft ? "/input/x/touch" : "/input/a/touch", &components[ComponentButton2Touch]);

		vr::VRInputComponentHandle_t componentHaptics;
		vr::VRDriverInput()->CreateHapticComponent(container, "/output/haptic", &componentHaptics);

		// The components exist only now. The input thread may already have sent something to the missing ones.
		resendInputs = true;
		return vr::VRInitError_None;
	}

	void Deactivate() override {
		deviceIndex = vr::k_unTrackedDeviceIndexInvalid;
	}

	void EnterStandby() override {
	}

	void* GetComponent(const char* pchComponentNameAndVersion) override {
		return nullptr;
	}

	vr::DriverPose_t GetPose() override {
		// This method is not used by SteamVR.
		return {};
	}

	void DebugRequest(const char* pchRequest, char* pchResponseBuffer, uint32_t unResponseBufferSize) override {
		if (unResponseBufferSize >= 1) {
			pchResponseBuffer[0] = 0;
		}
	}

	void BroadcastHapticEvent(const vr::VREvent_HapticVibration_t& data) {
		if (deviceIndex != vr::k_unTrackedDeviceIndexInvalid) {
			const vr::PropertyContainerHandle_t container =
				vr::VRProperties()->TrackedDeviceToPropertyContainer(deviceIndex);

			// Only pick the events applicable to us.
			if (container == data.containerHandle) {
				shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
				pvr_triggerHapticPulse(PimaxCommon::GetPvrSession(),
					role == vr::TrackedControllerRole_LeftHand ? pvrTrackedDevice_LeftController : pvrTrackedDevice_RightController,
					data.fAmplitude,
					data.fDurationSeconds > 0.02f ? data.fDurationSeconds : 0.02f,
					data.fFrequency);
			}
		}
	}

	// pvrNow must be read together with the state. Afterwards the connection may be gone and the clock with it.
	void UpdateInputState(const pvrInputState& inputState, double pvrNow) {
		const auto side = role == vr::TrackedControllerRole_LeftHand ? 0 : 1;

		if (deviceIndex != vr::k_unTrackedDeviceIndexInvalid) {
			const auto timeOffset = inputState.TimeInSeconds - pvrNow;

			// Most inputs are the same nearly every time, so only pass on changes. Send everything once a second in case
			// SteamVR missed one.
			const auto now = std::chrono::steady_clock::now();
			const bool sendAll = resendInputs.exchange(false) || now >= nextInputRefresh;
			if (sendAll) {
				nextInputRefresh = now + std::chrono::seconds(1);
			}
			const auto updateScalar = [&](Components component, float value) {
				if (sendAll || sentInputs[component] != value) {
					sentInputs[component] = value;
					vr::VRDriverInput()->UpdateScalarComponent(components[component], value, timeOffset);
				}
			};
			const auto updateBoolean = [&](Components component, bool value) {
				if (sendAll || sentInputs[component] != (value ? 1.f : 0.f)) {
					sentInputs[component] = value ? 1.f : 0.f;
					vr::VRDriverInput()->UpdateBooleanComponent(components[component], value, timeOffset);
				}
			};

			// Update the state of each input component.
			updateScalar(ComponentTrigger, inputState.Trigger[side]);
			updateBoolean(ComponentTriggerClick, inputState.HandButtons[side] & pvrButton_Trigger);
			updateBoolean(ComponentTriggerTouch, inputState.HandTouches[side] & pvrButton_Trigger);
			updateScalar(ComponentGrip, inputState.Grip[side]);
			updateBoolean(ComponentGripClick, inputState.HandButtons[side] & pvrButton_Grip);

			updateScalar(ComponentThumbstickX, inputState.JoyStick[side].x);
			updateScalar(ComponentThumbstickY, inputState.JoyStick[side].y);
			updateBoolean(ComponentThumbstickClick, inputState.HandButtons[side] & pvrButton_JoyStick);
			updateBoolean(ComponentThumbstickTouch, inputState.HandTouches[side] & pvrButton_JoyStick);
			updateBoolean(ComponentThumbrestTouch, inputState.HandTouches[side] & pvrButton_TouchPad);

			updateBoolean(ComponentButton1, inputState.HandButtons[side] & pvrButton_B);
			updateBoolean(ComponentButton2, inputState.HandButtons[side] & pvrButton_A);
			updateBoolean(ComponentButton1Touch, inputState.HandTouches[side] & pvrButton_B);
			updateBoolean(ComponentButton2Touch, inputState.HandTouches[side] & pvrButton_A);
			updateBoolean(ComponentMenu, inputState.HandButtons[side] & pvrButton_ApplicationMenu);
		}
	}

	void UpdateBattery() {
		if (deviceIndex != vr::k_unTrackedDeviceIndexInvalid) {
			const auto now = std::chrono::steady_clock::now();
			const bool resend = resendBattery.exchange(false);
			if (!resend && now < nextBatteryRead) {
				return;
			}
			nextBatteryRead = now + std::chrono::seconds(2);
			const vr::PropertyContainerHandle_t container =
				vr::VRProperties()->TrackedDeviceToPropertyContainer(deviceIndex);
			shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
			const int batteryPercentage = pvr_getTrackedDeviceIntProperty(
				PimaxCommon::GetPvrSession(),
				role == vr::TrackedControllerRole_LeftHand ? pvrTrackedDevice_LeftController : pvrTrackedDevice_RightController,
				pvrTrackedDeviceProp_BatteryPercent_int,
				-1);
			if (batteryPercentage > 0 && (resend || batteryPercentage != sentBattery)) {
				sentBattery = batteryPercentage;
				vr::VRProperties()->SetFloatProperty(
					container, vr::Prop_DeviceBatteryPercentage_Float, batteryPercentage / 100.f);
				vr::VRProperties()->SetBoolProperty(
					container, vr::Prop_DeviceProvidesBatteryStatus_Bool, true);
			}
		}
	}

	void UpdateTrackingState(pvrPoseStatef poseState, const pvrPoseStatef& headState, double pvrNow) {
		vr::DriverPose_t pose = {};
		pose.qWorldFromDriverRotation.w = pose.qDriverFromHeadRotation.w = pose.qRotation.w = 1.0;
		if (deviceIndex != vr::k_unTrackedDeviceIndexInvalid) {
			isConnected = isPresent && (isConnected || (poseState.StatusFlags & pvrStatus_OrientationTracked));
			pose.deviceIsConnected = isConnected;
			pose.result = vr::TrackingResult_Running_OutOfRange;

			// Without a session the state is all zeros. Publishing that as a valid pose puts the controller at the origin.
			const auto& q = poseState.ThePose.Orientation;
			// For a device that is off, or without a client, the runtime reports the same fixed pose without flags or time. The
			// flags alone can't tell, because it also clears them for controllers while another application has the focus.
			const bool isPlaceholder = poseState.StatusFlags == 0 && poseState.TimeInSeconds == 0;
			const bool hasPose = !isPlaceholder && q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w > 0.5f;
			if (!hasPose) {
				poseVelocity.Reset();
				turnRate.Reset();
				jumpSmoother.Reset();
				nudgeSmoother.Reset();
				handFilter.Reset();
				reachLimit.Reset();
				posePause.Reset();
			}

			if (isConnected && hasPose) {
				CarryOn(poseState);
				pose.vecPosition[0] = poseState.ThePose.Position.x;
				pose.vecPosition[1] = poseState.ThePose.Position.y;
				pose.vecPosition[2] = poseState.ThePose.Position.z;
				pose.qRotation.x = poseState.ThePose.Orientation.x;
				pose.qRotation.y = poseState.ThePose.Orientation.y;
				pose.qRotation.z = poseState.ThePose.Orientation.z;
				pose.qRotation.w = poseState.ThePose.Orientation.w;

				SetPoseVelocity(pose, poseState, pvrNow, poseVelocity, turnRate);

				if (s_smoothControllerJumps) {
					DirectX::XMVECTOR smoothPosition = DirectX::XMVectorSet(
						poseState.ThePose.Position.x, poseState.ThePose.Position.y, poseState.ThePose.Position.z, 0);
					DirectX::XMVECTOR smoothRotation = DirectX::XMVectorSet(q.x, q.y, q.z, q.w);
					jumpSmoother.Update(pvrNow, poseState.TimeInSeconds, smoothPosition, smoothRotation, poseVelocity.jump);
					SmoothNudges(pose, poseState, pvrNow, smoothPosition, smoothRotation);
					pose.vecPosition[0] = DirectX::XMVectorGetX(smoothPosition);
					pose.vecPosition[1] = DirectX::XMVectorGetY(smoothPosition);
					pose.vecPosition[2] = DirectX::XMVectorGetZ(smoothPosition);
					pose.qRotation.x = DirectX::XMVectorGetX(smoothRotation);
					pose.qRotation.y = DirectX::XMVectorGetY(smoothRotation);
					pose.qRotation.z = DirectX::XMVectorGetZ(smoothRotation);
					pose.qRotation.w = DirectX::XMVectorGetW(smoothRotation);
					LimitReach(pose, poseState, headState, pvrNow);
				} else {
					jumpSmoother.Reset();
					nudgeSmoother.Reset();
					handFilter.Reset();
					reachLimit.Reset();
				}

				// Add the offset to align with the controller model.
				pose.vecDriverFromHeadTranslation[0] = DirectX::XMVectorGetX(modelPosition);
				pose.vecDriverFromHeadTranslation[1] = DirectX::XMVectorGetY(modelPosition);
				pose.vecDriverFromHeadTranslation[2] = DirectX::XMVectorGetZ(modelPosition);
				pose.qDriverFromHeadRotation.x = DirectX::XMVectorGetX(modelRotation);
				pose.qDriverFromHeadRotation.y = DirectX::XMVectorGetY(modelRotation);
				pose.qDriverFromHeadRotation.z = DirectX::XMVectorGetZ(modelRotation);
				pose.qDriverFromHeadRotation.w = DirectX::XMVectorGetW(modelRotation);

				pose.poseTimeOffset = poseState.TimeInSeconds - pvrNow;
				s_origin.Apply(pose);

				pose.poseIsValid = true;
				pose.result = vr::TrackingResult_Running_OK;
			}
			vr::VRServerDriverHost()->TrackedDevicePoseUpdated(deviceIndex, pose, sizeof(pose));
		}
	}

	void Disconnect() {
		vr::DriverPose_t pose = {};
		pose.qWorldFromDriverRotation.w = pose.qDriverFromHeadRotation.w = pose.qRotation.w = 1.0;
		isConnected = isPresent = false;
		poseVelocity.Reset();
		turnRate.Reset();
		jumpSmoother.Reset();
		nudgeSmoother.Reset();
		handFilter.Reset();
		reachLimit.Reset();
		posePause.Reset();
		pose.result = vr::TrackingResult_Running_OutOfRange;
		vr::VRServerDriverHost()->TrackedDevicePoseUpdated(deviceIndex, pose, sizeof(pose));
	}

	// The runtime can keep reporting the last pose of a controller that is switched off, so the pose alone can't tell.
	void SetPresent() {
		isPresent = true;
	}

private:
	// Call before the velocities are updated.
	void CarryOn(pvrPoseStatef& state) {
		if (!s_smoothControllerJumps || s_usePimaxVelocity || !poseVelocity.ReportsVelocity()) {
			posePause.Reset();
			return;
		}
		pvrVector3f& p = state.ThePose.Position;
		pvrQuatf& q = state.ThePose.Orientation;
		float position[3] = { p.x, p.y, p.z }, orientation[4] = { q.x, q.y, q.z, q.w };
		const float velocity[3] = { state.LinearVelocity.x, state.LinearVelocity.y, state.LinearVelocity.z };
		posePause.Update(state.TimeInSeconds, position, orientation, velocity, turnRate.current);
		p = { position[0], position[1], position[2] };
		q = { orientation[0], orientation[1], orientation[2], orientation[3] };
	}

	// Call after the velocities and the jumps have been updated for the same state.
	void SmoothNudges(vr::DriverPose_t& pose, const pvrPoseStatef& state, double pvrNow, DirectX::XMVECTOR& position,
		DirectX::XMVECTOR& rotation) {
		using namespace DirectX;
		PoseNudgeSmoother::Input input = {};
		input.time = state.TimeInSeconds;
		const float tracked[3] = { state.ThePose.Position.x, state.ThePose.Position.y, state.ThePose.Position.z };
		const float reported[3] = { state.LinearVelocity.x, state.LinearVelocity.y, state.LinearVelocity.z };
		XMFLOAT4 orientation;
		XMStoreFloat4(&orientation, XMQuaternionNormalize(XMVectorSet(state.ThePose.Orientation.x, state.ThePose.Orientation.y,
			state.ThePose.Orientation.z, state.ThePose.Orientation.w)));
		input.orientation[0] = orientation.x;
		input.orientation[1] = orientation.y;
		input.orientation[2] = orientation.z;
		input.orientation[3] = orientation.w;
		for (int i = 0; i < 3; i++) {
			input.position[i] = tracked[i];
			input.velocity[i] = reported[i];
			input.turnRate[i] = turnRate.current[i];
			input.jump[i] = poseVelocity.jump[i];
		}
		const pvrVector3f& turning = state.AngularVelocity;
		input.turnSpeed = std::sqrt(turning.x * turning.x + turning.y * turning.y + turning.z * turning.z);
		input.velocityTrust = poseVelocity.ReportsVelocity() ? 1 : 0;
		input.turnRateTrust = turnRate.sensorShare;
		input.rotationJumped = jumpSmoother.rotationJumped;
		nudgeSmoother.Update(pvrNow, input);
		if (!loggedDelay && nudgeSmoother.KnowsDelay()) {
			loggedDelay = true;
			DriverLog("The velocities of %s are %.1f ms older than its pose", Name(role), nudgeSmoother.Delay() * 1000);
		}

		HandFilter::Input sample = {};
		sample.time = input.time;
		std::copy_n(input.position, 3, sample.position);
		std::copy_n(input.orientation, 4, sample.orientation);
		std::copy_n(input.velocity, 3, sample.velocity);
		std::copy_n(input.turnRate, 3, sample.turnRate);
		std::copy_n(input.jump, 3, sample.jump);
		sample.rotationJumped = input.rotationJumped;
		const bool fits = poseVelocity.ReportsVelocity() && nudgeSmoother.KnowsDelay() && HandFilter::Fits(nudgeSmoother.Delay());
		handFilter.Update(sample, fits, fits && turnRate.sensorShare == 1);

		// The other filter works with less. It is there until this one can be used and for controllers that it doesn't fit.
		const double share = handFilter.share, turnShare = handFilter.turnShare;
		const auto mix = [](double without, double with, double share) { return without + (with - without) * share; };
		double offset[3], turn[3];
		for (int i = 0; i < 3; i++) {
			offset[i] = mix(nudgeSmoother.PositionOffset()[i], handFilter.offset[i], share);
			turn[i] = mix(nudgeSmoother.RotationOffset()[i], handFilter.turnOffset[i], turnShare);
		}
		const float strength = (float)s_controllerSmoothing.load();
		position = XMVectorAdd(position, XMVectorScale(XMVectorSet((float)offset[0], (float)offset[1], (float)offset[2], 0), strength));
		const XMVECTOR turnVector = XMVectorScale(XMVectorSet((float)turn[0], (float)turn[1], (float)turn[2], 0), strength);
		const float angle = XMVectorGetX(XMVector3Length(turnVector));
		if (angle > 1e-6f) {
			rotation = XMQuaternionNormalize(XMQuaternionMultiply(rotation, XMQuaternionRotationAxis(turnVector, angle)));
		}
		if (!s_usePimaxVelocity) {
			for (int i = 0; i < 3; i++) {
				if (poseVelocity.ReportsVelocity()) {
					pose.vecVelocity[i] = mix(nudgeSmoother.velocity[i], handFilter.velocity[i], share);
				}
				pose.vecAngularVelocity[i] = mix(nudgeSmoother.turnRate[i], handFilter.turnRate[i], turnShare);
			}
		}
	}

	void LimitReach(vr::DriverPose_t& pose, const pvrPoseStatef& state, const pvrPoseStatef& headState, double pvrNow) {
		// Without the place of the head there is no telling what is out of reach.
		if (!(headState.StatusFlags & pvrStatus_PositionTracked)) {
			reachLimit.Reset();
			return;
		}
		const pvrVector3f &from = headState.ThePose.Position, &to = state.ThePose.Position, &reported = state.LinearVelocity;
		double moving[3] = { reported.x, reported.y, reported.z };
		if (!poseVelocity.ReportsVelocity()) {
			std::copy_n(poseVelocity.prediction, 3, moving);
		}
		reachLimit.Update(pvrNow, { from.x, from.y, from.z }, { to.x, to.y, to.z }, moving,
			pose.vecPosition, pose.vecVelocity);
	}

	static const char* Name(vr::ETrackedControllerRole role) {
		return role == vr::TrackedControllerRole_LeftHand ? "the left controller" : "the right controller";
	}

	enum Components {
		ComponentTrigger,
		ComponentTriggerClick,
		ComponentTriggerTouch,
		ComponentGrip,
		ComponentGripClick,
		ComponentThumbstickX,
		ComponentThumbstickY,
		ComponentThumbstickClick,
		ComponentThumbstickTouch,
		ComponentThumbrestTouch,
		ComponentButton1,
		ComponentButton1Touch,
		ComponentButton2,
		ComponentButton2Touch,
		ComponentMenu,

		ComponentCount,
	};

	const vr::ETrackedControllerRole role;
	vr::TrackedDeviceIndex_t deviceIndex = vr::k_unTrackedDeviceIndexInvalid;
	vr::VRInputComponentHandle_t components[ComponentCount] = {};
	bool isConnected = false;
	bool isPresent = false;
	PoseVelocity poseVelocity;
	PoseTurnRate turnRate;
	PoseJumpSmoother jumpSmoother;
	PoseNudgeSmoother nudgeSmoother;
	HandFilter handFilter;
	PoseReachLimit reachLimit;
	PosePause posePause;
	bool loggedDelay = false;

	std::atomic<bool> resendInputs = true;
	std::atomic<bool> resendBattery = true;
	float sentInputs[ComponentCount] = {};
	std::chrono::steady_clock::time_point nextInputRefresh = {};
	std::chrono::steady_clock::time_point nextBatteryRead = {};
	int sentBattery = -1;

	// from the pose that Pimax reports to the origin of the controller model
	DirectX::XMVECTOR modelPosition = DirectX::XMVectorZero();
	DirectX::XMVECTOR modelRotation = DirectX::XMQuaternionIdentity();
};


static std::unique_ptr<PimaxCrystalControllerDriver> s_controllerDriver[2];
static std::shared_mutex s_controllerDriverMutex;
static std::unique_ptr<PimaxCamera> s_cameraDriver;

PimaxSlamDriver::PimaxSlamDriver() {
	// Setting up the camera component must be done early, prior to any GetComponent().
	s_cameraDriver = PimaxCamera::TryCreatePassthrough();
}

bool PimaxSlamDriver::IsDesiredHeadset(std::string model, vr::PropertyContainerHandle_t container) {
	return true;
}

Config::BaseHeadsetConfig& PimaxSlamDriver::GetConfig(){
	return GetHeadsetConfig();
}

Config::BaseHeadsetConfig& PimaxSlamDriver::GetConfigOld(){
	return GetHeadsetConfigOld();
}

void PimaxSlamDriver::PosTrackedDeviceGetComponent(const char*& pchComponentNameAndVersion, void*& returnComponent) {
	BaseHeadsetShim::PosTrackedDeviceGetComponent(pchComponentNameAndVersion, returnComponent);
	if (strcmp(pchComponentNameAndVersion, vr::IVRCameraComponent_Version) == 0 && s_cameraDriver) {
		returnComponent = s_cameraDriver.get();
	}
}

void PimaxSlamDriver::PosTrackedDeviceActivate(uint32_t& unObjectId, vr::EVRInitError& returnValue) {
	vr::PropertyContainerHandle_t container = vr::VRProperties()->TrackedDeviceToPropertyContainer(unObjectId);

	vr::VRProperties()->SetStringProperty(container, vr::Prop_TrackingSystemName_String, "aapvr");
	vr::VRProperties()->SetStringProperty(container, vr::Prop_ManufacturerName_String, "Pimax");
	vr::VRProperties()->SetStringProperty(container, vr::Prop_ModelNumber_String, GetHmdInfo().ProductName);
	vr::VRProperties()->SetStringProperty(container, vr::Prop_RenderModelName_String, "generic_hmd");
	if(k_UniverseId){
		vr::VRProperties()->SetUint64Property(container, vr::Prop_CurrentUniverseId_Uint64, k_UniverseId);
	}

	vr::VRProperties()->SetStringProperty(
		container, vr::Prop_InputProfilePath_String, ("{" + driverConfigLoader.info.driverName + "}/input/pimaxhmd_profile.json").c_str());
	vr::VRDriverInput()->CreateBooleanComponent(
		container, "/input/system/click", &inputComponents[ComponentSystemClick]);
	vr::VRDriverInput()->CreateBooleanComponent(container, "/input/tap/click", &inputComponents[ComponentTap]);
	
	shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
	
	// We need to set this config value before UpdateSettings() runs.
	// This is only necessary when using the PimaxDistortionProfile.
	pvr_setIntConfig(GetPvrSession(), "view_rotation_fix", GetConfig().parallelProjection);

	// We need to set the mesh values before UpdateSettings() runs.
	if (GetConfig().hiddenArea.enable && GetConfig().hiddenArea.autoHiddenArea) {
		SetVisibilityMeshes();
	}

	if (HasEyeTracking()) {
		eyeTrackingOutput.Initialize();
	}

	if (s_cameraDriver) {
		s_cameraDriver->Activate(unObjectId);
	}

	returnValue = vr::VRInitError_None;
	BaseHeadsetShim::PosTrackedDeviceActivate(unObjectId, returnValue);
}

void PimaxSlamDriver::SubDeactivate() {
	StopPvrTracking();
	StopEyeTracking();
	pimaxHandTracking.Stop();
}

void PimaxSlamDriver::RunFrame() {
	if(!isActive){
		// don't do anything if not the active device
		return;
	}
	s_usePimaxVelocity = GetHeadsetConfig().usePimaxVelocity;
	s_smoothControllerJumps = GetHeadsetConfig().smoothControllerJumps;
	s_controllerSmoothing = std::clamp(GetHeadsetConfig().controllerSmoothing, 0.0, 1.0);
	s_recenterPlayspace = GetHeadsetConfig().recenterPimaxPlayspace;

	std::optional<shared_lock_guard<std::shared_mutex>> lock(std::in_place, PimaxCommon::pvrLock);
	
	if (driverConfig.hasBeenUpdated) {
		// We need to set this config value before UpdateSettings() runs.
		// This is only necessary when using the PimaxDistortionProfile.
		pvr_setIntConfig(GetPvrSession(), "view_rotation_fix", GetConfig().parallelProjection);
	}

	if (driverConfig.hasBeenUpdated &&
		(GetConfig().hiddenArea != GetConfigOld().hiddenArea || GetConfigOld().disableEye != GetConfig().disableEye)) {
		// We need to set the mesh values before UpdateSettings() runs.
		if (GetConfig().hiddenArea.enable && GetConfig().hiddenArea.autoHiddenArea) {
			SetVisibilityMeshes();
		}
	}

	BaseHeadsetShim::RunFrame();

	// Make sure to run BaseHeadsetShim::RunFrame() for housekeeping before checking for lost connection.
	const bool deviceLost = CheckPvrDeviceLost();
	const bool useEyeTracking = !deviceLost && HasEyeTracking() && GetConfig().enableEyeTracking;

	// The tracking threads need pvrLock to finish. Waiting for them while holding it hangs SteamVR if the PVR thread is
	// waiting to reconnect at that moment.
	lock.reset();
	if (deviceLost) {
		StopPvrTracking();
	}
	if (!useEyeTracking) {
		StopEyeTracking();
	}
	if (deviceLost) {
		return;
	}
	lock.emplace(PimaxCommon::pvrLock);

	StartPvrTracking();

	

	// Update eye tracking.
	if (useEyeTracking) {
		StartEyeTracking();
	}
	eyeTrackingOutput.ipd = (float)(GetConfig().ipd + GetConfig().ipdOffset);
	eyeTrackingOutput.RunFrame();

	

	if (s_cameraDriver) {
		s_cameraDriver->RunFrame();
	}
}

void PimaxSlamDriver::RunPvrBackground() {
	const auto now = std::chrono::steady_clock::now();
	// RunFrame() already sets this when the settings change. This is for a runtime that has restarted.
	if (now >= nextConfigWrite) {
		nextConfigWrite = now + std::chrono::seconds(1);
		pvr_setIntConfig(GetPvrSession(), "view_rotation_fix", GetConfig().parallelProjection);
	}

	// Always check when the connection is about to be closed. There is no other chance to disconnect the controllers.
	const pvrHmdStatus* status = GetLatestHmdStatus();
	const bool checkControllers = now >= nextControllerCheck || !status || status->ShouldQuit;
	if (checkControllers) {
		nextControllerCheck = now + std::chrono::milliseconds(100);
	}
	for (uint32_t side = 0; checkControllers && side < 2; side++) {
		// Detect controllers.
		const auto controllerType = pvr_getTrackedDeviceStringPropertyHelper(
			GetPvrSession(),
			side == 0 ? pvrTrackedDevice_LeftController : pvrTrackedDevice_RightController,
			pvrTrackedDeviceProp_ControllerType_String);
		const bool isActive = !controllerType.empty();
		{
			// Protects creation of s_controllerDriver[] and setting the isConnected flag inside PimaxCrystalControllerDriver.
			std::unique_lock lock(s_controllerDriverMutex);

			if (isActive) {
				if (!s_controllerDriver[side]) {
					const bool isPimaxController = controllerType == "pimax_crystal";
					if (isPimaxController) {
						s_controllerDriver[side] = std::make_unique<PimaxCrystalControllerDriver>(
							side == 0 ? vr::TrackedControllerRole_LeftHand : vr::TrackedControllerRole_RightHand);

						vr::VRServerDriverHost()->TrackedDeviceAdded(
							side == 0 ? "PIMAXLEFT" : "PIMAXRIGHT", vr::TrackedDeviceClass_Controller, s_controllerDriver[side].get());
					}
				}
				if (s_controllerDriver[side]) {
					s_controllerDriver[side]->SetPresent();
				}
			}
			else if (s_controllerDriver[side]) {
				s_controllerDriver[side]->Disconnect();
			}
		}

		if (s_controllerDriver[side]) {
			s_controllerDriver[side]->UpdateBattery();
		}
	}
	
	// Update the hand tracking state.
	pimaxHandTracking.RunBackground();

	// The components below belong to the headset and are gone once SteamVR has deactivated it.
	if(!isActive){
		return;
	}

	// Update proximity sensor.
	if(GetConfig().proximitySensorType == Config::ProximitySensorType::ProximitySensorTypeHardware){
		const pvrHmdStatus* hmdStatus = GetLatestHmdStatus();
		// Don't report the headset as taken off just because the connection was lost.
		if(hmdStatus && inputComponents[ComponentProximity]){
			SetProximity(hmdStatus->HmdMounted);
		}
	}
	// Update the buttons state.
	bool systemClick = false, doubleTap = false;
	GetHmdButtonsState(systemClick, doubleTap);
	const bool refreshButtons = now >= nextButtonRefresh;
	if(refreshButtons){
		nextButtonRefresh = now + std::chrono::seconds(1);
	}
	if(inputComponents[ComponentSystemClick] && (refreshButtons || systemClick != sentSystemClick)){
		sentSystemClick = systemClick;
		vr::VRDriverInput()->UpdateBooleanComponent(inputComponents[ComponentSystemClick], systemClick, 0);
	}
	if(inputComponents[ComponentTap] && (refreshButtons || doubleTap != sentDoubleTap)){
		sentDoubleTap = doubleTap;
		vr::VRDriverInput()->UpdateBooleanComponent(inputComponents[ComponentTap], doubleTap, 0);
	}
	
	
	if(GetInfo().headsetType == Config::HeadsetType::CrystalOG){
		// Update the battery level (Crystal OG).
		const vr::PropertyContainerHandle_t container = vr::VRProperties()->TrackedDeviceToPropertyContainer(deviceIndex);
		const int batteryPercentage = pvr_getTrackedDeviceIntProperty(
			GetPvrSession(), pvrTrackedDevice_HMD, pvrTrackedDeviceProp_BatteryPercent_int, -1);
		if (batteryPercentage > 0) {
			vr::VRProperties()->SetFloatProperty(container, vr::Prop_DeviceBatteryPercentage_Float, batteryPercentage / 100.f);
			vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceProvidesBatteryStatus_Bool, true);
		}
	}

	PollMagicAttach();
}

void PimaxSlamDriver::HandleEvent(const vr::VREvent_t& event) {
	switch (event.eventType) {
	case vr::VREvent_Input_HapticVibration:
		// CustomHeadsetDeviceProvider invokes this call back from the same context as RunFrame(). No need to acquire s_controllerDriverMutex.
		for (uint32_t side = 0; side < 2; side++) {
			if (s_controllerDriver[side]) {
				s_controllerDriver[side]->BroadcastHapticEvent(event.data.hapticVibration);
			}
		}
		break;
	case vr::VREvent_SceneApplicationChanged:
		SetSceneApplicationProcess(event.data.process.pid);
		break;
	}
}

void PimaxSlamDriver::StartPvrTracking() {
	shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
	if (GetPvrSession() && !pvrTrackingRunning.exchange(true) ) {
		DriverLog("Starting PVR tracking thread");
		pvrTrackingThread = std::thread(&PimaxSlamDriver::PvrTrackingThread, this);
		pvrInputThread = std::thread(&PimaxSlamDriver::PvrInputThread, this);
	}
}

void PimaxSlamDriver::StopPvrTracking() {
	if (pvrTrackingRunning.exchange(false) && pvrTrackingThread.joinable()) {
		DriverLog("Stopping PVR tracking thread");
		pvrTrackingThread.join();
		pvrTrackingThread = {};
		pvrInputThread.join();
		pvrInputThread = {};
	}
}

// Pimax looks for the floor itself. Its room map drifts while SteamVR's floor stays at the height it was once set to. This only
// writes down where Pimax sees the floor, in the coordinates that SteamVR gets, to find out how far it can be trusted.
static std::atomic<float> s_headAboveFloor = NAN; // meters, until the tracking thread has used it
static std::atomic<bool> s_isTrackingSettled = false; // tracked for a while and recentered, before that heights are in other coordinates

// Asking Pimax can take most of a millisecond, so this is for a thread that can wait.
static void ReadPimaxFloor(pvrSessionHandle session, double pvrNow) {
	const double interval = 30; // seconds
	static double next = 0;
	if (!s_isTrackingSettled || (pvrNow < next && next - pvrNow <= interval)) {
		return;
	}
	next = pvrNow + interval;
	const float height = pvr_getFloatConfig(session, "suggest_floor_level_height", NAN);
	if (height != 0) {
		s_headAboveFloor = height;
	}
}

static void LogPimaxFloor(const vr::DriverPose_t& head) {
	const double worthLogging = 0.05; // meters
	static double logged = NAN;
	const float height = s_headAboveFloor.exchange(NAN); // never kept for later, it only fits the head of this moment
	if (!std::isfinite(height) || !s_isTrackingSettled) {
		return;
	}
	const double floor = head.vecPosition[1] + head.vecWorldFromDriverTranslation[1] - height;
	if (!(std::fabs(floor - logged) < worthLogging)) {
		logged = floor;
		DriverLog("Pimax sees the floor at %.2f m, %.2f m below the headset", floor, height);
	}
}

// Reads the controller buttons. This has its own thread so it neither waits for the slow PVR thread nor delays tracking.
void PimaxSlamDriver::PvrInputThread() {
	const HANDLE timer = CreateWaitableTimer(nullptr, false, nullptr);
	const LARGE_INTEGER noDelay = {};
	const LONG periodMs = 5;
	SetWaitableTimer(timer, &noDelay, periodMs, nullptr, nullptr, true);

	while (true) {
		WaitForSingleObject(timer, 100);
		if (!pvrTrackingRunning) {
			break;
		}

		pvrInputState inputState = {};
		double pvrNow = 0;
		{
			shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
			if (!GetPvrSession() || pvr_getInputState(GetPvrSession(), &inputState) != pvr_success) {
				// Release the buttons instead of leaving them stuck.
				inputState = {};
				inputState.TimeInSeconds = GetPvrTime();
			}
			pvrNow = GetPvrTime();
			if (GetPvrSession()) {
				ReadPimaxFloor(GetPvrSession(), pvrNow);
			}
		}

		std::shared_lock lock(s_controllerDriverMutex);
		for (uint32_t side = 0; side < 2; side++) {
			if (s_controllerDriver[side]) {
				s_controllerDriver[side]->UpdateInputState(inputState, pvrNow);
			}
		}
	}

	// Release everything. Otherwise whatever was pressed when the connection was lost stays pressed until it is back.
	{
		const pvrInputState released = {};
		std::shared_lock lock(s_controllerDriverMutex);
		for (uint32_t side = 0; side < 2; side++) {
			if (s_controllerDriver[side]) {
				s_controllerDriver[side]->UpdateInputState(released, 0);
			}
		}
	}

	CloseHandle(timer);
}

// The place of the headset, as PoseOrigin wants it.
struct HeadPlace {
	explicit HeadPlace(const pvrPoseStatef& state) :
		position{ state.ThePose.Position.x, state.ThePose.Position.y, state.ThePose.Position.z },
		orientation{ state.ThePose.Orientation.x, state.ThePose.Orientation.y, state.ThePose.Orientation.z, state.ThePose.Orientation.w } {
	}
	const double position[3];
	const double orientation[4];
};

void PimaxSlamDriver::PvrTrackingThread() {
	SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);

	const HANDLE timer = CreateWaitableTimer(nullptr, false, nullptr);
	const LARGE_INTEGER noDelay = {};
	// TODO: Make sure this is a reasonable value. 500Hz is quite high, but it doesn't seem to largely increase CPU/GPU utilization.
	const LONG periodMs = 2;
	SetWaitableTimer(timer, &noDelay, periodMs, nullptr, nullptr, true);
	
	bool hasRecentered = false;
	double trackingSinceTime = 0;
	if (s_recenterPlayspace && s_origin.IsKnown()) {
		// The connection was lost. Recentering again would move the playspace to wherever the head is now.
		shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
		pvrTrackingOrigin origin = pvrTrackingOrigin_EyeLevel;
		pvr_getTrackingOriginType(GetPvrSession(), &origin);
		if (origin != pvrTrackingOrigin_FloorLevel) { // otherwise it is still the same session
			pvr_setTrackingOriginType(GetPvrSession(), pvrTrackingOrigin_FloorLevel);
			s_origin.Reuse();
		}
		hasRecentered = true;
	}
	PoseVelocity poseVelocity("the headset", PoseVelocity::head);
	PoseTurnRate turnRate("the headset");
	PoseVelocityOffset velocityOffset;
	HeadFilter headFilter;

	while (true) {
		WaitForSingleObject(timer, 100);
		if (!pvrTrackingRunning) {
			break;
		}

		const auto pvrNow = GetPvrTime();

		pvrTrackingState trackingState = {};
		double pvrAfter = 0;
		{
			shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
			pvr_getTrackingState(GetPvrSession(), pvrNow, &trackingState);
			pvrAfter = GetPvrTime();
		}
		
		if((trackingState.HeadPose.StatusFlags & 2) == 0 || trackingSinceTime == 0){
			// reset whenever the headset is not in 6dof mode
			trackingSinceTime = pvrNow;
		}
		
		// Recenter after fully tracking for two seconds
		if(!hasRecentered && s_recenterPlayspace && pvrNow - trackingSinceTime > 2){
			// Doing an auto-recenter is not ideal, but it's better than PVR spawning us in the middle of nowhere.
			// Players tend to start from a similar location at every boot.
			shared_lock_guard<std::shared_mutex> lock(PimaxCommon::pvrLock);
			pvr_setTrackingOriginType(GetPvrSession(), pvrTrackingOrigin_FloorLevel);
			// Ask for the same moment twice, so that only the recenter is between the two.
			pvrTrackingState before = {}, after = {};
			pvr_getTrackingState(GetPvrSession(), pvrNow, &before);
			pvr_recenterTrackingOrigin(GetPvrSession());
			pvr_getTrackingState(GetPvrSession(), pvrNow, &after);
			if ((before.HeadPose.StatusFlags & after.HeadPose.StatusFlags) & pvrStatus_PositionTracked) {
				const HeadPlace from(before.HeadPose), to(after.HeadPose);
				s_origin.Learn(from.position, from.orientation, to.position, to.orientation);
			}
			trackingState = after;
			DriverLog("Recentered PVR tracking");
			hasRecentered = true;
		}

		s_isTrackingSettled = (hasRecentered || !s_recenterPlayspace) && pvrNow - trackingSinceTime > 2;

		if (trackingState.HeadPose.StatusFlags & pvrStatus_PositionTracked) {
			const HeadPlace head(trackingState.HeadPose);
			s_origin.Follow(head.position, head.orientation, pvrNow - trackingSinceTime > 2);
		}

		// Update the headset pose.
		{
			vr::DriverPose_t pose = {};
			pose.qWorldFromDriverRotation.w = pose.qDriverFromHeadRotation.w = pose.qRotation.w = 1.0;
			pose.deviceIsConnected = true;
			pose.result = vr::TrackingResult_Running_OutOfRange;
			if (trackingState.HeadPose.StatusFlags & pvrStatus_OrientationTracked) {
				pose.vecPosition[0] = trackingState.HeadPose.ThePose.Position.x;
				pose.vecPosition[1] = trackingState.HeadPose.ThePose.Position.y;
				pose.vecPosition[2] = trackingState.HeadPose.ThePose.Position.z;
				pose.qRotation.x = trackingState.HeadPose.ThePose.Orientation.x;
				pose.qRotation.y = trackingState.HeadPose.ThePose.Orientation.y;
				pose.qRotation.z = trackingState.HeadPose.ThePose.Orientation.z;
				pose.qRotation.w = trackingState.HeadPose.ThePose.Orientation.w;

				float velocity[3];
				SetPoseVelocity(pose, trackingState.HeadPose, pvrNow, poseVelocity, turnRate, &velocityOffset, &velocity);
				FilterHead(pose, trackingState.HeadPose, velocity, poseVelocity, turnRate, headFilter);

				pose.poseTimeOffset = trackingState.HeadPose.TimeInSeconds - pvrNow;
				s_origin.Apply(pose);
				LogPimaxFloor(pose);

				pose.poseIsValid = true;
				pose.result = vr::TrackingResult_Running_OK;
			}
			vr::VRServerDriverHost()->TrackedDevicePoseUpdated(deviceIndex, pose, sizeof(pose));
		}

		{
			std::shared_lock lock(s_controllerDriverMutex);

			for (uint32_t side = 0; side < 2; side++) {
				if (s_controllerDriver[side]) {
					s_controllerDriver[side]->UpdateTrackingState(trackingState.HandPoses[side], trackingState.HeadPose, pvrAfter);
				}
			}
		}

		// Update the hand tracking state.
		pimaxHandTracking.RunFrame(s_origin);
	}

	s_isTrackingSettled = false;

	// Report that tracking is lost. If the last pose was a valid one, SteamVR keeps showing it until the connection is back.
	{
		vr::DriverPose_t pose = {};
		pose.qWorldFromDriverRotation.w = pose.qDriverFromHeadRotation.w = pose.qRotation.w = 1.0;
		pose.deviceIsConnected = true;
		pose.result = vr::TrackingResult_Running_OutOfRange;
		vr::VRServerDriverHost()->TrackedDevicePoseUpdated(deviceIndex, pose, sizeof(pose));

		const pvrPoseStatef lost = {};
		std::shared_lock lock(s_controllerDriverMutex);
		for (uint32_t side = 0; side < 2; side++) {
			if (s_controllerDriver[side]) {
				s_controllerDriver[side]->UpdateTrackingState(lost, lost, 0);
			}
		}
	}

	CloseHandle(timer);

	DriverLog("PVR tracking thread stopped");
}

#endif // PVR_EXISTS
