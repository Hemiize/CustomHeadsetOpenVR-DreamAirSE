// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
#include "../Driver/DriverLog.h"
#include <DirectXMath.h>
#include <algorithm>
#include <cmath>

// Turns sudden jumps of a controller into a short glide.
//
// When the headset cameras lose a controller, Pimax keeps guessing where it is and then snaps it to the right place once
// it is found again. Normal movement is passed through untouched and without delay: only the jump itself is taken out
// and handed back over about two tenths of a second.
class PoseJumpSmoother {
public:
	explicit PoseJumpSmoother(const char* name) : name(name) {
	}

	void Reset() {
		hasLast = false;
		offsetPosition = positionRate = DirectX::XMVectorZero();
		offsetTurn = turnRate = DirectX::XMVectorZero();
	}

	// position and rotation are replaced by the smoothed ones. jump is the part of the position change that is not
	// movement, or zero. time is the time the pose is for: when the runtime answers late, the next pose follows right after
	// it although the hand had much longer to turn.
	void Update(double now, double time, DirectX::XMVECTOR& position, DirectX::XMVECTOR& rotation, const double (&jump)[3]) {
		using namespace DirectX;
		rotation = XMQuaternionNormalize(rotation);
		rotationJumped = false;
		if (hasLast) {
			const double dt = (std::min)((std::max)(now - lastTime, 0.0), 0.1);
			Glide(offsetPosition, positionRate, (float)dt);
			Glide(offsetTurn, turnRate, (float)dt);

			const double distance = std::sqrt(jump[0] * jump[0] + jump[1] * jump[1] + jump[2] * jump[2]);
			const double turned = AngleBetween(lastRotation, rotation);
			// The runtime may update slower than this is called, so count from the last change. After a longer pause it is a
			// frozen pose being corrected, however far the hand could have turned in the meantime.
			rotationJumped = turned > jumpAngle + jumpTurnRate * (std::min)(time - lastChange, 0.015);
			if (distance > farthestJump) {
				// After a lost connection Pimax finds its room map again and the controllers get other coordinates. Gliding there
				// would lead through the whole room.
				offsetPosition = positionRate = offsetTurn = turnRate = XMVectorZero();
				rotationJumped = true;
				DriverLog("The coordinates of %s have changed by %.1f m", name, distance);
			} else if (distance > 0 || rotationJumped) {
				offsetPosition = XMVectorSubtract(offsetPosition, XMVectorSet((float)jump[0], (float)jump[1], (float)jump[2], 0));
				// Continue from the rotation that was shown last: shown = offset * tracked.
				const XMVECTOR shown = XMQuaternionMultiply(lastRotation, ToRotation(offsetTurn));
				offsetTurn = ToTurn(XMQuaternionNormalize(XMQuaternionMultiply(XMQuaternionInverse(rotation), shown)));
				jumps++;
				largest = (std::max)(largest, distance);
			}
		}
		if (!hasLast || !XMVector4Equal(rotation, lastRotation)) {
			lastChange = time;
		}
		hasLast = true;
		lastTime = now;
		lastRotation = rotation;
		position = XMVectorAdd(position, offsetPosition);
		rotation = XMQuaternionNormalize(XMQuaternionMultiply(rotation, ToRotation(offsetTurn)));

		// The clock starts over when Pimax restarts.
		if (jumps && (now - lastLog > logInterval || now < lastLog)) {
			DriverLog("Smoothed %d tracking jumps of %s, largest %.0f mm", jumps, name, largest * 1000);
			lastLog = now;
			jumps = 0;
			largest = 0;
		}
	}

	// Whether the last rotation was such a jump.
	bool rotationJumped = false;

private:
	static constexpr float glideTime = 0.08f;
	static constexpr double farthestJump = 3; // meters, no lost controller was ever found so far away
	static constexpr double jumpAngle = 0.09; // 5 degrees
	static constexpr double jumpTurnRate = 45; // about 2600 degrees per second
	static constexpr double logInterval = 60;

	// Takes the offset back to zero, starting and ending gently.
	static void Glide(DirectX::XMVECTOR& offset, DirectX::XMVECTOR& rate, float dt) {
		using namespace DirectX;
		constexpr float pull = 2 / glideTime;
		const float keep = std::exp(-dt * pull);
		const XMVECTOR push = XMVectorAdd(rate, XMVectorScale(offset, pull));
		offset = XMVectorScale(XMVectorAdd(offset, XMVectorScale(push, dt)), keep);
		rate = XMVectorScale(XMVectorSubtract(rate, XMVectorScale(push, pull * dt)), keep);
	}

	// Between a rotation and its rotation vector.
	static DirectX::XMVECTOR XM_CALLCONV ToTurn(DirectX::XMVECTOR q) {
		using namespace DirectX;
		if (XMVectorGetW(q) < 0) {
			q = XMVectorNegate(q);
		}
		const float sine = XMVectorGetX(XMVector3Length(q));
		const float scale = sine > 1e-6f ? 2 * std::atan2(sine, XMVectorGetW(q)) / sine : 2;
		return XMVectorSetW(XMVectorScale(q, scale), 0);
	}

	static DirectX::XMVECTOR XM_CALLCONV ToRotation(DirectX::FXMVECTOR turn) {
		using namespace DirectX;
		const float angle = XMVectorGetX(XMVector3Length(turn));
		return angle > 1e-6f ? XMQuaternionRotationAxis(turn, angle) : XMQuaternionIdentity();
	}

	static double AngleBetween(DirectX::FXMVECTOR a, DirectX::FXMVECTOR b) {
		const float dot = std::abs(DirectX::XMVectorGetX(DirectX::XMQuaternionDot(a, b)));
		return 2 * std::acos((std::min)(dot, 1.0f));
	}

	const char* name;
	bool hasLast = false;
	double lastTime = 0;
	double lastChange = 0;
	double lastLog = 0;
	int jumps = 0;
	double largest = 0;
	DirectX::XMVECTOR lastRotation = DirectX::XMQuaternionIdentity();
	DirectX::XMVECTOR offsetPosition = DirectX::XMVectorZero();
	DirectX::XMVECTOR positionRate = DirectX::XMVectorZero();
	DirectX::XMVECTOR offsetTurn = DirectX::XMVectorZero(); // rotation vector
	DirectX::XMVECTOR turnRate = DirectX::XMVectorZero();
};
