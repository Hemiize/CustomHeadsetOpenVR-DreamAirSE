// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
#include <DirectXMath.h>
#include <algorithm>

// Carries a controller on while Pimax repeats its pose.
//
// Pimax's service now and then hands out the same state again, mostly for 4 to 20 ms, a few times an hour for up to 0.1 s,
// although the controller is moving. The hand then stops in the air and catches up with a step. The repeated state still says
// how fast it was moving, and that is nearly always how it went on.
class PosePause {
public:
	void Reset() {
		hasLast = false;
	}

	// Call with every state. While it repeats, position and orientation (x, y, z, w) are replaced by where the controller has
	// got to. velocity has to be a real one, turnRate is in the device's own axes.
	void Update(double time, float (&position)[3], float (&orientation)[4], const float (&velocity)[3], const double (&turnRate)[3]) {
		using namespace DirectX;
		if (!hasLast || !std::equal(position, position + 3, lastPosition) || !std::equal(orientation, orientation + 4, lastOrientation) ||
			!std::equal(velocity, velocity + 3, lastVelocity)) {
			hasLast = true;
			since = time;
			std::copy_n(position, 3, lastPosition);
			std::copy_n(orientation, 4, lastOrientation);
			std::copy_n(velocity, 3, lastVelocity);
			std::copy_n(turnRate, 3, lastTurnRate);
			return;
		}
		// A controller that the cameras have lost repeats its pose as well, for seconds. It isn't carried away then.
		const double passed = (std::min)((std::max)(time - since, 0.0), longest);
		for (int i = 0; i < 3; i++) {
			position[i] = (float)(lastPosition[i] + lastVelocity[i] * passed);
		}
		const XMVECTOR turn = XMVectorSet(
			(float)(lastTurnRate[0] * passed), (float)(lastTurnRate[1] * passed), (float)(lastTurnRate[2] * passed), 0);
		const float angle = XMVectorGetX(XMVector3Length(turn));
		if (angle > 1e-6f) {
			const XMVECTOR last = XMVectorSet(lastOrientation[0], lastOrientation[1], lastOrientation[2], lastOrientation[3]);
			XMFLOAT4 turned;
			XMStoreFloat4(&turned, XMQuaternionNormalize(XMQuaternionMultiply(XMQuaternionRotationAxis(turn, angle), last)));
			orientation[0] = turned.x;
			orientation[1] = turned.y;
			orientation[2] = turned.z;
			orientation[3] = turned.w;
		}
	}

private:
	static constexpr double longest = 0.05; // seconds

	bool hasLast = false;
	double since = 0;
	float lastPosition[3] = {};
	float lastOrientation[4] = {};
	float lastVelocity[3] = {};
	double lastTurnRate[3] = {};
};
