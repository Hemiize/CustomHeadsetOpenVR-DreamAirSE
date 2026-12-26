// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
#include "../Driver/DriverLog.h"
#include <openvr_driver.h>
#include <algorithm>
#include <cmath>

// Keeps the playspace where it is when the connection to Pimax is lost and comes back.
//
// Pimax's recenter belongs to the session. A new one starts in the coordinates of Pimax's room map again, which can be meters
// away and turned by any angle. Recentering once more would move the playspace to wherever the head happens to be. So this
// remembers how the first recenter moved the coordinates and does the same to every later session.
class PoseOrigin {
public:
	bool IsKnown() const {
		return known;
	}

	// The same pose of the headset before and after the recenter.
	void Learn(const double (&position)[3], const double (&orientation)[4], const double (&recentered)[3],
		const double (&recenteredOrientation)[4]) {
		kept = Match(position, orientation, recentered, recenteredOrientation);
		current = {}; // Pimax does it itself in this session
		known = true;
		inUse = false;
	}

	// A new session has started, without a recenter.
	void Reuse() {
		inUse = known;
		isChecked = isGuess = hasShown = false;
		current = kept;
	}

	// Call with every tracked pose of the headset, before Apply(). isSettled is whether it has been tracked for a while. Until
	// then it can still jump.
	void Follow(const double (&position)[3], const double (&orientation)[4], bool isSettled) {
		if (!known) {
			return;
		}
		if (inUse && !isChecked) {
			Check(position, orientation, isSettled);
			if (!isChecked) {
				return;
			}
		}
		Move(position, last);
		Turn(orientation, lastOrientation);
		hasLast = true;
	}

	void Apply(vr::DriverPose_t& pose) const {
		if (!inUse) {
			return;
		}
		pose.qWorldFromDriverRotation = { std::cos(current.yaw / 2), 0, std::sin(current.yaw / 2), 0 };
		std::copy_n(current.offset, 3, pose.vecWorldFromDriverTranslation);
	}

private:
	static constexpr double farSideways = 3; // meters, further than anyone goes while the connection is down
	static constexpr double farUp = 1.2; // lying down or standing up

	static constexpr double jumped = 0.5; // meters between two poses

	// From the coordinates of the session to those that SteamVR gets. Only turns around the vertical, gravity is always right.
	struct Transform {
		double yaw = 0;
		double offset[3] = {};
	};

	void Check(const double (&position)[3], const double (&orientation)[4], bool isSettled) {
		double now[3];
		current = kept;
		Move(position, now);
		const double sideways = std::hypot(now[0] - last[0], now[2] - last[2]), up = std::fabs(now[1] - last[1]);
		if (!hasLast || (sideways < farSideways && up < farUp)) {
			if (isSettled) {
				DriverLog("Kept the playspace from before the connection was lost");
			}
		} else {
			// Pimax's service was restarted and uses another map. The last place is the best guess there is.
			if (!isGuess) {
				isGuess = true;
				guess = Match(position, orientation, last, lastOrientation);
			}
			current = guess;
			Move(position, now);
			if (hasShown && std::hypot(std::hypot(now[0] - shown[0], now[1] - shown[1]), now[2] - shown[2]) > jumped) {
				guess = current = Match(position, orientation, shown, shownOrientation);
			}
			if (isSettled) {
				kept = guess;
				DriverLog("Pimax's coordinates have changed by %.1f m, keeping the playspace by the place of the headset",
					std::hypot(sideways, up));
			}
		}
		Move(position, shown);
		Turn(orientation, shownOrientation);
		hasShown = !isSettled;
		isChecked = isSettled;
	}

	// Brings a pose to the wanted place. Orientations are x, y, z, w.
	Transform Match(const double (&position)[3], const double (&q)[4], const double (&wanted)[3], const double (&r)[4]) {
		const Transform before = current;
		current = {};
		// the vertical part of wanted * inverse(orientation)
		const double y = -r[3] * q[1] + r[1] * q[3] + r[0] * q[2] - r[2] * q[0];
		const double w = r[3] * q[3] + r[0] * q[0] + r[1] * q[1] + r[2] * q[2];
		current.yaw = 2 * std::atan2(y, w);
		double turned[3];
		Move(position, turned);
		for (int i = 0; i < 3; i++) {
			current.offset[i] = wanted[i] - turned[i];
		}
		const Transform match = current;
		current = before;
		return match;
	}

	void Move(const double (&from)[3], double (&to)[3]) const {
		const double c = std::cos(current.yaw), s = std::sin(current.yaw), x = from[0], z = from[2];
		to[0] = c * x + s * z + current.offset[0];
		to[1] = from[1] + current.offset[1];
		to[2] = c * z - s * x + current.offset[2];
	}

	void Turn(const double (&q)[4], double (&to)[4]) const {
		const double c = std::cos(current.yaw / 2), s = std::sin(current.yaw / 2), x = q[0], y = q[1], z = q[2], w = q[3];
		to[0] = c * x + s * z;
		to[1] = c * y + s * w;
		to[2] = c * z - s * x;
		to[3] = c * w - s * y;
	}

	bool known = false;
	bool inUse = false; // whether this has to move the poses, or Pimax does
	bool isChecked = false;
	bool isGuess = false;
	Transform current;
	Transform kept;
	Transform guess;
	// where the headset was last, in the coordinates that SteamVR gets
	bool hasLast = false;
	double last[3] = {};
	double lastOrientation[4] = { 0, 0, 0, 1 };
	// the same while it is not settled yet
	bool hasShown = false;
	double shown[3] = {};
	double shownOrientation[4] = { 0, 0, 0, 1 };
};
