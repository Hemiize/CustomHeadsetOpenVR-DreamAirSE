// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
#include "../Driver/DriverLog.h"
#include <algorithm>
#include <cmath>

// Keeps a controller from flying off when tracking has lost it.
//
// Now and then Pimax goes on moving a controller that the cameras have lost, by its motion sensors alone. Those drift, so it
// leaves at the speed of a throw and stops meters away, until the cameras find it again. A hand can't get there. So a
// controller that leaves the reach of an arm quickly is held where it was, and returns once it is back within reach. One that
// is put down far away gets there slowly and isn't held.
class PoseReachLimit {
public:
	explicit PoseReachLimit(const char* name) : name(name) {
	}

	void Reset() {
		state = Free;
		hasLast = false;
		for (int i = 0; i < 3; i++) {
			offset[i] = rate[i] = 0;
		}
	}

	// tracked is where the runtime has the controller and moving how fast, head where the head is. position and velocity are
	// what would be shown, and are replaced.
	void Update(double now, const double (&head)[3], const double (&tracked)[3], const double (&moving)[3],
		double (&position)[3], double (&velocity)[3]) {
		const double dt = hasLast ? (std::min)((std::max)(now - lastTime, 0.0), 0.1) : 0;
		lastTime = now;
		hasLast = true;

		double distance = 0, leaving = 0;
		for (int i = 0; i < 3; i++) {
			distance += (tracked[i] - head[i]) * (tracked[i] - head[i]);
			leaving += (tracked[i] - head[i]) * moving[i];
		}
		distance = std::sqrt(distance);
		leaving /= (std::max)(distance, 1e-6);

		if (distance < reach) {
			if (state == Held) {
				Return(position);
			}
			state = Free;
		} else if (state == Free && leaving > leavingSpeed) {
			state = Held;
			heldTime = 0;
			for (int i = 0; i < 3; i++) {
				held[i] = position[i] + offset[i];
				slowing[i] = velocity[i];
			}
			if (now - lastLog > logInterval || now < lastLog) { // the clock starts over when Pimax restarts
				DriverLog("Holding %s, tracking took it out of reach at %.1f m/s", name, leaving);
				lastLog = now;
			}
		} else if (state == Held && (heldTime += dt) > longestHold) {
			// It really seems to be there.
			Return(position);
			state = LetGo;
		}

		if (state == Held) {
			// It comes to a stop gently, a sudden one would show as a jump.
			const double keep = std::exp(-dt / stopTime);
			for (int i = 0; i < 3; i++) {
				held[i] += slowing[i] * stopTime * (1 - keep);
				slowing[i] *= keep;
				position[i] = held[i];
				velocity[i] = slowing[i];
			}
			return;
		}
		// The same glide as after a tracking jump, which usually ends this. Both together lead straight to the hand.
		constexpr double pull = 2 / glideTime;
		const double keep = std::exp(-dt * pull);
		for (int i = 0; i < 3; i++) {
			const double push = rate[i] + offset[i] * pull;
			offset[i] = (offset[i] + push * dt) * keep;
			rate[i] = (rate[i] - push * pull * dt) * keep;
			position[i] += offset[i];
		}
	}

	bool IsHeld() const {
		return state == Held;
	}

private:
	enum State {
		Free,
		Held,
		LetGo, // held for too long, not again before it was within reach
	};

	static constexpr double reach = 1.2; // meters from the head, a hand gets to about 1 m
	static constexpr double leavingSpeed = 1; // m/s
	static constexpr double longestHold = 2; // seconds
	static constexpr double stopTime = 0.04;
	static constexpr double glideTime = 0.08; // as in PoseJumpSmoother
	static constexpr double farthestGlide = 3; // meters
	static constexpr double logInterval = 60;

	// Glides from where it was held to position, unless the coordinates have changed, see PoseJumpSmoother.
	void Return(const double (&position)[3]) {
		for (int i = 0; i < 3; i++) {
			offset[i] = held[i] - position[i];
			rate[i] = 0;
		}
		if (std::hypot(std::hypot(offset[0], offset[1]), offset[2]) > farthestGlide) {
			offset[0] = offset[1] = offset[2] = 0;
		}
	}

	const char* name;
	State state = Free;
	bool hasLast = false;
	double lastTime = 0;
	double lastLog = -logInterval;
	double heldTime = 0;
	double held[3] = {};
	double slowing[3] = {}; // the velocity that is left
	double offset[3] = {};
	double rate[3] = {}; // of the offset
};
