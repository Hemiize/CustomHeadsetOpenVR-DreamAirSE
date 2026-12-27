// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
#include "../Driver/DriverLog.h"
#include "PoseAcceleration.h"
#include <algorithm>
#include <cmath>
#include <cstddef>

// Estimates linear velocity from successive tracked positions.
//
// Pimax's runtime can report a position in pvrPoseStatef::LinearVelocity (upstream issue #150). SteamVR multiplies that
// by the prediction time, so a device that is perfectly still gets drawn centimeters away from where it is.
// A Crystal does that, a Dream Air SE reports real velocities. Recorded on one, those predict better than the measured
// velocity does, so they are used once they have proven themselves.
// AngularVelocity has a fault of its own, see PoseTurnRate.
class PoseVelocity {
public:
	// How much a device can plausibly surprise the prediction. A bigger surprise is a tracking correction.
	struct Limits {
		double distance; // meters
		double speed; // additional meters per second since the last sample
		double topSpeed; // the fastest the device moves, for when its velocity isn't known yet
		double driftTime; // seconds to average the difference between the reported velocity and the movement of the position
		double driftGain; // how much of that difference lasts
		bool byReported; // whether to look for corrections with the reported velocity, once it is known to be one
	};
	// Allows for about 25 mm at 500 Hz, far more than an arm can do in 2 ms.
	static constexpr Limits hand = { 0.015, 4, 12, 0.3, 0.8, true };
	// Heads are slower, and nothing hides an error here: the whole view would move.
	static constexpr Limits head = { 0.004, 2, 5, 0.02, 1, false };

	explicit PoseVelocity(const char* name, const Limits& limits = hand) : name(name), limits(limits) {
	}

	void Reset() {
		count = 0;
		hasVelocity = jumpedLast = isFrozen = false;
		velocity[0] = velocity[1] = velocity[2] = 0;
		prediction[0] = prediction[1] = prediction[2] = 0;
		accelerationLead[0] = accelerationLead[1] = accelerationLead[2] = 0;
		drift[0] = drift[1] = drift[2] = 0;
		jump[0] = jump[1] = jump[2] = 0;
	}

	// time is the time of the sample and now the current time, both on the PVR clock.
	// The result is in prediction and jump afterwards.
	void Update(double time, double now, const float (&position)[3], const float (&reported)[3]) {
		jump[0] = jump[1] = jump[2] = 0;
		const bool continuous = now - lastCall < maxGap;
		lastCall = now;
		if (count > 0) {
			const Sample last = Newest();
			const double dt = time - last.time;
			if (dt < 0) {
				Reset();
			} else if (dt == 0 || Distance(position, last.position) == 0) {
				// Not a new measurement. Keep the velocity for a moment, but don't keep drifting on old data. The runtime predicts
				// every pose to the requested time, so a repeated one is a controller it considers still, or a device it has lost.
				const bool isHeldStill = dt > 0 && reported[0] == 0 && reported[1] == 0 && reported[2] == 0;
				if (isHeldStill || now - last.time > maxHold) {
					Reset();
					isFrozen = true;
					samples[first] = last;
					count = 1;
				}
				if (isHeldStill) {
					// It is known to be at rest until now, so a jump from here isn't mistaken for movement since the pose stopped.
					samples[first].time = time;
					hasVelocity = true;
				}
				return;
			} else if (dt > maxGap) {
				Reset();
				if (continuous && Distance(position, last.position) > limits.distance) {
					// The pose was frozen and is now being corrected.
					SetJump(position, last.position);
				}
			} else {
				// Until there is a velocity, go by the last two samples, or by what is possible at all if there is only one.
				double rate[3] = { velocity[0], velocity[1], velocity[2] };
				double lastStep = 0;
				double limit = limits.distance + limits.speed * dt;
				if (!hasVelocity && count > 1) {
					const Sample& previous = samples[(first + count - 2) % capacity];
					for (int i = 0; i < 3; i++) {
						rate[i] = (last.position[i] - previous.position[i]) / (last.time - previous.time);
					}
					lastStep = Distance(last.position, previous.position);
					limit = startDistance + limits.speed * dt;
				} else if (!hasVelocity) {
					limit = limits.distance + limits.topSpeed * dt;
				}
				if (limits.byReported && reportedIsVelocity) {
					// Also right after a pose that was frozen for a while, where the movement of the position says nothing.
					for (int i = 0; i < 3; i++) {
						rate[i] = (last.reported[i] + reported[i]) / 2;
					}
					lastStep = 0;
					limit = limits.distance + limits.speed * (std::min)(dt, longestSurprise);
				}
				const double expected[3] = {
					last.position[0] + rate[0] * dt, last.position[1] + rate[1] * dt, last.position[2] + rate[2] * dt };
				const bool unexpected = Distance(position, expected) > limit;
				if (unexpected && lastStep > Distance(position, last.position)) {
					// The odd one out was the previous step, so that was the correction. Start over behind it.
					Reset();
					samples[first] = last;
					count = 1;
				} else if (unexpected && jumpedLast) {
					// Twice in a row is movement after all.
					Reset();
				} else if (unexpected) {
					// Tracking was corrected or the playspace was recentered. That is not movement, so move the history along.
					SetJump(position, expected);
					for (size_t n = 0; n < count; n++) {
						for (int i = 0; i < 3; i++) {
							samples[(first + n) % capacity].position[i] += jump[i];
						}
					}
				}
				jumpedLast = unexpected && count > 1;
			}
		}

		isFrozen = false;
		Sample& sample = samples[(first + count) % capacity];
		sample.time = time;
		for (int i = 0; i < 3; i++) {
			sample.position[i] = position[i];
			sample.reported[i] = reported[i];
		}
		if (count < capacity) {
			count++;
		} else {
			first = (first + 1) % capacity;
		}
		// Always keep enough for a velocity, so it also works when the runtime updates slower than the window or pauses.
		while (count > 2 && time - samples[first].time > window && time - samples[(first + 1) % capacity].time >= minSpan) {
			first = (first + 1) % capacity;
			count--;
		}

		Fit(time);
		JudgeReported(position, reported);
		LogComparison(position, reported);
		Predict(time, reported);
	}

	// The velocity to extrapolate the position with.
	double prediction[3] = {};
	// The part of it that comes from acceleration.
	double accelerationLead[3] = {};
	// The measured velocity.
	double velocity[3] = {};
	// Whether the runtime reports real velocities, see above.
	bool ReportsVelocity() const {
		return reportedIsVelocity;
	}
	// How far the last position is from where the movement would have led, or zero if that is plausible.
	double jump[3] = {};

private:
	struct Sample {
		double time;
		double position[3];
		double reported[3]; // velocity
	};

	// Long enough to suppress noise, short enough to not lag behind quick movements.
	static constexpr double window = 0.020;
	static constexpr double minSpan = 0.006;
	static constexpr double maxGap = 0.1;
	static constexpr double maxHold = 0.02;
	static constexpr double startDistance = 0.003;
	static constexpr double longestSurprise = 0.010;
	static constexpr double lead = 0.010;
	static constexpr double accelerationWindow = 0.020;
	static constexpr double maxDrift = 1.5; // m/s, tracking corrections make steps that are not drift
	static constexpr double topAcceleration = 100; // m/s2, no arm is quicker
	static constexpr size_t capacity = 32;

	const Sample& Newest() const {
		return samples[(first + count - 1) % capacity];
	}

	template<typename A, typename B>
	static double Distance(const A& a, const B& b) {
		const double x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2];
		return std::sqrt(x * x + y * y + z * z);
	}

	void SetJump(const float (&position)[3], const double (&expected)[3]) {
		for (int i = 0; i < 3; i++) {
			jump[i] = position[i] - expected[i];
		}
	}

	// Least squares slope of the position over the window.
	void Fit(double time) {
		velocity[0] = velocity[1] = velocity[2] = 0;
		hasVelocity = count >= 2 && time - samples[first].time >= minSpan;
		if (!hasVelocity) {
			return;
		}
		double meanTime = 0, meanPosition[3] = {};
		for (size_t n = 0; n < count; n++) {
			const Sample& s = samples[(first + n) % capacity];
			meanTime += (s.time - time) / count;
			for (int i = 0; i < 3; i++) {
				meanPosition[i] += s.position[i] / count;
			}
		}
		double variance = 0, covariance[3] = {};
		for (size_t n = 0; n < count; n++) {
			const Sample& s = samples[(first + n) % capacity];
			const double t = s.time - time - meanTime;
			variance += t * t;
			for (int i = 0; i < 3; i++) {
				covariance[i] += t * (s.position[i] - meanPosition[i]);
			}
		}
		for (int i = 0; i < 3; i++) {
			velocity[i] = covariance[i] / variance;
		}
	}

	// SteamVR assumes that the velocity stays the same, so tell it the one in the middle of the usual prediction.
	void Predict(double time, const float (&reported)[3]) {
		if (!reportedIsVelocity) {
			for (int i = 0; i < 3; i++) {
				prediction[i] = velocity[i];
				accelerationLead[i] = 0;
			}
			return;
		}
		// The reported velocity has no lag, but the position drifts away from it. That difference changes slowly.
		if (count > 1) {
			const Sample& now = Newest();
			const Sample& last = samples[(first + count - 2) % capacity];
			const double dt = now.time - last.time;
			double difference[3], size = 0;
			for (int i = 0; i < 3; i++) {
				difference[i] = (now.position[i] - last.position[i]) / dt - (now.reported[i] + last.reported[i]) / 2;
				size += difference[i] * difference[i];
			}
			size = std::sqrt(size);
			const double share = (1 - std::exp(-dt / limits.driftTime)) * (size > maxDrift ? maxDrift / size : 1);
			const double keep = std::exp(-dt / limits.driftTime);
			for (int i = 0; i < 3; i++) {
				drift[i] = drift[i] * keep + difference[i] * share;
			}
		}
		PoseAcceleration acceleration;
		for (size_t n = 0; n < count; n++) {
			const Sample& s = samples[(first + n) % capacity];
			if (time - s.time < accelerationWindow + 0.0005) {
				acceleration.Add(s.time, s.reported);
			}
		}
		acceleration.Fit();
		const double* const value = acceleration.value;
		const double size = std::sqrt(value[0] * value[0] + value[1] * value[1] + value[2] * value[2]);
		const double scale = lead * (size > topAcceleration ? topAcceleration / size : 1);
		for (int i = 0; i < 3; i++) {
			accelerationLead[i] = value[i] * scale;
			prediction[i] = reported[i] + limits.driftGain * drift[i] + accelerationLead[i];
		}
	}

	// Follows whether the reported velocity is closer to the measured velocity or to the position. Stays with the last
	// verdict while that is unclear, such as close to the origin.
	void JudgeReported(const float (&position)[3], const float (&reported)[3]) {
		if (!hasVelocity) {
			return;
		}
		constexpr int samplesToJudge = 250;
		judged += judged < samplesToJudge;
		recentToVelocity += (Distance(reported, velocity) - recentToVelocity) / judged;
		recentToPosition += (Distance(reported, position) - recentToPosition) / judged;
		if (judged < samplesToJudge) {
			return;
		}
		if (recentToVelocity < 0.25 * recentToPosition) {
			reportedIsVelocity = true;
		} else if (recentToPosition < 0.25 * recentToVelocity) {
			reportedIsVelocity = false;
		}
	}

	// Logs once what the runtime reports, to tell from a log if this headset and Pimax version have the fault.
	void LogComparison(const float (&position)[3], const float (&reported)[3]) {
		constexpr int samplesToCompare = 5000;
		if (compared >= samplesToCompare) {
			return;
		}
		toVelocity += Distance(reported, velocity) / samplesToCompare;
		toPosition += Distance(reported, position) / samplesToCompare;
		if (++compared == samplesToCompare) {
			DriverLog("Pimax linear velocity of %s: %.3f m/s from the measured velocity, %.3f from the position, so it is %s",
				name, toVelocity, toPosition, toPosition < toVelocity ? "a position (faulty)" : "a velocity");
		}
	}

	const char* name;
	const Limits limits;
	Sample samples[capacity] = {};
	size_t first = 0;
	size_t count = 0;
	double lastCall = 0;
	double drift[3] = {};
	bool hasVelocity = false;
	bool jumpedLast = false;
	bool isFrozen = false;
	bool reportedIsVelocity = false;
	int judged = 0;
	double recentToVelocity = 0;
	double recentToPosition = 0;
	int compared = 0;
	double toVelocity = 0;
	double toPosition = 0;
};
