// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
#include <algorithm>
#include <cmath>

// Takes the jitter out of a controller without making it lag behind the hand.
//
// Pimax moves a controller with its motion sensors and corrects it by the cameras about twenty times a second. Those
// corrections are what jitters: 1 mm and more at a time, even while the hand is still. Movement that the sensors have seen is
// passed through untouched and without delay. Only the rest, which is the corrections, is spread over a moment. That moment is
// longer while the hand is still, where every bit of jitter shows, than while it moves, where the place matters more.
// Corrections tend to go on in the same direction for a tenth of a second. So a part of each is shown at once and the rest
// goes a little too far before it settles, which is closer to the hand without any more jitter.
//
// Pimax has already predicted the pose to the time it was asked for, but the velocities that come with it are from the sensor
// data that this prediction started from, 11 ms earlier on a Dream Air SE. Taking both as belonging to the same moment makes
// all speeding up look like a correction, which then arrives late. So that delay is learned from how the controller turns.
//
// Prediction magnifies the fine vibration of a hand. An average of the last moments predicts nearly as well but magnifies much
// less, so most of the prediction comes from that, plus what the average lags behind. A quick hand never goes straight on, it
// swings around a joint and is about to brake, so it is predicted with a little less than its velocity. The part that Pimax has
// predicted is replaced by the same prediction.
//
// It needs velocities that can be trusted. Without them the position passes through as it is, and the rotation unless the
// controller is almost still.
class PoseNudgeSmoother {
public:
	void Reset() {
		hasLast = false;
		position.Reset();
		rotation.Reset();
		learnTime = 0;
		for (int i = 0; i < 3; i++) {
			averageVelocity[i] = averageTurnRate[i] = earlierVelocity[i] = earlierTurnRate[i] = 0;
			positionOffset[i] = rotationOffset[i] = 0;
		}
	}

	struct Input {
		double time; // of the sample
		double position[3];
		double orientation[4]; // x, y, z, w
		double velocity[3]; // as the sensors see it
		double turnRate[3]; // the same, in the axes of the device
		double turnSpeed; // from the sensors, right even while the axes aren't known
		double velocityTrust; // 0 to 1
		double turnRateTrust;
		double jump[3]; // the part of the position change that something else takes care of
		bool rotationJumped; // the same for the rotation
	};

	// now is the current time on the same clock. The results are in the members below.
	void Update(double now, const Input& input) {
		const double passed = hasLast ? (std::min)((std::max)(now - lastCall, 0.0), maxGap) : 0;
		lastCall = now;
		const double speed = Length(input.velocity), turnSpeed = input.turnSpeed;
		position.Fade(passed, speed);
		rotation.Fade(passed, turnSpeed);

		bool isSame = true;
		for (int i = 0; i < 3; i++) {
			isSame = isSame && input.position[i] == last.position[i];
		}
		for (int i = 0; i < 4; i++) {
			isSame = isSame && input.orientation[i] == last.orientation[i];
		}
		const double dt = input.time - last.time;
		if (hasLast && isSame) {
			// Not a new measurement. The pose is repeated while Pimax considers the controller still, that time is accounted for.
			if (speed == 0 && turnSpeed == 0) {
				last = input;
			}
		} else {
			if (hasLast && dt > 0 && dt < maxGap) {
				double moved[3], turned[3], body[3];
				Turned(last.orientation, input.orientation, body);
				// Until the axes of the sensor are known, at least what turns while it sees next to nothing is a correction.
				const double trust = (std::min)(input.turnRateTrust, last.turnRateTrust);
				LearnDelay(dt, body, input, trust == 1 && !input.rotationJumped);
				const double share = trust + (1 - trust) * (1 - Share((std::max)(turnSpeed, last.turnSpeed), stillTurnSpeed));
				for (int i = 0; i < 3; i++) {
					moved[i] = input.position[i] - last.position[i] - input.jump[i] - Step(last.velocity[i], input.velocity[i], dt);
					body[i] = body[i] * share - Step(last.turnRate[i], input.turnRate[i], dt) * trust;
				}
				Rotate(input.orientation, body, turned);
				position.Take(moved, (std::min)(input.velocityTrust, last.velocityTrust));
				rotation.Take(turned, input.rotationJumped ? 0 : 1);
			}
			if (!hasLast || !(dt > 0 && dt < maxGap)) {
				for (int i = 0; i < 3; i++) {
					averageVelocity[i] = earlierVelocity[i] = input.velocity[i];
					averageTurnRate[i] = earlierTurnRate[i] = input.turnRate[i];
				}
			}
			last = input;
			hasLast = true;
		}

		const double renewed = 1 - std::exp(-passed / positionMix.averageTime);
		const double turnRenewed = 1 - std::exp(-passed / rotationMix.averageTime);
		for (int i = 0; i < 3; i++) {
			averageVelocity[i] += (input.velocity[i] - averageVelocity[i]) * renewed;
			averageTurnRate[i] += (input.turnRate[i] - averageTurnRate[i]) * turnRenewed;
			earlierVelocity[i] += (averageVelocity[i] - earlierVelocity[i]) * renewed;
			earlierTurnRate[i] += (averageTurnRate[i] - earlierTurnRate[i]) * turnRenewed;
		}
		// A trembling hand is as fast as a slowly moving one, but on average it goes nowhere.
		const double share = 1 - (1 - Share(speed, position.limits.calmSpeed)) * (1 - Share(Length(averageVelocity), position.limits.calmAverage));
		const double turnShare =
			1 - (1 - Share(turnSpeed, rotation.limits.calmSpeed)) * (1 - Share(Length(averageTurnRate), rotation.limits.calmAverage));
		double turned[3];
		for (int i = 0; i < 3; i++) {
			const double steady = positionMix.Mix(speed, input.velocity[i], averageVelocity[i], earlierVelocity[i]) * share;
			const double turning = rotationMix.Mix(turnSpeed, input.turnRate[i], averageTurnRate[i], earlierTurnRate[i]) * turnShare;
			velocity[i] = steady + position.drift[i] * share;
			turnRate[i] = turning;
			positionOffset[i] = position.offset[i] + (steady - input.velocity[i]) * delay * input.velocityTrust;
			turned[i] = (turning - input.turnRate[i]) * delay * input.turnRateTrust;
		}
		Rotate(input.orientation, turned, rotationOffset);
		for (int i = 0; i < 3; i++) {
			rotationOffset[i] += rotation.offset[i];
		}
	}

	// How much older the velocities are than the pose, and whether enough was seen to tell.
	double Delay() const {
		return delay;
	}
	bool KnowsDelay() const {
		return learnedSquare > 50 * learnCaution;
	}

	// To add to the position.
	const double (&PositionOffset() const)[3] {
		return positionOffset;
	}

	// Rotation vector in room axes, to turn the orientation by.
	const double (&RotationOffset() const)[3] {
		return rotationOffset;
	}

	// What to extrapolate the pose with. Close to standstill there is nothing to gain by that, it would only magnify tremor.
	double velocity[3] = {};
	double turnRate[3] = {}; // in the axes of the device

private:
	struct Limits {
		double restTime; // seconds to spread a correction over while the device rests
		double restSpeed; // half way between rest and slow movement
		double stillTime; // the same while it hardly moves
		double movingTime; // and while it moves
		double movingSpeed; // half way between the two
		double large; // offsets of this size go away twice as fast
		double largest;
		double driftGain; // how quickly a lasting difference to the sensors is learned, it swings from 0.3 on
		double largestDrift;
		double shownStill; // the part of a small correction that is shown at once while the device is still
		double shownMoving; // and while it moves
		double dampingStill; // of the way back, below 1 it goes too far at first
		double dampingMoving; // firmer while it moves, or single steps would get too large
		double calmSpeed; // below this speed there is less and less prediction
		double calmAverage; // unless the average velocity is above this one
	};
	static constexpr Limits positionLimits = { 0.11, 0.02, 0.075, 0.027, 0.22, 0.17, 0.21, 0.052, 0.3, 0.013, 0.25, 0.5, 0.72, 0.2, 0.1 };
	static constexpr Limits rotationLimits = { 0.047, 0.05, 0.047, 0.039, 2.7, 0.25, 0.31, 0, 0, 0.043, 0.074, 0.47, 0.47, 0.71, 0.2 };
	static constexpr double maxGap = 0.1;
	static constexpr double speedMemory = 0.1; // a hand that has just stopped isn't still yet
	static constexpr double fastestFade = 0.02;
	static constexpr double stillTurnSpeed = 0.1; // rad/s
	static constexpr double learnStep = 0.02; // seconds, longer steps have less noise
	static constexpr double learnChange = 0.1; // rad/s, slower changes say too little
	static constexpr double learnError = 0.05; // rad, more is a tracking correction
	static constexpr double learnMemory = 100; // rad2/s2 of changes, older ones are forgotten
	static constexpr double learnCaution = 0.1; // so many it takes to believe half of the delay
	static constexpr double largestDelay = 0.025;

	// What the velocity to predict with is made of.
	struct VelocityMix {
		double averageTime;
		double currentStill; // how much the current velocity counts while the device is still, more than that shows as jitter
		double currentAdded; // and how much is added to that while it moves
		double currentSpeed; // half of it from here on
		double trend; // how much of what the average lags behind is added
		double shortened; // the part that is left out of quick movement
		double shortenedSpeed; // half of it from here on

		double Mix(double speed, double current, double average, double earlier) const {
			const double currentShare = currentStill + currentAdded * Share(speed, currentSpeed);
			return (average + (current - average) * currentShare + (average - earlier) * trend) *
				(1 - shortened * Share(speed, shortenedSpeed));
		}
	};
	static constexpr VelocityMix positionMix = { 0.026, 0.25, 0.17, 0.3, 1.1, 0.2, 1.4 };
	static constexpr VelocityMix rotationMix = { 0.022, 0.15, 0.8, 1.8, 0.2, 0.08, 5 };

	// The part of the corrections that isn't shown yet.
	struct Part {
		Part(const Limits& limits, double usual) : limits(limits), usual(usual) {
		}

		void Reset() {
			for (int i = 0; i < 3; i++) {
				offset[i] = drift[i] = rate[i] = 0;
			}
			recentSpeed = moving = 0;
		}

		void Fade(double dt, double speed) {
			recentSpeed = (std::max)(speed, recentSpeed * std::exp(-dt / speedMemory));
			moving = Share(recentSpeed, limits.movingSpeed);
			const double size = Length(offset) / limits.large;
			// At rest every bit of jitter shows, but as soon as the hand starts to move the place matters.
			const double awake = Share(recentSpeed, limits.restSpeed), calmPull = (1 - awake) / limits.restTime + awake / limits.stillTime;
			// It starts and ends gently, because a sudden change of speed shows as jitter as well. That is a damped spring.
			const double pull =
				2 * (std::min)(((1 - moving) * calmPull + moving / limits.movingTime) * (1 + size * size), 1 / fastestFade);
			const double damping = limits.dampingStill * (1 - moving) + limits.dampingMoving * moving;
			const double brake = pull * damping, swing = pull * std::sqrt(1 - damping * damping);
			const double keep = std::exp(-dt * brake), cosine = std::cos(swing * dt), sine = std::sin(swing * dt) / swing;
			for (int i = 0; i < 3; i++) {
				const double before = offset[i];
				offset[i] = (before * (cosine + brake * sine) + rate[i] * sine) * keep + drift[i] * dt;
				rate[i] = (rate[i] * (cosine - brake * sine) - before * pull * pull * sine) * keep;
				drift[i] -= offset[i] * limits.driftGain * pull * pull * dt;
			}
			Limit(drift, limits.largestDrift);
		}

		void Take(const double (&correction)[3], double trust) {
			// A large one would show as a jump.
			const double size = Length(correction) / usual;
			const double shown = (limits.shownStill * (1 - moving) + limits.shownMoving * moving) / (1 + size * size);
			for (int i = 0; i < 3; i++) {
				offset[i] -= correction[i] * trust * (1 - shown);
			}
			Limit(offset, limits.largest);
		}

		const Limits& limits;
		double offset[3] = {};
		double rate[3] = {}; // of the offset
		double drift[3] = {};
		const double usual; // corrections up to about this size are common
		double recentSpeed = 0;
		double moving = 0; // 0 to 1
	};

	// How far a pose moves between two samples, going by the velocities that came with them.
	double Step(double before, double after, double dt) const {
		return (before + after) / 2 * dt + (after - before) * delay;
	}

	// Compares how far the controller has turned with what the sensor said. The difference grows with the change of the turn
	// rate, and by how much is the delay.
	void LearnDelay(double dt, const double (&turned)[3], const Input& input, bool isUsable) {
		if (!isUsable) {
			learnTime = 0;
			return;
		}
		if (learnTime == 0) {
			for (int i = 0; i < 3; i++) {
				learnTurned[i] = 0;
				learnStart[i] = last.turnRate[i];
			}
		}
		learnTime += dt;
		for (int i = 0; i < 3; i++) {
			learnTurned[i] += turned[i] - (input.turnRate[i] + last.turnRate[i]) / 2 * dt;
		}
		if (learnTime < learnStep) {
			return;
		}
		learnTime = 0;
		double change[3], product = 0;
		for (int i = 0; i < 3; i++) {
			change[i] = input.turnRate[i] - learnStart[i];
			product += change[i] * learnTurned[i];
		}
		const double square = Length(change) * Length(change);
		if (square < learnChange * learnChange || Length(learnTurned) > learnError) {
			return;
		}
		const double keep = (std::max)(0.0, 1 - square / learnMemory);
		learnedProduct = learnedProduct * keep + product;
		learnedSquare = learnedSquare * keep + square;
		delay = (std::min)((std::max)(learnedProduct / (learnedSquare + learnCaution), 0.0), largestDelay);
	}

	static double Length(const double (&v)[3]) {
		return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
	}

	static void Limit(double (&v)[3], double largest) {
		const double length = Length(v);
		if (length > largest) {
			for (double& component : v) {
				component *= largest / length;
			}
		}
	}

	// 0 for standstill, half at the given speed and 1 far above it.
	static double Share(double speed, double half) {
		return speed * speed / (speed * speed + half * half);
	}

	// The rotation vector from a to b, in the axes of the device.
	static void Turned(const double (&a)[4], const double (&b)[4], double (&result)[3]) {
		const double x = a[3] * b[0] - a[0] * b[3] - a[1] * b[2] + a[2] * b[1];
		const double y = a[3] * b[1] + a[0] * b[2] - a[1] * b[3] - a[2] * b[0];
		const double z = a[3] * b[2] - a[0] * b[1] + a[1] * b[0] - a[2] * b[3];
		const double w = a[3] * b[3] + a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
		const double sine = std::sqrt(x * x + y * y + z * z), sign = w < 0 ? -1 : 1;
		const double scale = sign * (sine > 1e-12 ? 2 * std::atan2(sine, sign * w) / sine : 2);
		result[0] = x * scale;
		result[1] = y * scale;
		result[2] = z * scale;
	}

	static void Rotate(const double (&q)[4], const double (&v)[3], double (&result)[3]) {
		const double t[3] = { 2 * (q[1] * v[2] - q[2] * v[1]), 2 * (q[2] * v[0] - q[0] * v[2]), 2 * (q[0] * v[1] - q[1] * v[0]) };
		result[0] = v[0] + q[3] * t[0] + q[1] * t[2] - q[2] * t[1];
		result[1] = v[1] + q[3] * t[1] + q[2] * t[0] - q[0] * t[2];
		result[2] = v[2] + q[3] * t[2] + q[0] * t[1] - q[1] * t[0];
	}

	double positionOffset[3] = {};
	double rotationOffset[3] = {};
	double delay = 0; // how much older the velocities are than the pose, it stays the same when tracking is lost
	double learnedProduct = 0;
	double learnedSquare = 0;
	double learnTime = 0;
	double learnTurned[3] = {};
	double learnStart[3] = {};
	double averageVelocity[3] = {};
	double earlierVelocity[3] = {}; // the average of the average
	double averageTurnRate[3] = {};
	double earlierTurnRate[3] = {};
	Part position{ positionLimits, 0.003 };
	Part rotation{ rotationLimits, 0.017 };
	Input last = {};
	bool hasLast = false;
	double lastCall = 0;
};
