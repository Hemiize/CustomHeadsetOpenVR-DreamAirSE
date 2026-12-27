// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
#include "PoseFilterWeights.h"
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <iterator>

// Finds the pose and velocity that predict best and jitter least.
//
// Pimax moves a device with its motion sensors and corrects it by the cameras. The corrections are most of the jitter, but they
// are also right on average. How much of each to show, and when, depends on how old it is and how fast the device moves. The
// same is true for how the velocity goes on. All of that is in the weights, which were fitted to hours of normal use: against
// the path that the device took as seen afterwards, for predictions of 12 to 60 ms, with a penalty for every change of the error
// from one frame to the next and for trailing behind the movement.
//
// It only adds up differences to the last 0.3 seconds, so after that time nothing of an error is left.
//
// For the controllers a small neural network adjusts the weights to how the last moments went: how quickly the device moved and
// how large the corrections were at which time. It only chooses weights, it never adds anything of its own, so without movement
// and without corrections nothing happens.
template <const auto& weights, auto network = nullptr>
class PoseFilter {
public:
	void Reset() {
		count = 0;
		recentSpeed = 0;
		for (int i = 0; i < 3; i++) {
			corrected[i] = 0;
		}
		Clear();
	}

	// correction is what the pose has moved since the last call besides what the velocity explains, see Expected(). velocity is
	// the reported one. What to add to the pose and to the velocity is in the members below, the part that comes from the
	// corrections and the part that comes from the velocity. For a rotation they have different axes.
	void Update(double time, const double (&correction)[3], const double (&velocity)[3]) {
		if (count > 0 && !(time > Newest().time && time - Newest().time < maxGap)) {
			if (time == Newest().time) {
				return;
			}
			Reset();
		}
		const double passed = count > 0 ? time - Newest().time : 0;
		first = count == capacity ? (first + 1) % capacity : first;
		count = (std::min)(count + 1, capacity);
		Sample& now = samples[(first + count - 1) % capacity];
		now.time = time;
		for (int i = 0; i < 3; i++) {
			now.corrected[i] = corrected[i] += correction[i];
			now.velocity[i] = velocity[i];
		}
		const double speed = std::sqrt(velocity[0] * velocity[0] + velocity[1] * velocity[1] + velocity[2] * velocity[2]);
		recentSpeed = (std::max)(speed, recentSpeed * std::exp(-passed / speedMemory));

		double terms[size][3];
		Sample then;
		for (int n = 0, from = count - 1; n < weights.corrections; n++) {
			Find(time - weights.correctionLag[n], from, then);
			for (int i = 0; i < 3; i++) {
				terms[n][i] = now.corrected[i] - then.corrected[i];
			}
		}
		for (int n = 0, from = count - 1; n < weights.rates; n++) {
			Find(time - weights.rateLag[n], from, then);
			for (int i = 0; i < 3; i++) {
				terms[weights.corrections + n][i] = now.velocity[i] - then.velocity[i];
			}
		}
		for (int i = 0; i < 3; i++) {
			terms[size - 1][i] = velocity[i];
		}
		Clear();

		double changeToOffset[size] = {}, changeToRate[size] = {};
		if constexpr (network != nullptr) {
			AskNetwork(time, changeToOffset, changeToRate);
		}
		int k = 0;
		while (k < weights.speeds - 2 && recentSpeed > weights.speed[k + 1]) {
			k++;
		}
		const double ratio = (std::max)(recentSpeed, weights.speed[0]) / weights.speed[k];
		const double share = (std::min)(std::log(ratio) / std::log(weights.speed[k + 1] / weights.speed[k]), 1.0);
		for (int n = 0; n < size; n++) {
			const double toOffset = weights.offset[k][n] * (1 - share) + weights.offset[k + 1][n] * share + changeToOffset[n];
			const double toRate = weights.rate[k][n] * (1 - share) + weights.rate[k + 1][n] * share + changeToRate[n];
			Part& part = n < weights.corrections ? byCorrections : byVelocity;
			for (int i = 0; i < 3; i++) {
				part.offset[i] += toOffset * terms[n][i];
				part.rate[i] += toRate * terms[n][i];
			}
		}
	}

	// How far the velocities say that the device has moved between two samples.
	static double Expected(double before, double after, double dt) {
		return (before + after) / 2 * dt + (after - before) * weights.delay;
	}

	// The highest of the last moments.
	double Speed() const {
		return recentSpeed;
	}

	// How quickly the velocity changes.
	void Acceleration(double (&result)[3]) const {
		constexpr double window = 0.03;
		result[0] = result[1] = result[2] = 0;
		if (count == 0) {
			return;
		}
		const Sample& now = Newest();
		Sample then;
		int from = count - 1;
		Find(now.time - window, from, then);
		for (int i = 0; i < 3; i++) {
			result[i] = (now.velocity[i] - then.velocity[i]) / window;
		}
	}

	struct Part {
		double offset[3] = {}; // to the pose
		double rate[3] = {}; // to the velocity
	};
	Part byCorrections;
	Part byVelocity;

private:
	static constexpr int size = weights.corrections + weights.rates + 1;
	static constexpr int capacity = 256; // half a second
	static constexpr double maxGap = 0.1;
	static constexpr double speedMemory = 0.1;

	struct Sample {
		double time;
		double corrected[3]; // the sum of all corrections
		double velocity[3];
	};

	// How much to change the weights by.
	void AskNetwork(double time, double (&toOffset)[size], double (&toRate)[size]) const {
		static constexpr double speedLags[] = { 0, 0.008, 0.02, 0.024, 0.05, 0.06, 0.12, 0.25 };
		static constexpr double correctionLags[] = { 0, 0.006, 0.012, 0.02, 0.03, 0.042, 0.056, 0.06, 0.19 };
		static constexpr int windows[][2] = { { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 4 }, { 4, 5 }, { 5, 6 }, { 0, 7 }, { 7, 8 } };
		Sample speeds[std::size(speedLags)], moments[std::size(correctionLags)];
		for (int n = 0, from = count - 1; n < (int)std::size(speedLags); n++) {
			Find(time - speedLags[n], from, speeds[n]);
		}
		for (int n = 0, from = count - 1; n < (int)std::size(correctionLags); n++) {
			Find(time - correctionLags[n], from, moments[n]);
		}
		const auto size3 = [](const double (&a)[3], const double (&b)[3], double scale) {
			const double x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2];
			return std::sqrt(x * x + y * y + z * z) / scale;
		};
		const double nothing[3] = {};
		const auto& now = speeds[0].velocity;
		constexpr double speedScale = network->speedScale;

		constexpr int inputs = network->inputs, hidden = network->hidden;
		double input[inputs];
		int i = 0;
		for (int n : { 0, 2, 4, 6, 7 }) {
			input[i++] = std::log(size3(speeds[n].velocity, nothing, speedScale) + 0.04);
		}
		input[i++] = std::log(recentSpeed / speedScale + 0.04);
		for (int n : { 1, 3, 5 }) {
			input[i++] = std::log(size3(now, speeds[n].velocity, speedScale) + 0.04);
		}
		for (const auto& window : windows) {
			input[i++] = std::log(size3(moments[window[0]].corrected, moments[window[1]].corrected, network->correctionScale) + 0.1);
		}
		for (int n : { 3, 5 }) { // whether it speeds up or brakes
			double product = 0;
			for (int axis = 0; axis < 3; axis++) {
				product += now[axis] * (now[axis] - speeds[n].velocity[axis]) / (speedScale * speedScale);
			}
			input[i++] = product / (size3(now, nothing, speedScale) * size3(now, speeds[n].velocity, speedScale) + 0.01);
		}
		static_assert(inputs == 5 + 1 + 3 + 8 + 2);

		double normal[inputs], first[hidden], second[hidden];
		for (int n = 0; n < inputs; n++) {
			normal[n] = std::clamp((input[n] - network->mean[n]) * network->scale[n], -4.0, 4.0);
		}
		for (int h = 0; h < hidden; h++) {
			first[h] = std::tanh(Sum(network->first[h], normal) + network->firstBias[h]);
		}
		for (int h = 0; h < hidden; h++) {
			second[h] = std::tanh(Sum(network->second[h], first) + network->secondBias[h]);
		}
		for (int n = 0; n < size; n++) {
			toOffset[n] = Sum(network->offset[n], second) + network->offsetBias[n];
			toRate[n] = Sum(network->rate[n], second) + network->rateBias[n];
		}
	}

	template <size_t n>
	static double Sum(const double (&a)[n], const double (&b)[n]) {
		double sum = 0;
		for (size_t i = 0; i < n; i++) {
			sum += a[i] * b[i];
		}
		return sum;
	}

	void Clear() {
		byCorrections = byVelocity = {};
	}

	const Sample& Newest() const {
		return samples[(first + count - 1) % capacity];
	}

	// What it was at some time, or at the start. Goes on searching backwards from the last place.
	void Find(double time, int& from, Sample& result) const {
		while (from > 0 && samples[(first + from) % capacity].time > time) {
			from--;
		}
		const Sample& a = samples[(first + from) % capacity];
		if (from == count - 1 || a.time >= time) {
			result = a;
			return;
		}
		const Sample& b = samples[(first + from + 1) % capacity];
		const double share = (time - a.time) / (b.time - a.time);
		for (int i = 0; i < 3; i++) {
			result.corrected[i] = a.corrected[i] + (b.corrected[i] - a.corrected[i]) * share;
			result.velocity[i] = a.velocity[i] + (b.velocity[i] - a.velocity[i]) * share;
		}
	}

	Sample samples[capacity] = {};
	int first = 0;
	int count = 0;
	double corrected[3] = {};
	double recentSpeed = 0;
};

// Both filters of a device.
template <const auto& positionWeights, const auto& rotationWeights, auto positionNetwork = nullptr,
	auto rotationNetwork = nullptr>
class PoseFilters {
public:
	struct Limits {
		double usual; // meters, much larger corrections are kept back at first and glide in
		double usualTime; // seconds, what the device moves in this time is added, quick movement needs larger corrections
		double usualTurn; // the same in radians
		double step; // an even larger correction is shown at once, for that there is something else or nothing at all
		double turn;
		double offset; // the most that is ever added to the position
		double turnOffset; // and to the orientation
		double strength; // how much of what the weights add to the position to use, less is more accurate but jitters more
		double quick; // m/s, from here to twice of it the weights fade out, there was too little of that to learn from
		double quickTurn; // rad/s
		bool staysWhenQuick; // whether to only spread the large corrections then, instead of leaving the position to something else
	};

	explicit PoseFilters(const Limits& limits) : limits(limits) {
	}

	void Reset() {
		position.Reset();
		rotation.Reset();
		held = heldTurn = {};
		hasLast = false;
		share = turnShare = usable = turnUsable = 0;
		for (int i = 0; i < 3; i++) {
			offset[i] = turnOffset[i] = velocity[i] = turnRate[i] = 0;
		}
	}

	struct Input {
		double time;
		double position[3];
		double orientation[4]; // x, y, z, w
		double velocity[3];
		double turnRate[3]; // in the axes of the device
		double jump[3]; // the part of the position change that something else takes care of
		bool rotationJumped; // the same for the rotation
	};

	// The last two are whether the velocity and the turn rate are known to be what the weights were made for.
	void Update(const Input& input, bool isUsable, bool isTurnUsable) {
		if (!IsFinite(input)) { // it would never leave the sums again
			Reset();
			return;
		}
		const double dt = hasLast ? input.time - last.time : 0;
		if (hasLast && dt == 0) {
			return;
		}
		double moved[3] = {}, turned[3] = {};
		if (dt > 0 && dt < longestStep) {
			double body[3];
			Turned(last.orientation, input.orientation, body);
			for (int i = 0; i < 3; i++) {
				moved[i] = input.position[i] - last.position[i] - input.jump[i] -
					position.Expected(last.velocity[i], input.velocity[i], dt);
				body[i] -= rotation.Expected(last.turnRate[i], input.turnRate[i], dt);
			}
			// The corrections of the orientation stay the same in the room, not on the device.
			Rotate(input.orientation, 1, body, turned);
			if (Length(moved) > limits.step) {
				moved[0] = moved[1] = moved[2] = 0;
			}
			if (input.rotationJumped || Length(turned) > limits.turn) {
				turned[0] = turned[1] = turned[2] = 0;
			}
		}
		Hold(moved, limits.usual + limits.usualTime * position.Speed(), dt, held);
		Hold(turned, limits.usualTurn, dt, heldTurn);
		position.Update(input.time, moved, input.velocity);
		rotation.Update(input.time, turned, input.turnRate);
		const double passed = (std::min)((std::max)(dt, 0.0), longestStep);
		Fade(usable, isUsable, passed);
		Fade(turnUsable, isTurnUsable, passed);
		const double slow = std::clamp(2 - position.Speed() / limits.quick, 0.0, 1.0);
		const double learned = limits.staysWhenQuick ? slow : 1;
		share = limits.staysWhenQuick ? usable : usable * slow;
		turnShare = turnUsable * std::clamp(2 - rotation.Speed() / limits.quickTurn, 0.0, 1.0);
		last = input;
		hasLast = true;

		double rate[3], acceleration[3];
		position.Acceleration(acceleration);
		Rotate(input.orientation, 1, rotation.byVelocity.offset, turnOffset);
		Rotate(input.orientation, -1, rotation.byCorrections.rate, rate);
		for (int i = 0; i < 3; i++) {
			offset[i] = (position.byCorrections.offset[i] + position.byVelocity.offset[i]) * learned * limits.strength + held.offset[i];
			velocity[i] = input.velocity[i] + (position.byCorrections.rate[i] + position.byVelocity.rate[i]) * learned +
				acceleration[i] * quickLead * (1 - learned);
			turnOffset[i] += rotation.byCorrections.offset[i] + heldTurn.offset[i];
			turnRate[i] = input.turnRate[i] + rate[i] + rotation.byVelocity.rate[i];
		}
		Limit(offset, limits.offset);
		Limit(turnOffset, limits.turnOffset);
	}

	// How much of the results to use, 0 to 1. They fade in and out.
	double share = 0; // of offset and velocity
	double turnShare = 0; // of turnOffset and turnRate
	double offset[3] = {}; // to add to the position
	double turnOffset[3] = {}; // rotation vector in room axes, to turn the orientation by
	double velocity[3] = {}; // to extrapolate the pose with
	double turnRate[3] = {}; // the same, in the axes of the device

private:
	static constexpr double longestStep = 0.03; // after a longer pause the velocities don't explain the movement anymore
	static constexpr double fadeInTime = 0.5;
	static constexpr double fadeOutTime = 0.05;
	static constexpr double holdTime = 0.035;
	static constexpr double quickLead = 0.013; // half of what it would take if the acceleration stayed the same

	struct Held {
		double offset[3] = {};
		double rate[3] = {};
	};

	// Takes most of a large correction out of step. It comes back gently, that is a damped spring.
	static void Hold(double (&step)[3], double usual, double dt, Held& held) {
		constexpr double pull = 2 / holdTime;
		const double passed = (std::max)(dt, 0.0), keep = std::exp(-passed * pull);
		const double size = Length(step) / usual, shown = 1 / (1 + size * size);
		for (int i = 0; i < 3; i++) {
			const double push = held.rate[i] + held.offset[i] * pull;
			held.offset[i] = (held.offset[i] + push * passed) * keep - step[i] * (1 - shown);
			held.rate[i] = (held.rate[i] - push * pull * passed) * keep;
			step[i] *= shown;
		}
	}

	static void Fade(double& share, bool in, double passed) {
		share = in ? (std::min)(share + passed / fadeInTime, 1.0) : (std::max)(share - passed / fadeOutTime, 0.0);
	}

	static bool IsFinite(const Input& input) {
		double sum = input.time + input.orientation[3];
		for (int i = 0; i < 3; i++) {
			sum += input.position[i] + input.orientation[i] + input.velocity[i] + input.turnRate[i] + input.jump[i];
		}
		return std::isfinite(sum);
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

	// From the axes of the device to those of the room, or back if direction is -1.
	static void Rotate(const double (&q)[4], double direction, const double (&v)[3], double (&result)[3]) {
		const double a[3] = { direction * q[0], direction * q[1], direction * q[2] };
		const double t[3] = { 2 * (a[1] * v[2] - a[2] * v[1]), 2 * (a[2] * v[0] - a[0] * v[2]), 2 * (a[0] * v[1] - a[1] * v[0]) };
		result[0] = v[0] + q[3] * t[0] + a[1] * t[2] - a[2] * t[1];
		result[1] = v[1] + q[3] * t[1] + a[2] * t[0] - a[0] * t[2];
		result[2] = v[2] + q[3] * t[2] + a[0] * t[1] - a[1] * t[0];
	}

	const Limits limits;
	PoseFilter<positionWeights, positionNetwork> position;
	PoseFilter<rotationWeights, rotationNetwork> rotation;
	Held held;
	Held heldTurn;
	double usable = 0;
	double turnUsable = 0;
	Input last = {};
	bool hasLast = false;
};

class HeadFilter : public PoseFilters<headPosition, headRotation> {
public:
	// In 3.7 hours it added 10.5 mm and 2.1 degrees at most, and 1.2 mm and 0.2 degrees or less in 99 % of the time.
	HeadFilter() : PoseFilters({ 0.01, 0, 0.02, 0.01, 0.02, 0.012, 0.04, 1, 1, 3, false }) {
	}
};

class HandFilter : public PoseFilters<handPosition, handRotation, &handPositionNetwork, &handRotationNetwork> {
public:
	HandFilter() : PoseFilters({ 0.004, 0.01, 0.02, 0.06, 0.1, 0.17, 0.25, 0.85, 1.2, 6, true }) {
	}

	// The weights are only right for velocities that are about as old as those of a Dream Air SE, 15 ms.
	static bool Fits(double delay) {
		return delay > 0.009 && delay < 0.022;
	}
};
