// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
#include "../Driver/DriverLog.h"
#include "PoseAcceleration.h"
#include <cmath>
#include <cstddef>

// Estimates angular velocity, in the device's own axes as SteamVR wants it, from successive orientations.
//
// pvrPoseStatef::AngularVelocity can't be used for that. The runtime takes it from the motion sensor, in the sensor's axes,
// and never applies the angle the sensor is mounted at. On top of that it turns the vector by the yaw of every recenter, as if
// it were in room axes. So nodding is reported as tilting after a recenter by 90 degrees, and backwards after 180 degrees.
// Turning a vector doesn't change its length though, so the reported speed is right and is used to keep the estimate in check.
//
// The sensor has no lag, unlike a rate measured over several orientations. So the rotation between the two is learned while
// the device turns, and once it is known the reported rate is used with that rotation undone. It also gives a usable
// acceleration. Whenever the two rates disagree, such as after a recenter, the measured one is used until it is learned again.
class PoseTurnRate {
public:
	explicit PoseTurnRate(const char* name) : name(name) {
	}

	void Reset() {
		count = 0;
		correctedLast = false;
		velocity[0] = velocity[1] = velocity[2] = 0;
		current[0] = current[1] = current[2] = 0;
		sensorShare = 0;
	}

	// time is the time of the sample on the PVR clock, orientation is x, y, z, w.
	void Update(double time, const float (&orientation)[4], const float (&reported)[3]) {
		Quaternion q = { orientation[0], orientation[1], orientation[2], orientation[3] };
		const double length = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
		if (!(length > 0.5)) {
			Reset();
			return;
		}
		q = { q.x / length, q.y / length, q.z / length, q.w / length };
		const double reportedSpeed = Length(reported);
		const Vector sensor = { reported[0], reported[1], reported[2] };

		if (count > 0) {
			const Sample last = Newest();
			const double dt = time - last.time;
			if (dt == 0) {
				return;
			}
			if (dt < 0 || dt > maxGap) {
				Reset();
			} else {
				const Vector step = RotationVector(Multiply(Conjugate(last.orientation), q));
				const double angle = Length(step);
				if (angle < sameAngle) {
					// Pimax repeats the pose of a controller that it considers still, and of a device it has lost.
					if (reportedSpeed == 0 || time - lastChange > maxHold) {
						Reset();
						Add(time, q, sensor);
					}
					return;
				}
				// The reported speed tells turning and tracking corrections apart. Without one, go by what is possible at all.
				const double fastest = reportedSpeed > 0 ? 1.5 * reportedSpeed : 40;
				const bool corrected = angle > correctionAngle + fastest * dt + 100 * dt * dt;
				if (corrected && angle > recenterAngle) {
					// A recenter changes the axes of the reported rate as well.
					mismatch = 1;
					learned = 0;
				}
				if (corrected && correctedLast) {
					// Twice in a row is movement after all.
					Reset();
				} else if (corrected) {
					// Tracking was corrected or the playspace was recentered. That is not movement, so turn the history along.
					const Vector expectedStep = { velocity[0] * dt, velocity[1] * dt, velocity[2] * dt };
					const Quaternion expected = Multiply(last.orientation, FromRotationVector(expectedStep));
					const Quaternion correction = Multiply(q, Conjugate(expected));
					for (size_t n = 0; n < count; n++) {
						Quaternion& sample = samples[(first + n) % capacity].orientation;
						sample = Multiply(correction, sample);
					}
				}
				correctedLast = corrected && count > 0;
			}
		}

		Add(time, q, sensor);
		lastChange = time;
		// Always keep enough for a velocity, so it also works when poses arrive slower than the window or pause.
		while (count > 2 && time - samples[first].time > window && time - samples[(first + 1) % capacity].time >= minSpan) {
			first = (first + 1) % capacity;
			count--;
		}
		Fit(time, q);

		// A correction that is too small to notice must not look like quick turning.
		const double speed = Length(velocity);
		if (reportedSpeed > 0 && speed > reportedSpeed + speedMargin) {
			for (double& component : velocity) {
				component *= (reportedSpeed + speedMargin) / speed;
			}
		}
		LogComparison(reported);
		for (int i = 0; i < 3; i++) {
			current[i] = velocity[i];
		}
		UseSensor(time);
	}

	// The turn rate to extrapolate the orientation with.
	double velocity[3] = {};
	// The turn rate at the time of the last sample.
	double current[3] = {};
	// How much of that comes from the sensor and not from the orientations, 0 to 1.
	double sensorShare = 0;

private:
	struct Quaternion {
		double x, y, z, w;
	};
	struct Vector {
		double values[3];
		double operator[](size_t i) const {
			return values[i];
		}
	};
	struct Sample {
		double time;
		Quaternion orientation;
		Vector sensor; // the reported rate
	};

	// Measured on a recording of a real headset, shorter windows have more noise and longer ones lag behind.
	static constexpr double window = 0.014;
	static constexpr double minSpan = 0.0035;
	static constexpr double maxGap = 0.1;
	static constexpr double maxHold = 0.02;
	static constexpr double sameAngle = 1e-7;
	static constexpr double correctionAngle = 0.0035; // 0.2 degrees
	static constexpr double speedMargin = 0.06; // more than the bias of the sensor
	static constexpr double recenterAngle = 0.09; // 5 degrees
	// SteamVR assumes that the turn rate stays the same, so tell it the one in the middle of the usual prediction.
	static constexpr double lead = 0.010;
	static constexpr double accelerationWindow = 0.010;
	static constexpr double softAcceleration = 100; // rad/s2, quicker changes don't last
	static constexpr double learningSpeed = 0.5; // rad/s, slower turning says too little about the axis
	static constexpr double learningTime = 3.0; // seconds of turning
	static constexpr double maxStep = 0.2;
	static constexpr double relearnTime = 0.3;
	static constexpr double mismatchTime = 0.1;
	static constexpr double measuredNoise = 0.25; // rad/s
	static constexpr double goodMismatch = 0.15; // relative to the speed, about 9 degrees
	static constexpr double badMismatch = 0.3;
	static constexpr size_t capacity = 32;

	static Quaternion Conjugate(const Quaternion& q) {
		return { -q.x, -q.y, -q.z, q.w };
	}

	static Quaternion Multiply(const Quaternion& a, const Quaternion& b) {
		return {
			a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
			a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
			a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
			a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z };
	}

	static Vector RotationVector(const Quaternion& q) {
		const double sine = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
		const double sign = q.w < 0 ? -1 : 1;
		const double scale = sine > 1e-12 ? 2 * std::atan2(sine, sign * q.w) / sine : 2;
		return { { sign * q.x * scale, sign * q.y * scale, sign * q.z * scale } };
	}

	static Quaternion FromRotationVector(const Vector& v) {
		const double angle = Length(v);
		const double scale = angle > 1e-9 ? std::sin(angle / 2) / angle : 0.5;
		return { v[0] * scale, v[1] * scale, v[2] * scale, std::cos(angle / 2) };
	}

	static Vector Rotate(const Quaternion& q, const Vector& v) {
		const Quaternion r = Multiply(Multiply(q, { v[0], v[1], v[2], 0 }), Conjugate(q));
		return { r.x, r.y, r.z };
	}

	// The smallest rotation that takes the direction of a to that of b.
	static Quaternion Between(const Vector& a, const Vector& b) {
		const double scale = Length(a) * Length(b);
		Quaternion q = { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0],
			scale + a[0] * b[0] + a[1] * b[1] + a[2] * b[2] };
		const double length = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
		if (!(length > 1e-6 * scale)) {
			// Opposite directions. The usual reason is a recenter by 180 degrees, which is a turn about the vertical axis.
			return { 0, 1, 0, 0 };
		}
		return { q.x / length, q.y / length, q.z / length, q.w / length };
	}

	template<typename T>
	static double Length(const T& v) {
		return std::sqrt(double(v[0]) * v[0] + double(v[1]) * v[1] + double(v[2]) * v[2]);
	}

	const Sample& Newest() const {
		return samples[(first + count - 1) % capacity];
	}

	void Add(double time, const Quaternion& q, const Vector& sensor) {
		samples[(first + count) % capacity] = { time, q, sensor };
		if (count < capacity) {
			count++;
		} else {
			first = (first + 1) % capacity;
		}
	}

	// Least squares slope of the rotation over the window, as seen from the newest orientation.
	void Fit(double time, const Quaternion& newest) {
		velocity[0] = velocity[1] = velocity[2] = 0;
		if (count < 2 || time - samples[first].time < minSpan) {
			return;
		}
		double meanTime = 0;
		for (size_t n = 0; n < count; n++) {
			meanTime += (samples[(first + n) % capacity].time - time) / count;
		}
		double variance = 0;
		for (size_t n = 0; n < count; n++) {
			const Sample& s = samples[(first + n) % capacity];
			const double t = s.time - time - meanTime;
			const Vector turned = RotationVector(Multiply(Conjugate(newest), s.orientation));
			variance += t * t;
			for (int i = 0; i < 3; i++) {
				velocity[i] += t * turned[i];
			}
		}
		for (double& component : velocity) {
			component /= variance;
		}
	}

	// Finds the rotation that fits all pairs of rates best, by one step of Newton's method for every new pair.
	void Learn(const Vector& sensor, const Vector& measured, double dt) {
		if (mismatch > badMismatch && learned > relearnTime) {
			// It was wrong or has changed.
			learned = 0;
		}
		if (learned == 0) {
			for (auto& row : pairs) {
				row[0] = row[1] = row[2] = 0;
			}
			axes = Normalize(Multiply(Between(Rotate(axes, sensor), measured), axes));
		}
		learned += dt;
		const double keep = 1 - dt / learningTime;
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				pairs[i][j] = pairs[i][j] * keep + sensor[i] * measured[j] * dt;
			}
		}
		// The same with the rotation so far applied to the sensor.
		double s[3][3];
		for (int j = 0; j < 3; j++) {
			const Vector column = Rotate(axes, { pairs[0][j], pairs[1][j], pairs[2][j] });
			for (int i = 0; i < 3; i++) {
				s[i][j] = column[i];
			}
		}
		const double trace = s[0][0] + s[1][1] + s[2][2];
		if (!(trace > 0)) {
			return;
		}
		const Vector error = { s[1][2] - s[2][1], s[2][0] - s[0][2], s[0][1] - s[1][0] };
		// Turning about a single axis tells nothing about rotations around that axis, the extra keeps those as they are.
		const double diagonal = trace * 1.002;
		const double a = diagonal - s[0][0], b = diagonal - s[1][1], c = diagonal - s[2][2];
		const double d = -(s[0][1] + s[1][0]) / 2, e = -(s[0][2] + s[2][0]) / 2, f = -(s[1][2] + s[2][1]) / 2;
		const double determinant = a * (b * c - f * f) - d * (d * c - f * e) + e * (d * f - b * e);
		if (!(determinant > 1e-9 * trace * trace * trace)) {
			return;
		}
		Vector step = {
			((b * c - f * f) * error[0] + (e * f - d * c) * error[1] + (d * f - b * e) * error[2]) / determinant,
			((e * f - d * c) * error[0] + (a * c - e * e) * error[1] + (d * e - a * f) * error[2]) / determinant,
			((d * f - b * e) * error[0] + (d * e - a * f) * error[1] + (a * b - d * d) * error[2]) / determinant };
		const double angle = Length(step);
		for (double& component : step.values) {
			component *= angle > maxStep ? maxStep / angle : 1;
		}
		axes = Normalize(Multiply(FromRotationVector(step), axes));
	}

	static Quaternion Normalize(const Quaternion& q) {
		const double length = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
		return { q.x / length, q.y / length, q.z / length, q.w / length };
	}

	// Replaces the measured rate with the one of the sensor, if the rotation between them is known.
	void UseSensor(double time) {
		sensorShare = 0;
		if (count < 2 || time - samples[first].time < minSpan) {
			return;
		}
		// The measured rate is an average over the window, so compare it with the same of the sensor.
		Vector average = {};
		for (size_t n = 0; n < count; n++) {
			for (int i = 0; i < 3; i++) {
				average.values[i] += samples[(first + n) % capacity].sensor[i] / count;
			}
		}
		const Vector measured = { velocity[0], velocity[1], velocity[2] };
		const double speed = Length(measured), sensorSpeed = Length(average);
		const double dt = time - samples[(first + count - 2) % capacity].time;
		if (speed > learningSpeed && sensorSpeed > learningSpeed && dt < maxHold) {
			Learn(average, measured, dt);
			const Vector turned = Rotate(axes, average);
			const Vector d = { turned[0] - measured[0], turned[1] - measured[1], turned[2] - measured[2] };
			// Tracking corrections disturb the measured rate, and at low speed that looks like a lot.
			const double beyond = Length(d) - measuredNoise;
			const double now = beyond > 0 ? beyond / sensorSpeed : 0;
			mismatch += ((now < 1 ? now : 1) - mismatch) * (dt < mismatchTime ? dt / mismatchTime : 1);
		}
		double trust = (badMismatch - mismatch) / (badMismatch - goodMismatch);
		trust = trust < 0 ? 0 : trust > 1 ? 1 : trust;
		if (trust == 0) {
			return;
		}

		PoseAcceleration acceleration;
		for (size_t n = 0; n < count; n++) {
			const Sample& s = samples[(first + n) % capacity];
			if (time - s.time < accelerationWindow + 0.0005) {
				acceleration.Add(s.time, s.sensor.values);
			}
		}
		acceleration.Fit();
		Vector ahead = Newest().sensor;
		const double size = Length(acceleration.value) / softAcceleration;
		const double scale = lead / std::sqrt(1 + size * size);
		for (int i = 0; i < 3; i++) {
			ahead.values[i] += acceleration.value[i] * scale;
		}
		sensorShare = trust;
		const Vector turned = Rotate(axes, ahead), turning = Rotate(axes, Newest().sensor);
		for (int i = 0; i < 3; i++) {
			current[i] += trust * (turning[i] - velocity[i]);
			velocity[i] += trust * (turned[i] - velocity[i]);
		}
	}

	// Logs once how far the reported axis of rotation is off on this headset, to tell from a log what this was good for.
	void LogComparison(const float (&reported)[3]) {
		constexpr int samplesToCompare = 1000;
		const double speed = Length(velocity), reportedSpeed = Length(reported);
		if (compared >= samplesToCompare || speed < 0.5 || reportedSpeed < 0.5) {
			return;
		}
		const double cosine =
			(velocity[0] * reported[0] + velocity[1] * reported[1] + velocity[2] * reported[2]) / (speed * reportedSpeed);
		axisError += std::acos(cosine < -1 ? -1 : cosine > 1 ? 1 : cosine) * 180 / 3.14159265358979 / samplesToCompare;
		speedRatio += speed / reportedSpeed / samplesToCompare;
		if (++compared == samplesToCompare) {
			DriverLog("Pimax angular velocity of %s: its axis is %.1f degrees off the measured one, measured speed is %.2f of the reported",
				name, axisError, speedRatio);
		}
	}

	const char* name;
	Sample samples[capacity] = {};
	size_t first = 0;
	size_t count = 0;
	double lastChange = 0;
	bool correctedLast = false;
	Quaternion axes = { 0, 0, 0, 1 }; // from the axes of the reported rate to those of the device
	double pairs[3][3] = {}; // sum of the products of sensor and measured rate, recent ones count more
	double learned = 0; // seconds of turning that went into it
	double mismatch = 1; // how far the two rates were apart recently, relative to the speed
	int compared = 0;
	double axisError = 0;
	double speedRatio = 0;
};
