// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
#include <cmath>

// Corrects a reported linear velocity that belongs to another point of the device than the reported position.
//
// A Dream Air SE reports the velocity of a point 6 cm away from the position of the headset, so turning the head looks like
// moving it. The offset is constant in the axes of the device. It is learned from how the position really moves while the
// device turns.
class PoseVelocityOffset {
public:
	// orientation is x, y, z, w and turnRate in the axes of the device. Adds the correction to velocity.
	void Update(double time, const float (&position)[3], const float (&orientation)[4], const double (&turnRate)[3], float (&velocity)[3]) {
		const double dt = time - lastTime;
		const bool moved = position[0] != last.position[0] || position[1] != last.position[1] || position[2] != last.position[2];
		Sample now;
		for (int i = 0; i < 3; i++) {
			now.position[i] = position[i];
			now.velocity[i] = velocity[i];
			now.turnRate[i] = turnRate[i];
		}
		double cosine = 0;
		for (int i = 0; i < 4; i++) {
			now.orientation[i] = orientation[i];
			cosine += now.orientation[i] * last.orientation[i];
		}
		const double turned = 2 * std::acos(std::fabs(cosine) < 1 ? std::fabs(cosine) : 1);
		if (turned > recenterAngle + 2 * std::sqrt(Dot(turnRate, turnRate)) * std::fabs(dt)) {
			// A recenter may change the offset. Keep the old one only until there is something better.
			for (int i = 0; i < 3; i++) {
				vector[i] *= recenterMemory;
				for (double& element : matrix[i]) {
					element *= recenterMemory;
				}
			}
		}
		if (dt > 0 && dt < maxGap && moved) {
			double error[3], turn[3];
			for (int i = 0; i < 3; i++) {
				error[i] = (now.position[i] - last.position[i]) / dt - (now.velocity[i] + last.velocity[i]) / 2;
				turn[i] = (now.turnRate[i] + last.turnRate[i]) / 2;
			}
			Learn(dt, orientation, turn, error);
		}
		if (dt != 0) {
			last = now;
			lastTime = time;
		}

		const double arm[3] = {
			turnRate[1] * offset[2] - turnRate[2] * offset[1],
			turnRate[2] * offset[0] - turnRate[0] * offset[2],
			turnRate[0] * offset[1] - turnRate[1] * offset[0] };
		double correction[3];
		Rotate(orientation, 1, arm, correction);
		for (int i = 0; i < 3; i++) {
			velocity[i] += static_cast<float>(correction[i]);
		}
	}

	// From the point of the velocity to that of the position, in the axes of the device.
	double offset[3] = {};

private:
	struct Sample {
		double position[3];
		double velocity[3];
		double turnRate[3];
		double orientation[4];
	};

	static constexpr double maxGap = 0.02;
	static constexpr double minTurnRate = 0.5; // rad/s
	static constexpr double maxError = 1; // m/s, more is a tracking correction or not a velocity at all
	static constexpr double memory = 20; // seconds of turning
	static constexpr double checkTime = 1;
	static constexpr double caution = 0.1; // how much turning, in rad^2/s, it takes to believe half of it
	static constexpr double recenterAngle = 0.09; // 5 degrees
	static constexpr double recenterMemory = 0.01;
	static constexpr double maxOffset = 0.15; // meters, about the size of a headset

	static double Dot(const double (&a)[3], const double (&b)[3]) {
		return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
	}

	// Rotates v by the orientation, or back if direction is -1.
	static void Rotate(const float (&q)[4], double direction, const double (&v)[3], double (&result)[3]) {
		const double axis[3] = { direction * q[0], direction * q[1], direction * q[2] };
		const double w = q[3];
		const double t[3] = {
			2 * (axis[1] * v[2] - axis[2] * v[1]), 2 * (axis[2] * v[0] - axis[0] * v[2]), 2 * (axis[0] * v[1] - axis[1] * v[0]) };
		result[0] = v[0] + w * t[0] + axis[1] * t[2] - axis[2] * t[1];
		result[1] = v[1] + w * t[1] + axis[2] * t[0] - axis[0] * t[2];
		result[2] = v[2] + w * t[2] + axis[0] * t[1] - axis[1] * t[0];
	}

	// Least squares fit of error = turn x offset.
	void Learn(double dt, const float (&orientation)[4], const double (&turn)[3], const double (&error)[3]) {
		const double square = Dot(turn, turn);
		if (!(square > minTurnRate * minTurnRate) || !(Dot(error, error) < maxError * maxError)) {
			return;
		}
		double y[3];
		Rotate(orientation, -1, error, y);

		// Start over if the offset does more harm than good. A recenter may have changed it.
		const double left[3] = {
			y[0] - (turn[1] * offset[2] - turn[2] * offset[1]),
			y[1] - (turn[2] * offset[0] - turn[0] * offset[2]),
			y[2] - (turn[0] * offset[1] - turn[1] * offset[0]) };
		const double gained = Dot(y, y) - Dot(left, left);
		recentGain += (gained - recentGain) * (dt / checkTime);
		if (recentGain < 0) {
			recentGain = 0;
			for (int i = 0; i < 3; i++) {
				vector[i] = matrix[i][0] = matrix[i][1] = matrix[i][2] = 0;
			}
		}
		const double keep = 1 - dt / memory;
		for (int i = 0; i < 3; i++) {
			for (int j = 0; j < 3; j++) {
				matrix[i][j] = matrix[i][j] * keep + ((i == j ? square : 0) - turn[i] * turn[j]) * dt;
			}
		}
		vector[0] = vector[0] * keep + (y[1] * turn[2] - y[2] * turn[1]) * dt;
		vector[1] = vector[1] * keep + (y[2] * turn[0] - y[0] * turn[2]) * dt;
		vector[2] = vector[2] * keep + (y[0] * turn[1] - y[1] * turn[0]) * dt;

		const double a = matrix[0][0] + caution, b = matrix[1][1] + caution, c = matrix[2][2] + caution;
		const double d = matrix[0][1], e = matrix[0][2], f = matrix[1][2];
		const double determinant = a * (b * c - f * f) - d * (d * c - f * e) + e * (d * f - b * e);
		offset[0] = ((b * c - f * f) * vector[0] + (e * f - d * c) * vector[1] + (d * f - b * e) * vector[2]) / determinant;
		offset[1] = ((e * f - d * c) * vector[0] + (a * c - e * e) * vector[1] + (d * e - a * f) * vector[2]) / determinant;
		offset[2] = ((d * f - b * e) * vector[0] + (d * e - a * f) * vector[1] + (a * b - d * d) * vector[2]) / determinant;
		const double length = std::sqrt(Dot(offset, offset));
		if (length > maxOffset) {
			for (double& component : offset) {
				component *= maxOffset / length;
			}
		}
	}

	Sample last = {};
	double lastTime = 0;
	double matrix[3][3] = {};
	double vector[3] = {};
	double recentGain = 0; // of the squared error
};
