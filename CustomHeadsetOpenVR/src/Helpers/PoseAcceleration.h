// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
#include <cmath>
#include <cstddef>

// Estimates an acceleration from successive velocities, for predicting a pose.
//
// It is the least squares slope of the velocities, reduced by how much of it can be mere noise. Sensors differ a lot in that,
// and extrapolating with noise is worse than not using the acceleration at all.
class PoseAcceleration {
public:
	void Add(double time, const double (&velocity)[3]) {
		if (count < capacity) {
			samples[count++] = { time, { velocity[0], velocity[1], velocity[2] } };
		}
	}

	// Calculates value from the velocities that were added.
	void Fit() {
		value[0] = value[1] = value[2] = 0;
		if (count < 4) {
			return;
		}
		double meanTime = 0, mean[3] = {};
		for (size_t n = 0; n < count; n++) {
			// Relative to the first one, times are large.
			meanTime += (samples[n].time - samples[0].time) / count;
			for (int i = 0; i < 3; i++) {
				mean[i] += samples[n].velocity[i] / count;
			}
		}
		double variance = 0, slope[3] = {}, spread = 0;
		for (size_t n = 0; n < count; n++) {
			const double t = samples[n].time - samples[0].time - meanTime;
			variance += t * t;
			for (int i = 0; i < 3; i++) {
				const double v = samples[n].velocity[i] - mean[i];
				slope[i] += t * v;
				spread += v * v;
			}
		}
		if (!(variance > 0)) {
			return;
		}
		double square = 0;
		for (double& component : slope) {
			component /= variance;
			square += component * component;
		}
		if (!(square > 0)) {
			return;
		}
		// What the line doesn't explain is noise, and tells how large a slope noise alone would have made.
		const double noise = (spread - square * variance) / (count - 2) / variance;
		const double share = 1 - noiseWeight * noise / square;
		for (int i = 0; i < 3 && share > 0; i++) {
			value[i] = slope[i] * share;
		}
	}

	double value[3] = {};

private:
	struct Sample {
		double time;
		double velocity[3];
	};

	static constexpr double noiseWeight = 2;
	static constexpr size_t capacity = 32;

	Sample samples[capacity] = {};
	size_t count = 0;
};
