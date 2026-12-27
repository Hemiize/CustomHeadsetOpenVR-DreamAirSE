// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// PoseFilter on made up movement where the right answer is known, and on everything that can go wrong with the input.
#include "../CustomHeadsetOpenVR/src/Helpers/PoseFilter.h"
#include <cstdio>
#include <functional>
#include <memory>
#include <random>

struct V { double x, y, z; };
static int faults = 0;

static void Check(const char* what, double is, double limit) {
	const bool ok = is <= limit; // also false for NaN
	faults += !ok;
	printf("%-82s %8.3f (limit %.3f) %s\n", what, is, limit, ok ? "ok" : "FAULT");
}

static double Length(const double (&v)[3]) {
	return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

struct Case {
	const char* name;
	std::function<V(double)> path;
	double turn; // rad/s around the vertical
	double nudge; // meters, a correction to a random place around the path 20 times a second
	double sensorScale;
	double bias; // m/s
	double limitOff; // mm away from the tracked position 24 ms later, besides the nudges
	double limitStep; // mm that the shown pose moves in 2 ms besides the real movement
};

template <typename Filter>
static void Run(const char* device, const Case& c, double delay, double turnDelay, double turnLimit, double hz) {
	auto filter = std::make_unique<Filter>();
	std::mt19937 random(3);
	std::normal_distribution<double> normal;
	const double e = 1e-5;
	double nudge[3] = {}, off = 0, step = 0, turnOff = 0, last[3] = {};
	const auto speed = [&](double t) { const V a = c.path(t - e), b = c.path(t + e); return V{ (b.x - a.x) / (2 * e), (b.y - a.y) / (2 * e), (b.z - a.z) / (2 * e) }; };
	for (int n = 0; n < 6 * hz; n++) {
		const double t = n / hz;
		if (c.nudge > 0 && n % (int)(hz / 20) == 0) {
			for (double& v : nudge) {
				v = c.nudge * normal(random);
			}
		}
		const V p = c.path(t), v = speed(t - delay), next = c.path(t + 0.024), before = c.path(t - 1 / hz);
		typename Filter::Input in = {};
		in.time = 1000 + t;
		in.position[0] = p.x + nudge[0]; in.position[1] = p.y + nudge[1]; in.position[2] = p.z + nudge[2];
		in.velocity[0] = v.x * c.sensorScale + c.bias; in.velocity[1] = v.y * c.sensorScale; in.velocity[2] = v.z * c.sensorScale;
		in.orientation[1] = std::sin(c.turn * t / 2); in.orientation[3] = std::cos(c.turn * t / 2);
		in.turnRate[1] = c.turn;
		filter->Update(in, true, true);
		const double shown[3] = { in.position[0] + filter->offset[0], in.position[1] + filter->offset[1], in.position[2] + filter->offset[2] };
		if (t > 2) {
			const double error[3] = { shown[0] + filter->velocity[0] * 0.024 - next.x, shown[1] + filter->velocity[1] * 0.024 - next.y, shown[2] + filter->velocity[2] * 0.024 - next.z };
			const double moved[3] = { shown[0] - last[0] - (p.x - before.x), shown[1] - last[1] - (p.y - before.y), shown[2] - last[2] - (p.z - before.z) };
			const double turned[3] = { filter->turnOffset[0], filter->turnOffset[1] + (filter->turnRate[1] - c.turn) * 0.024, filter->turnOffset[2] };
			off = (std::max)(off, Length(error) * 1000);
			step = (std::max)(step, Length(moved) * 1000);
			turnOff = (std::max)(turnOff, Length(turned) * 57.3);
		}
		std::copy_n(shown, 3, last);
	}
	char text[128];
	snprintf(text, sizeof(text), "%s at %.0f Hz, %s: mm off 24 ms ahead", device, hz, c.name);
	Check(text, off, c.limitOff);
	Check("   largest step in mm", step, c.limitStep * (hz < 200 ? 3 : 1));
	// Hands and heads never keep turning like this, they are about to brake, and that is how they are predicted.
	Check("   degrees off", turnOff, 0.02 + turnLimit * std::fabs(c.turn));
}

template <typename Filter>
static void Trouble(const char* device, double heldBack) {
	printf("%s, bad input\n", device);
	auto filter = std::make_unique<Filter>();
	typename Filter::Input in = {};
	in.orientation[3] = 1;
	double t = 50;
	const auto go = [&](int n, bool usable = true) {
		for (int i = 0; i < n; i++) {
			in.time = t += 0.002;
			filter->Update(in, usable, usable);
		}
	};
	go(500);
	Check("   nothing happens at rest, mm", Length(filter->offset) * 1000, 0);
	Check("   used after a second", 1 - filter->share, 0);
	in.position[0] += 4;
	go(1);
	Check("   other coordinates are taken at once, mm", Length(filter->offset) * 1000, 0);
	in.orientation[1] = 1; in.orientation[3] = 0;
	go(1);
	Check("   also turned ones, degrees", Length(filter->turnOffset) * 57.3, 0);
	in.position[0] += 0.003;
	go(1);
	Check("   a small correction is partly held back, mm still shown", (0.003 - Length(filter->offset)) * 1000, heldBack);
	go(400);
	Check("   and over after 0.8 s, mm", Length(filter->offset) * 1000, 0.001);
	in.time = t;
	in.position[0] += 0.003;
	filter->Update(in, true, true);
	Check("   the same time again changes nothing, mm", Length(filter->offset) * 1000, 0.001);
	t -= 20;
	go(1);
	Check("   the clock goes backwards, mm", Length(filter->offset) * 1000, 0.001);
	t += 5;
	in.position[1] += 0.5;
	go(1);
	Check("   a pause of 5 s, mm", Length(filter->offset) * 1000, 0.001);
	go(500);
	go(50, false);
	Check("   not usable anymore", filter->share + filter->turnShare, 0);
	in.velocity[0] = 7;
	go(300);
	const double change[3] = { filter->velocity[0] - in.velocity[0], filter->velocity[1], filter->velocity[2] };
	Check("   the weights are not used for very quick movement", filter->share * Length(change), 0);
	in.velocity[0] = NAN;
	go(1);
	in.velocity[0] = 0;
	go(600);
	Check("   NaN is forgotten, mm", Length(filter->offset) * 1000 + Length(filter->velocity) + Length(filter->turnOffset), 0.001);
	filter->Reset();
	Check("   reset", filter->share + Length(filter->offset) + Length(filter->velocity), 0);
}

// Nonsense must not get out of hand.
template <typename Filter>
static void Nonsense(const char* device, double offset, double turnOffset) {
	auto filter = std::make_unique<Filter>();
	std::mt19937 random(7);
	std::normal_distribution<double> normal;
	double largest = 0, largestTurn = 0, notFinite = 0, t = 10;
	for (int n = 0; n < 200000; n++) {
		const double scale = std::exp(2 * normal(random));
		typename Filter::Input in = {};
		in.time = t += 0.002 * (random() % 50 == 0 ? 20 : 1);
		in.orientation[3] = 1;
		for (int i = 0; i < 3; i++) {
			in.position[i] = 0.01 * scale * normal(random);
			in.velocity[i] = scale * normal(random);
			in.turnRate[i] = 3 * scale * normal(random);
		}
		filter->Update(in, true, true);
		largest = (std::max)(largest, Length(filter->offset));
		largestTurn = (std::max)(largestTurn, Length(filter->turnOffset));
		notFinite += !std::isfinite(Length(filter->velocity) + Length(filter->turnRate) + Length(filter->offset));
	}
	printf("%s, random input\n", device);
	Check("   largest offset in m", largest, offset + 1e-9);
	Check("   in rad", largestTurn, turnOffset + 1e-9);
	Check("   results that aren't numbers", notFinite, 0);
}

int main() {
	const auto still = [](double) { return V{ 1, 1.2, 0.3 }; };
	const auto circle = [](double radius, double hz) { return [=](double t) { const double a = 6.2832 * hz * t; return V{ radius * std::sin(a), 1.2, radius * std::cos(a) }; }; };
	const Case hands[] = {
		{ "still", still, 0, 0, 1, 0, 0.001, 0.001 },
		{ "still, 1 mm corrections", still, 0, 0.001, 1, 0, 4, 1 },
		{ "waving 0.1 m at 1 Hz, 1 mm corrections", circle(0.1, 1), 2, 0.001, 1, 0, 6, 2 },
		{ "waving 0.3 m at 1 Hz", circle(0.3, 1), 5, 0, 1, 0, 12, 0.3 },
		{ "waving 0.3 m at 1 Hz, sensors 5 % off", circle(0.3, 1), 5, 0, 1.05, 0, 15, 0.5 },
		{ "still, sensors drift 0.05 m/s", still, 0, 0, 1, 0.05, 5, 0.1 } };
	const Case heads[] = {
		{ "still", still, 0, 0, 1, 0, 0.001, 0.001 },
		{ "still, 0.1 mm corrections", still, 0, 0.0001, 1, 0, 1.5, 1 },
		{ "leaning 0.1 m at 0.5 Hz", circle(0.1, 0.5), 1, 0, 1, 0, 1.2, 0.02 },
		{ "leaning 0.1 m at 0.5 Hz, sensors 5 % off", circle(0.1, 0.5), 1, 0, 1.05, 0, 1.8, 0.03 },
		{ "still, sensors drift 0.01 m/s", still, 0, 0, 1, 0.01, 0.5, 0.01 } };
	for (double hz : { 500., 125. }) {
		for (const Case& c : hands) {
			Run<HandFilter>("Hand", c, 0.011, 0.0105, 0.6, hz);
		}
		for (const Case& c : heads) {
			Run<HeadFilter>("Head", c, 0.002, 0.0069, 0.08, hz);
		}
	}
	Nonsense<HandFilter>("Hand", 0.17, 0.25);
	Nonsense<HeadFilter>("Head", 0.012, 0.04);
	Trouble<HandFilter>("Hand", 1);
	Trouble<HeadFilter>("Head", 2.5);
	printf(faults ? "%d faults\n" : "all passed\n", faults);
	return faults != 0;
}
