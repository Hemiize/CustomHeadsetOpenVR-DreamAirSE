// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Checks what happens to a controller while Pimax repeats its pose, and when it is somewhere else afterwards, without SteamVR.
#include "../CustomHeadsetOpenVR/src/Helpers/PosePause.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseVelocity.h"
#include <cmath>
#include <cstdio>
void DriverLog(const char*, ...) {}
static int bad;
static void Check(const char* what, double is, double from, double to, const char* unit) { const bool ok = is >= from && is <= to; bad += !ok; printf("%-66s %7.2f %s (%.2f to %.2f) %s\n", what, is, unit, from, to, ok ? "ok" : "FAULT"); }
int main() {
	char n[99];
	// Swings at up to speed m/s, 1.5 times a second, and turns at 3 rad/s. The pose repeats for so many ms every 0.31 s.
	for (double speed : { 0.3, 1., 3. }) for (int ms : { 0, 6, 20, 40 }) for (bool on : { false, true }) {
		PosePause pause; double worst = 0, step = 0, turned = 0, last = 0, from = 0; const double w = 2 * 3.14159265 * 1.5, rate[3] = { 0, 3, 0 };
		for (int i = 0; i < 1500; i++) {
			const double t = i * 0.002, into = fmod(t, 0.31); if (!(ms > 0 && into < ms * 0.001 && i > 0)) from = t;
			float p[3] = { (float)(speed / w * sin(w * from)), 1, 0 }, q[4] = { 0, (float)sin(1.5 * from), 0, (float)cos(1.5 * from) }; const float v[3] = { (float)(speed * cos(w * from)), 0, 0 };
			if (on) pause.Update(t, p, q, v, rate);
			const double x = speed / w * sin(w * t); worst = (std::max)(worst, 1000 * fabs(p[0] - x)); if (i) step = (std::max)(step, 1000 * fabs(p[0] - last)); last = p[0];
			turned = (std::max)(turned, 57.2958 * 2 * fabs(asin(q[1] * cos(1.5 * t) - q[3] * sin(1.5 * t)))); }
		if (!on) { printf("%.1f m/s, repeated for %d ms: without help %.1f mm and %.1f degrees off, steps up to %.1f mm\n", speed, ms, worst, turned, step); continue; }
		sprintf_s(n, "   carried on, off by"); Check(n, worst, 0, 0.01 + 8 * speed * ms * ms * 0.001 / 2 * 1.5, "mm"); Check("   largest step", step, 0, 2 * speed + 0.1 + 8 * speed * ms * ms * 0.001 / 2 * 1.5, "mm"); Check("   turned off by", turned, 0, 0.1, "deg"); }
	{ PosePause pause; const double none[3] = {}; const float v[3] = { 1, 0, 0 }; double far_ = 0; for (int i = 0; i < 1000; i++) { float p[3] = { 0, 1, 0 }, q[4] = { 0, 0, 0, 1 }; pause.Update(i * 0.002, p, q, v, none); far_ = (std::max)(far_, 1000. * p[0]); }
		Check("lost for 2 s at 1 m/s, moves on at most", far_, 40, 50.1, "mm"); }
	{ PosePause pause; const double none[3] = {}; double far_ = 0; for (int i = 0; i < 200; i++) { float p[3] = { 0, 1, 0 }, q[4] = { 0, 0, 0, 1 }; const float v[3] = { i < 1 ? 0.5f : 0, 0, 0 }; pause.Update(i * 0.002, p, q, v, none); far_ = (std::max)(far_, 1000. * fabs(p[0])); }
		Check("held still by Pimax, moves on by", far_, 0, 0, "mm"); }
	// Moves for a while, so that the velocity proves to be one. Then the pose repeats and is somewhere else, or the hand goes on.
	for (int ms : { 6, 16, 30, 56, 90 }) for (double away : { 0., 0.1, 0.48 }) for (bool on : { false, true }) {
		PoseVelocity velocity("t"); PosePause pause; const double none[3] = {}; double seen = 0, w = 2 * 3.14159265, place = 0, x0 = 0, v0 = 0;
		for (int i = 0; i < 10200; i++) { const double t = 10 + i * 0.002, end = 30 + ms * 0.001; const bool repeats = t > 30 && t < end - 1e-9; if (!repeats) { x0 = 0.2 * sin(w * t); v0 = 0.2 * w * cos(w * t); }
			place = x0 + (t >= end - 1e-9 ? away : 0); float p[3] = { (float)place, 1, 0 }, q[4] = { 0, 0, 0, 1 }; const float v[3] = { (float)v0, 0, 0 }; if (on && velocity.ReportsVelocity()) pause.Update(t, p, q, v, none);
			velocity.Update(t, t, p, v); if (t > 29) seen += velocity.jump[0]; }
		sprintf_s(n, "%s for %d ms, then %.0f mm away: jump noticed", on ? "carried on" : "repeated  ", ms, away * 1000); Check(n, 1000 * seen, 1000 * away - 15, 1000 * away + 15, "mm"); }
	printf(bad ? "FAILED %d\n" : "all passed\n", bad); return bad;
}
