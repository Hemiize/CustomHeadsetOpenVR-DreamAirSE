// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Direct checks of the velocity and jump code, without SteamVR.
#include "../CustomHeadsetOpenVR/src/Helpers/PoseVelocity.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseJumpSmoother.h"
#include <cstdio>
void DriverLog(const char*, ...) {}
using namespace DirectX;
static double Deg(FXMVECTOR a, FXMVECTOR b) { return 2 * acos((std::min)(1.f, std::abs(XMVectorGetX(XMQuaternionDot(a, b))))) * 57.29578; }
// Turns at degPerSec and swings with up to accel m/s2; poses change hz times a second and are read 500 times. Returns the largest change made.
static void Run(double hz, double degPerSec, double accel, double jumpAt, double& mm, double& deg, double& step) {
	PoseVelocity v("t"); PoseJumpSmoother s("t"); mm = deg = step = 0; double w = 12, last = 0; bool has = false;
	for (int i = 0; i < 1000; i++) {
		double now = 10 + i * 0.002, t = floor(now * hz + 1e-6) / hz, x = accel / (w * w) * sin(w * t) + (t >= jumpAt ? 0.1 : 0);
		float p[3] = { (float)x, 1, 0 }, rep[3] = { 1e-6f, 0, 0 }; /* exactly zero means held still */ v.Update(now, now, p, rep);
		XMVECTOR raw = XMQuaternionRotationRollPitchYaw(0, (float)(fmod(degPerSec * t, 360) / 57.29578), 0), q = raw, pos = XMVectorSet(p[0], 1, 0, 0);
		s.Update(now, now, pos, q, v.jump); double e = 1000 * (XMVectorGetX(pos) - x); mm = (std::max)(mm, fabs(e)); deg = (std::max)(deg, Deg(q, raw));
		double o = 1000 * XMVectorGetX(pos); if (has) step = (std::max)(step, fabs(o - last)); last = o; has = true;
	}
}
#ifndef HEAD
#define HEAD "head", PoseVelocity::head
#endif
// Feeds x(t) at hz and returns how far SteamVR would throw the device with 30 ms of prediction, beyond the true speed
template<typename X, typename S> static double Throw(PoseVelocity& v, double hz, double seconds, X x, S speed, double from = 0, double freezeUntil = 0) {
	double worst = 0; for (int i = 0; i < seconds * hz; i++) { double t = i / hz; if (x(t) != x(t)) continue; float p[3] = { (float)(x(t) + (t < freezeUntil && t >= 0.5 ? 0 : 2e-5 * ((i * 7) % 5 - 2))), 1, 0 }, rep[3] = { 1e-6f, 0, 0 }; /* exactly zero means held still */ v.Update(10 + t, 10 + t, p, rep); if (t >= from) worst = (std::max)(worst, 1000 * 0.03 * fabs(v.velocity[0] - speed(t))); } return worst;
}
int main() {
	int bad = 0; double mm, deg, step;
	for (double hz : { 500., 250., 120., 90., 60. }) for (double dps : { 0., 800., 2000. }) for (double a : { 0., 50., 150. }) {
		Run(hz, dps, a, 1e9, mm, deg, step); if (mm > 0.01 || deg > 0.1) { bad++; printf("FALSE JUMP at %.0f Hz, %.0f deg/s, %.0f m/s2: %.1f mm, %.1f deg\n", hz, dps, a, mm, deg); } }
	for (double hz : { 500., 90. }) for (double a : { 0., 1., 30. }) { Run(hz, 0, a, 11, mm, deg, step); double own = 1000 * a / 12 / hz; printf("real 100 mm jump at %.0f Hz, %.0f m/s2: largest step %.1f mm, movement alone %.1f mm\n", hz, a, step, own); if (step > own + 10) bad++; }
	// a hand that sets off suddenly must never be left behind: 0 to 12 m/s within one sample
	{ PoseVelocity v("t"); PoseJumpSmoother s("t"); double worst = 0; for (int i = 0; i < 500; i++) { double now = 10 + i * 0.002, x = i < 200 ? 1e-5 * (i % 3) : 12 * (i - 200) * 0.002; float p[3] = { (float)x, 1, 0 }, rep[3] = { 1e-6f, 0, 0 }; /* exactly zero means held still */ v.Update(now, now, p, rep); XMVECTOR q = XMQuaternionIdentity(), pos = XMVectorSet(p[0], 1, 0, 0); s.Update(now, now, pos, q, v.jump); double e = 1000 * fabs(XMVectorGetX(pos) - x); worst = (std::max)(worst, e); if (i > 300 && e > 1) { bad++; printf("LEFT BEHIND by %.0f mm\n", e); break; } } printf("sudden start: %.1f mm behind at most\n", worst); }
	auto check = [&](const char* what, double is, double limit) { bool ok = is <= limit; if (!ok) bad++; printf("%-62s %6.1f mm (limit %.0f) %s\n", what, is, limit, ok ? "ok" : "FAULT"); };
	auto still = [](double) { return 0.0; }; auto one = [](double) { return 1.0; };
	for (double hz : { 500., 400. }) for (double step : { 0.02, 0.03, 0.05 }) for (int later : { 1, 2, 3 }) { PoseVelocity v("t"); char n[99]; sprintf_s(n, "hand found again, %d mm corrected %d samples later, %.0f Hz", (int)(step * 1000), later, hz);
		check(n, Throw(v, hz, 1, [&](double t) { return t < 0.5 ? 0 : t < 0.62 - 1e-9 ? 0 : t < 0.62 + later / hz - 1e-9 ? 0.1 : 0.1 + step; }, still, 0, 0.62 - 1e-9), 45); }
	for (double gap : { 0.02, 0.03, 0.06, 0.09 }) { PoseVelocity v("t"); char n[99]; sprintf_s(n, "no data for %.0f ms while moving at 1 m/s", gap * 1000); check(n, Throw(v, 500, 1, [&](double t) { return t > 0.5 && t < 0.5 + gap ? NAN : t; }, one, 0.1), 3); }
	for (double step : { 0.010, 0.015, 0.020 }) { PoseVelocity v(HEAD); char n[99]; sprintf_s(n, "headset position corrected by %.0f mm", step * 1000); check(n, Throw(v, 400, 1, [&](double t) { return t < 0.5 ? 0 : step; }, still), 3); }
	{ PoseVelocity v("t"); check("hand at 8 m/s right from the first sample", Throw(v, 500, 0.5, [](double t) { return 8 * t; }, [](double) { return 8.0; }, 0.0101), 1); }
	{ PoseVelocity v(HEAD); check("head at 3 m/s right from the first sample", Throw(v, 400, 0.5, [](double t) { return 3 * t; }, [](double) { return 3.0; }, 0.0101), 1); }
	{ PoseVelocity v(HEAD); double w = 2 * 3.14159 * 2.5; check("head shaken hard, 0.1 m at 2.5 Hz (25 m/s2)", Throw(v, 400, 2, [&](double t) { return 0.1 * sin(w * t); }, [&](double t) { return 0.1 * w * cos(w * t); }, 0.05), 12); }
	for (double freeze : { 0.02, 0.06, 0.15 }) for (double jump : { 0.0, 0.05, 0.1 }) { // Pimax repeats the pose of a resting controller with zero velocities; then it is picked up, or found somewhere else
		PoseVelocity v("t"); PoseJumpSmoother s("t"); double step = 0, own = 0, last = 0, lastX = 0, late = 0; for (int i = 0; i < 400; i++) { double now = 10 + i * 0.002, t = i * 0.002 - 0.2 - freeze, moved = t < 0 ? 0 : 0.5 * 20 * t * t, x = moved + (t < -1e-9 ? 0 : jump); bool held = t < -1e-9 && i >= 100;
			if (x > 1) break; float p[3] = { (float)(x + (held ? 0 : 1e-5 * (i % 3))), 1, 0 }, rep[3] = { held ? 0 : 1e-6f, 0, 0 }; v.Update(now, now, p, rep); XMVECTOR q = XMQuaternionIdentity(), pos = XMVectorSet(p[0], 1, 0, 0); s.Update(now, now, pos, q, v.jump); double o = XMVectorGetX(pos);
			step = (std::max)(step, 1000 * fabs(o - last)); own = (std::max)(own, 1000 * (moved - lastX)); if (t > 0.02 || jump == 0) late = (std::max)(late, 1000 * 0.03 * fabs(v.velocity[0] - (t > 0 ? 20 * t : 0))); last = o; lastX = moved; }
		char n[99]; sprintf_s(n, "held still %.0f ms, then moved %.0f mm away: extra step", freeze * 1000, jump * 1000); check(n, step - own, 12); sprintf_s(n, "   thrown by the prediction"); check(n, late, 13); }
	for (double stall : { 0.015, 0.03 }) { // the runtime answers late once while a hand turns at 400 deg/s
		PoseJumpSmoother s("t"); double worst = 0, time = 10; const double none[3] = {}; for (int i = 0; i < 300; i++) { double now = time + (i == 150 ? stall : 0); XMVECTOR q = XMQuaternionRotationRollPitchYaw(0, (float)((time - 10) * 400 / 57.29578), 0), raw = q, pos = XMVectorZero(); s.Update(now, time, pos, q, none); worst = (std::max)(worst, Deg(q, raw)); time = now + 0.002; }
		bool ok = worst < 0.1; bad += !ok; printf("answer %.0f ms late while turning: hand trails by %.1f deg %s\n", stall * 1000, worst, ok ? "ok" : "FAULT"); }
	{ PoseJumpSmoother s("t"); double worst = 0; XMVECTOR last = XMQuaternionIdentity(); const double none[3] = {}; for (int i = 0; i < 400; i++) { double now = 10 + i * 0.002; float a2 = i < 275 ? (i < 200 ? i * 1e-5f : 200e-5f) : 1.05f; XMVECTOR q = XMQuaternionRotationRollPitchYaw(0, a2, 0), pos = XMVectorZero(); s.Update(now, now, pos, q, none); if (i) worst = (std::max)(worst, Deg(q, last)); last = q; } bool ok = worst < 5; bad += !ok; printf("rotation corrected by 60 deg after 150 ms freeze: largest step %.1f deg %s\n", worst, ok ? "ok" : "FAULT"); }
	printf(bad ? "FAILED %d\n" : "all passed\n", bad); return bad;
}
