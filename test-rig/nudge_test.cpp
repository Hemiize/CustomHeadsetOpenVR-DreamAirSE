// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Controller jitter: replays the recording through the driver's own code with and without PoseNudgeSmoother, then feeds it
// made up movement where the right answer is known.
#include "../CustomHeadsetOpenVR/src/Helpers/PoseVelocity.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseTurnRate.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseJumpSmoother.h"
#ifndef NUDGE
#define NUDGE "../CustomHeadsetOpenVR/src/Helpers/PoseNudgeSmoother.h"
#endif
#include NUDGE
#include "truth.h"
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <random>
#include <vector>
void DriverLog(const char*, ...) {}
using namespace DirectX;
static double Len(V3 v) { return sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
static double len3(const float* v) { return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
static V3 Sub(V3 a, V3 b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
static Q4 Exp(V3 v) { double a = Len(v); return a > 1e-9 ? Axis(v.x / a, v.y / a, v.z / a, a) : Q4{ 1, v.x / 2, v.y / 2, v.z / 2 }; }
struct Row { double asked, t; int flags; float q[4], p[3], w[3], v[3]; };
struct Out { V3 p; Q4 q; V3 v, w; };
// The same steps as UpdateTrackingState and SmoothNudges.
struct Hand { PoseVelocity vel{ "t" }; PoseTurnRate turn{ "t" }; PoseJumpSmoother jump{ "t" }; PoseNudgeSmoother nudge;
	Out Go(const Row& r, bool on) {
		if (r.flags != 3) { vel.Reset(); turn.Reset(); jump.Reset(); nudge.Reset(); return {}; }
		turn.Update(r.t, r.q, r.w); vel.Update(r.t, r.asked, r.p, r.v); XMVECTOR p = XMVectorSet(r.p[0], r.p[1], r.p[2], 0), q = XMVectorSet(r.q[0], r.q[1], r.q[2], r.q[3]); XMFLOAT4 raw; XMStoreFloat4(&raw, XMQuaternionNormalize(q)); jump.Update(r.asked, r.t, p, q, vel.jump);
		Out o; XMFLOAT4 z; XMStoreFloat4(&z, q); o.p = { XMVectorGetX(p), XMVectorGetY(p), XMVectorGetZ(p) }; o.q = { z.w, z.x, z.y, z.z }; o.v = { vel.prediction[0], vel.prediction[1], vel.prediction[2] }; o.w = { turn.velocity[0], turn.velocity[1], turn.velocity[2] }; if (!on) return o;
		PoseNudgeSmoother::Input in = {}; in.time = r.t; in.orientation[0] = raw.x; in.orientation[1] = raw.y; in.orientation[2] = raw.z; in.orientation[3] = raw.w; for (int i = 0; i < 3; i++) { in.position[i] = r.p[i]; in.velocity[i] = r.v[i]; in.turnRate[i] = turn.current[i]; in.jump[i] = vel.jump[i]; } in.turnSpeed = len3(r.w); in.velocityTrust = vel.ReportsVelocity(); in.turnRateTrust = turn.sensorShare; in.rotationJumped = jump.rotationJumped; nudge.Update(r.asked, in);
		auto& a = nudge.PositionOffset(); auto& b = nudge.RotationOffset(); o.p = { o.p.x + a[0], o.p.y + a[1], o.p.z + a[2] }; o.q = Mul(Exp({ b[0], b[1], b[2] }), o.q); if (vel.ReportsVelocity()) o.v = { nudge.velocity[0], nudge.velocity[1], nudge.velocity[2] }; o.w = { nudge.turnRate[0], nudge.turnRate[1], nudge.turnRate[2] }; return o; } };
static double Rms(std::vector<double> v) { if (v.empty()) return 0; std::sort(v.begin(), v.end()); size_t n = size_t(.999 * v.size()); double s = 0; for (size_t i = 0; i < n; i++) s += v[i] * v[i]; return sqrt(s / (std::max)(n, size_t(1))); }
int bad = 0; static void Check(const char* what, double is, double limit) { bool ok = is <= limit; bad += !ok; printf("%-74s %7.2f (limit %.2f) %s\n", what, is, limit, ok ? "ok" : "FAULT"); }
int main() {
	std::vector<Row> rows[3]; FILE* f = fopen("recording-dream-air-se.txt", "r"); int d; Row r; while (f && fscanf(f, "%d %lf %lf %d %f %f %f %f %f %f %f %f %f %f %f %f %f", &d, &r.asked, &r.t, &r.flags, r.q, r.q + 1, r.q + 2, r.q + 3, r.p, r.p + 1, r.p + 2, r.w, r.w + 1, r.w + 2, r.v, r.v + 1, r.v + 2) == 17) rows[d].push_back(r);
	for (d = 1; d < 3; d++) { auto& x = rows[d]; double J[2][4]; if (x.empty()) { printf("recording-dream-air-se.txt: not there, skipped\n"); continue; }
		for (int on = 0; on < 2; on++) { Hand h; std::vector<Out> o; std::vector<double> sh; std::vector<char> jj; for (auto& s : x) { o.push_back(h.Go(s, on)); sh.push_back(h.turn.sensorShare); jj.push_back(h.vel.jump[0] != 0 || h.vel.jump[1] != 0 || h.jump.rotationJumped); }
			if (on && getenv("SHARE")) { double n1 = 0, n0 = 0; for (double q : sh) { n1 += q == 1; n0 += q == 0; } printf("  sensor share 1: %.1f%%, 0: %.1f%%; per 5 s:", 100 * n1 / sh.size(), 100 * n0 / sh.size()); for (size_t i = 0; i + 2500 < sh.size(); i += 2500) { double m = 0; for (int k = 0; k < 2500; k++) m += sh[i + k] / 2500; printf(" %.2f", m); } printf("\n"); std::vector<double> a[2]; for (size_t i = 24; i + 24 < x.size(); i += 6) { auto Q2 = [&](size_t i) { return Mul(o[i].q, Exp({ o[i].w.x * .025, o[i].w.y * .025, o[i].w.z * .025 })); }; a[sh[i] == 1 && sh[i - 12] == 1].push_back(180 / PI * Len(Sub(Log(Mul(Inv(Q2(i - 6)), Q2(i))), Log(Mul(Inv(Q2(i - 12)), Q2(i - 6)))))); } printf("  rotation jitter with trust %.3f, without %.3f\n", Rms(a[1]), Rms(a[0])); } std::vector<double> A[4], T[4], W[4]; double worst = 0; const double ahead = .025;
			auto P = [&](size_t i) { return V3{ o[i].p.x + o[i].v.x * ahead, o[i].p.y + o[i].v.y * ahead, o[i].p.z + o[i].v.z * ahead }; }; auto Q = [&](size_t i) { return Mul(o[i].q, Exp({ o[i].w.x * ahead, o[i].w.y * ahead, o[i].w.z * ahead })); };
			for (size_t i = 24; i + 24 < x.size(); i++) { bool all = true; for (int k = -24; k <= 24; k += 6) all = all && x[i + k].flags == 3; if (!all) continue; bool m = Len({ x[i].v[0], x[i].v[1], x[i].v[2] }) > .05, t = Len({ x[i].w[0], x[i].w[1], x[i].w[2] }) > .5;
				if (i % 6 == 0) { V3 a = P(i), b = P(i - 6), c = P(i - 12); A[m].push_back(1000 * Len({ a.x - 2 * b.x + c.x, a.y - 2 * b.y + c.y, a.z - 2 * b.z + c.z })); A[2 + t].push_back(180 / PI * Len(Sub(Log(Mul(Inv(Q(i - 6)), Q(i))), Log(Mul(Inv(Q(i - 12)), Q(i - 6)))))); }
				V3 now = Sub(o[i].p, { x[i].p[0], x[i].p[1], x[i].p[2] }); double n = 1000 * Len(now); T[m].push_back(n); if (n < 1e9) worst = (std::max)(worst, n); T[2 + t].push_back(180 / PI * Len(Log(Mul(o[i].q, Inv({ x[i].q[3], x[i].q[0], x[i].q[1], x[i].q[2] })))));
				auto& y = x[i + 12]; V3 z = Sub({ o[i].p.x + o[i].v.x * .024, o[i].p.y + o[i].v.y * .024, o[i].p.z + o[i].v.z * .024 }, { y.p[0], y.p[1], y.p[2] }); if (Len(z) < .1) W[m].push_back(1000 * Len(z)); W[2 + t].push_back(180 / PI * Len(Log(Mul(Inv(Mul(o[i].q, Exp({ o[i].w.x * .024, o[i].w.y * .024, o[i].w.z * .024 }))), { y.q[3], y.q[0], y.q[1], y.q[2] })))); }
			if (getenv("SHARE")) { double B[] = { 0, .02, .05, .3, 1, 99 }, G[] = { 0, .1, .5, 2, 5, 999 }; for (int k = 0; k < 5; k++) { std::vector<double> a, b, c, e, l; for (size_t i = 180; i + 24 < x.size(); i += 6) { bool ok = true; for (int z = -174; z <= 24; z++) ok = ok && x[i + z].flags == 3 && !jj[i + z]; if (!ok) continue; double s = len3(x[i].v), g = len3(x[i].w); V3 p0 = P(i), p1 = P(i - 6), p2 = P(i - 12); auto& y = x[i + 12]; if (s >= B[k] && s < B[k + 1]) { a.push_back(1000 * Len({ p0.x - 2 * p1.x + p2.x, p0.y - 2 * p1.y + p2.y, p0.z - 2 * p1.z + p2.z })); c.push_back(1000 * Len(Sub({ o[i].p.x + o[i].v.x * .024, o[i].p.y + o[i].v.y * .024, o[i].p.z + o[i].v.z * .024 }, { y.p[0], y.p[1], y.p[2] }))); } if (g >= G[k] && g < G[k + 1]) { auto L = [&](size_t n) { V3 z = Rot(Q(n), { 0, 0, -2 }), q = P(n); return V3{ q.x + z.x, q.y + z.y, q.z + z.z }; }; V3 l0 = L(i), l1 = L(i - 6), l2 = L(i - 12); l.push_back(1000 * Len({ l0.x - 2 * l1.x + l2.x, l0.y - 2 * l1.y + l2.y, l0.z - 2 * l1.z + l2.z })); b.push_back(180 / PI * Len(Sub(Log(Mul(Inv(Q(i - 6)), Q(i))), Log(Mul(Inv(Q(i - 12)), Q(i - 6)))))); e.push_back(180 / PI * Len(Log(Mul(Inv(Mul(o[i].q, Exp({ o[i].w.x * .024, o[i].w.y * .024, o[i].w.z * .024 }))), { y.q[3], y.q[0], y.q[1], y.q[2] })))); } } printf("  band %.2f m/s: jitter %.2f error %.2f mm | %.1f rad/s: jitter %.3f error %.2f deg, pointer at 2 m %.1f mm\n", B[k], Rms(a), Rms(c), G[k], Rms(b), Rms(e), Rms(l)); } }
			for (int k = 0; k < 4; k++) J[on][k] = Rms(A[k]);
			printf("%s %s: jitter rest %.2f moving %.2f mm, rest %.3f turning %.3f deg | away from the tracked pose %.1f %.1f mm %.2f %.2f deg, most %.0f mm | 24 ms ahead %.2f %.2f mm %.2f %.2f deg\n", d == 1 ? "left " : "right", on ? "smooth" : "before", J[on][0], J[on][1], J[on][2], J[on][3], Rms(T[0]), Rms(T[1]), Rms(T[2]), Rms(T[3]), worst, Rms(W[0]), Rms(W[1]), Rms(W[2]), Rms(W[3])); }
		if (!x.empty()) { Check("   jitter left at rest, % of before", 100 * J[1][0] / J[0][0], 22); Check("   moving", 100 * J[1][1] / J[0][1], 40); Check("   turned at rest", 100 * J[1][2] / J[0][2], 40); Check("   turning", 100 * J[1][3] / J[0][3], 65); } }
	// Made up movement. The sensors see it exactly, unless told otherwise; tracking adds nudges.
	struct Case { const char* name; std::function<V3(double)> p; double turn; double nudge; double sensorScale; V3 sensorBias; double limitOff, limitStep; bool hold; double stepAt; double stepBy; };
	auto sine = [](double a, double hz) { return [=](double t) { return V3{ 1 + a * sin(2 * PI * hz * t), 1.2, a * cos(2 * PI * hz * t) }; }; }; auto still = [](double) { return V3{ 1, 1.2, .3 }; };
	const Case C[] = { { "still, no nudges", still, 0, 0, 1, {}, .1, .1 }, { "waving 0.3 m at 2 Hz, no nudges", sine(.3, 2), 300, 0, 1, {}, .3, .3 }, { "as fast as an arm goes, 0.35 m at 4 Hz", sine(.35, 4), 1000, 0, 1, {}, 1.5, 1 },
		{ "still, 1 mm nudges", still, 0, .001, 1, {}, 5, .15 }, { "waving 0.1 m at 1 Hz, 1 mm nudges", sine(.1, 1), 100, .001, 1, {}, 6, .35 }, { "sensors 5 % off, waving 0.3 m at 2 Hz", sine(.3, 2), 300, 0, 1.05, {}, 15, .7 }, { "sensors drift 0.1 m/s, still", still, 0, 0, 1, { .1, 0, 0 }, 1, .3 }, { "sensors drift 0.1 m/s, waving", sine(.1, 1), 100, 0, 1, { 0, .1, 0 }, 3, .4 },
		{ "still, pose repeated by the runtime, then moving", [](double t) { return V3{ 1 + (t > 8 ? .2 * (1 - cos(3 * (t - 8))) : 0), 1.2, .3 }; }, 0, 0, 1, {}, .3, .5, true }, { "corrected by 100 mm", still, 0, 0, 1, {}, .5, 5, false, 6, .1 }, { "corrected by 12 mm", still, 0, 0, 1, {}, .5, .6, false, 6, .012 } };
	for (auto& c : C) for (double hz : { 500., 90. }) { Hand h; std::mt19937 g(3); std::normal_distribution<double> N(0, 1); double off = 0, step = 0, t0 = 100; V3 walk = {}, last = {}; bool has = false; double e = 1e-4;
		for (int i = 0; i < 12 * hz; i++) { double t = i / hz; V3 p = c.p(t), v = { (c.p(t + e).x - c.p(t - e).x) / (2 * e), (c.p(t + e).y - c.p(t - e).y) / (2 * e), (c.p(t + e).z - c.p(t - e).z) / (2 * e) }; double w = c.turn / 57.29578; bool warm = t < 3; if (warm) { p.x += .2 * sin(6 * t) * sin(PI * t / 3) * sin(PI * t / 3); v.x += .2 * (6 * cos(6 * t) * pow(sin(PI * t / 3), 2) + sin(6 * t) * 2 * sin(PI * t / 3) * cos(PI * t / 3) * PI / 3); }
			if (c.nudge && i % (int)(hz / 20) == 0) walk = { c.nudge * N(g), c.nudge * N(g), c.nudge * N(g) }; V3 q = { p.x + 1e-5 * N(g) + walk.x + (c.stepAt && t > c.stepAt ? c.stepBy : 0), p.y + walk.y, p.z + walk.z }; Q4 o = Axis(0, 1, 0, w * t); bool held = c.hold && t > 5 && t <= 8;
			Row s = { t0 + t, t0 + t, 3, { (float)o.x, (float)o.y, (float)o.z, (float)o.w }, { (float)q.x, (float)q.y, (float)q.z }, { 0, (float)w, 0 }, { (float)(v.x * c.sensorScale + c.sensorBias.x), (float)(v.y * c.sensorScale + c.sensorBias.y), (float)(v.z * c.sensorScale + c.sensorBias.z) } }; if (held) for (int k = 0; k < 3; k++) s.v[k] = s.w[k] = 0; else if (!c.turn && len3(s.v) == 0) s.v[1] = 1e-6f;
			Out z = h.Go(s, true); V3 err = Sub(z.p, q); if (t > 4.5) { double extra = 1000 * Len(Sub(Sub(z.p, last), { c.p(t).x - c.p(t - 1 / hz).x, 0, c.p(t).z - c.p(t - 1 / hz).z })); if (has) step = (std::max)(step, extra); if (!c.stepAt || t < c.stepAt || t > c.stepAt + 2.5) off = (std::max)(off, 1000 * Len(err)); } last = z.p; has = true; }
		char n[120]; double k = hz < 100 ? 5.6 : 1; sprintf_s(n, "%s, %.0f Hz: mm away from the tracked place", c.name, hz); Check(n, off, c.limitOff * (hz < 100 ? 2 : 1)); sprintf_s(n, "   largest step that is not movement, mm"); Check(n, step, c.limitStep * k); }
	// brisk arm movement as in the simulated headset, without nudges: how far prediction is off. On the real headset the pose is
	// predicted from sensor data that is 11 ms old, and the velocities that come with it are that old.
	for (double age : { 0., .011 }) {
		for (double ahead : { .015, .025, .04 }) { Hand h; std::vector<double> mm, deg; for (int i = 0; i < 20000; i++) { const double shown = 1000 + i * .002, t = shown - age, e = .001; Pose p = Truth(1, t), a = Truth(1, t - e), b = Truth(1, t + e); V3 w = Log(Mul(b.q, Inv(a.q))); w = Rot(Inv(p.q), { w.x / (2 * e), w.y / (2 * e), w.z / (2 * e) });
				V3 lv = { (b.p.x - a.p.x) / (2 * e), (b.p.y - a.p.y) / (2 * e), (b.p.z - a.p.z) / (2 * e) }; p.p = { p.p.x + lv.x * age, p.p.y + lv.y * age, p.p.z + lv.z * age }; p.q = Mul(p.q, Exp({ w.x * age, w.y * age, w.z * age }));
				Row s = { shown, shown, 3, { (float)p.q.x, (float)p.q.y, (float)p.q.z, (float)p.q.w }, { (float)p.p.x, (float)p.p.y, (float)p.p.z }, { (float)w.x, (float)w.y, (float)w.z }, { (float)((b.p.x - a.p.x) / (2 * e)), (float)((b.p.y - a.p.y) / (2 * e)), (float)((b.p.z - a.p.z) / (2 * e)) } }; Out o = h.Go(s, true); if (i < 8000 || len3(s.v) < .02) continue;
				Pose f = Truth(1, shown + ahead); mm.push_back(1000 * Len(Sub({ o.p.x + o.v.x * ahead, o.p.y + o.v.y * ahead, o.p.z + o.v.z * ahead }, f.p))); deg.push_back(180 / PI * Len(Log(Mul(Inv(Mul(o.q, Exp({ o.w.x * ahead, o.w.y * ahead, o.w.z * ahead }))), f.q)))); }
			char n[99]; sprintf_s(n, "brisk arm movement, velocity %.0f ms old, %.0f ms ahead: mm off", age * 1000, ahead * 1000); Check(n, Rms(mm), ahead < .02 ? 2.5 : ahead < .03 ? 4 : 8); sprintf_s(n, "   degrees off"); Check(n, Rms(deg), ahead < .02 ? 1 : ahead < .03 ? 1.6 : 3); } }
	printf(bad ? "FAILED %d\n" : "all passed\n", bad); return bad;
}
