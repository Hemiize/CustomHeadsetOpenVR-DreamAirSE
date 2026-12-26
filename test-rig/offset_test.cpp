// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Checks that the driver learns the offset between the point of Pimax's velocity and that of its position, and does no harm otherwise.
#include "../CustomHeadsetOpenVR/src/Helpers/PoseVelocityOffset.h"
#include "truth.h"
#include <algorithm>
#include <cstdio>
#include <functional>
#include <random>
#include <vector>
static int bad; static void Check(const char* what, double is, double limit) { bad += !(is <= limit); printf("%-74s %7.2f (limit %.2f) %s\n", what, is, limit, is <= limit ? "ok" : "FAULT"); }
static double Len(V3 v) { return sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
static V3 Cross(V3 a, V3 b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
struct Setup { std::function<V3(double)> offset = [](double) { return V3{ 0.05, 0, 0.036 }; }; std::function<V3(double)> turn = [](double t) { return V3{ 1.5 * sin(3 * t), 2 * cos(2 * t), sin(5 * t) }; }; double noise = 0.00005, step = 0; bool faulty = false; double from = 0, to = 10, recenter = 0; /* deg, at 8 s */ };
// worst (99 %) error of the velocity in mm/s within a time span, the uncorrected one is written to before
static double Run(const Setup& s, double* before = nullptr) {
	std::mt19937 g(1); std::normal_distribution<double> n(0, 1); PoseVelocityOffset o; Q4 q{ 1, 0, 0, 0 }; V3 p = { 0.3, 0.1, -0.2 }, corr = {}; std::vector<double> e, b; double h = 0.002;
	for (int i = 0; i * h < s.to; i++) { double t = i * h; if (i == 4000) q = Mul(Axis(0, 1, 0, s.recenter * PI / 180), q); V3 w = s.turn(t), v = { 0.4 * sin(2.3 * t), 0.2 * cos(3.1 * t), 0.3 * sin(1.7 * t) }, l = Rot(q, Cross(w, s.offset(t))); if (s.step > 0 && i % 16 == 0) corr = { corr.x + s.step * n(g), corr.y + s.step * n(g), corr.z + s.step * n(g) };
		float P[3] = { (float)(p.x + corr.x + s.noise * n(g)), (float)(p.y + corr.y + s.noise * n(g)), (float)(p.z + corr.z + s.noise * n(g)) }, Q[4] = { (float)q.x, (float)q.y, (float)q.z, (float)q.w }, V[3] = { (float)(v.x - l.x), (float)(v.y - l.y), (float)(v.z - l.z) }; if (s.faulty) for (int k = 0; k < 3; k++) V[k] = P[k];
		const float in[3] = { V[0], V[1], V[2] }; const double W[3] = { w.x, w.y, w.z }; o.Update(100 + t, P, Q, W, V); V3 want = s.faulty ? V3{ in[0], in[1], in[2] } : v; if (t >= s.from) { e.push_back(1000 * Len({ V[0] - want.x, V[1] - want.y, V[2] - want.z })); b.push_back(1000 * Len({ in[0] - want.x, in[1] - want.y, in[2] - want.z })); }
		V3 m = s.turn(t + h / 2), v2 = { 0.4 * sin(2.3 * (t + h / 2)), 0.2 * cos(3.1 * (t + h / 2)), 0.3 * sin(1.7 * (t + h / 2)) }; double a = Len(m); p = { p.x + v2.x * h, p.y + v2.y * h, p.z + v2.z * h }; if (a > 1e-9) q = Mul(q, Axis(m.x / a, m.y / a, m.z / a, a * h)); }
	std::sort(e.begin(), e.end()); std::sort(b.begin(), b.end()); if (before) *before = b[size_t(.99 * (b.size() - 1))]; return e[size_t(.99 * (e.size() - 1))];
}
int main() {
	double before; { Setup s; s.from = 3; double e = Run(s, &before); printf("without a correction: %.0f mm/s\n", before); Check("offset of 62 mm, after 3 s of turning, mm/s", e, 12); }
	{ Setup s; s.from = 3; s.step = 0.0003; Check("the same with tracking corrections", Run(s), 20); }
	{ Setup s; s.offset = [](double) { return V3{}; }; s.to = 20; Check("no offset at all", Run(s), 15); s.step = 0.0003; Check("no offset, with tracking corrections", Run(s), 40); }
	{ Setup s; s.turn = [](double t) { return V3{ 0, 2 * cos(2 * t), 0 }; }; s.from = 3; Check("turning left and right only", Run(s), 12); s.turn = [](double t) { return t < 5 ? V3{ 0, 2 * cos(2 * t), 0 } : V3{ 2 * cos(2 * t), 0, 0 }; }; s.from = 8; Check("   then nodding, 3 s later", Run(s), 12); }
	for (double yaw : { 20., 60., 115., 180. }) { Setup s; s.offset = [=](double t) { V3 r = { 0.05, 0, 0.036 }; return t < 8 ? r : Rot(Axis(0, 1, 0, yaw * PI / 180), r); }; s.recenter = yaw; s.from = 8; s.to = 9; double b, e = Run(s, &b); char n[99]; sprintf_s(n, "offset turned by %.0f deg by a recenter: first second (uncorrected %.0f)", yaw, b); Check(n, e, 2.2 * b); s.from = 12; s.to = 20; sprintf_s(n, "   4 s later"); Check(n, Run(s), 45); }
	{ Setup s; s.faulty = true; s.to = 20; Check("position reported as velocity: changed by at most", Run(s), 600); }
	printf(bad ? "FAILED %d\n" : "all passed\n", bad); return bad;
}
