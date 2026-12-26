// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
#pragma once
// Known motion shared by the mock Pimax runtime and the measuring client.
// Both use the same QPC clock, so the client knows the true pose at any time.
#include <windows.h>
#include <cmath>
struct V3 { double x, y, z; };
struct Q4 { double w, x, y, z; };
struct Pose { V3 p; Q4 q; };
constexpr double PI = 3.14159265358979323846;
inline double Now() { static LARGE_INTEGER f = [] { LARGE_INTEGER v; QueryPerformanceFrequency(&v); return v; }(); LARGE_INTEGER t; QueryPerformanceCounter(&t); return double(t.QuadPart) / f.QuadPart; }
inline Q4 Mul(Q4 a, Q4 b) { return { a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z, a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y, a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x, a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w }; }
inline Q4 Inv(Q4 q) { return { q.w, -q.x, -q.y, -q.z }; }
inline V3 Rot(Q4 q, V3 v) { Q4 r = Mul(Mul(q, { 0, v.x, v.y, v.z }), Inv(q)); return { r.x, r.y, r.z }; }
inline Q4 Axis(double ax, double ay, double az, double a) { double s = sin(a / 2); return { cos(a / 2), ax * s, ay * s, az * s }; }
inline V3 Log(Q4 q) { if (q.w < 0) q = { -q.w, -q.x, -q.y, -q.z }; double s = sqrt(q.x*q.x+q.y*q.y+q.z*q.z); double k = s > 1e-12 ? 2 * atan2(s, q.w) / s : 2; return { q.x*k, q.y*k, q.z*k }; }
constexpr double CYCLE = 16, STILL = 6;
inline double PhaseTime(double t) { return fmod(t, CYCLE); }
// 0 while still, eases to 1 during motion, back to 0 before the cycle ends
inline double Envelope(double c) { auto s = [](double u) { u = u < 0 ? 0 : u > 1 ? 1 : u; return u * u * (3 - 2 * u); }; return s(c - STILL) * s(CYCLE - 0.2 - c); }
// device 0 = headset, 1 = left hand, 2 = right hand
inline Pose Truth(int d, double t) {
	double c = PhaseTime(t), e = Envelope(c), u = c - STILL, r = PI / 180;
	if (d == 0) {
		Q4 q = Mul(Axis(0, 1, 0, (120 + e * 40 * sin(2 * PI * 0.8 * u)) * r), Axis(1, 0, 0, (15 + e * 15 * sin(2 * PI * 1.1 * u)) * r));
		return { { 1.6 + e * 0.08 * sin(2 * PI * u), 1.5 + e * 0.02 * sin(4 * PI * u), 0.3 + e * 0.05 * cos(2 * PI * 0.7 * u) }, q };
	}
	double s = d == 1 ? -1 : 1;
	Q4 q = Mul(Axis(0, 1, 0, (90 + s * 20 + e * 50 * sin(2 * PI * 1.1 * u + s)) * r), Axis(1, 0, 0, (-30 + e * 30 * sin(2 * PI * 0.9 * u)) * r));
	return { { 1.3 + e * 0.2 * sin(2 * PI * 1.2 * u), 1.1 + e * 0.15 * sin(2 * PI * 0.9 * u + s), 0.3 + s * 0.2 + e * 0.1 * sin(2 * PI * 0.8 * u) }, q };
}
