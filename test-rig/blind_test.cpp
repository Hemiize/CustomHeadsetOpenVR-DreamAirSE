// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Controllers that the cameras lose while Pimax goes on moving them: made up cases and the recordings, through the driver's own
// PoseJumpSmoother and PoseBlindReturn in the order of UpdateTrackingState.
#include "../CustomHeadsetOpenVR/src/Helpers/PoseVelocity.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseJumpSmoother.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseBlindReturn.h"
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <random>
#include <vector>
void DriverLog(const char*, ...) {}
using namespace DirectX;
static int bad = 0;
static void Check(const char* what, bool ok, const char* f, ...) { printf("%-7s %-50s ", ok ? "ok" : "FAULT", what); va_list a; va_start(a, f); vprintf(f, a); va_end(a); puts(""); bad += !ok; }
// One controller through both filters. shown is the result.
struct Chain {
	PoseVelocity vel{ "t" }; PoseJumpSmoother jump{ "t" }; PoseBlindReturn blind{ "t" }; double shown[3] = {}, plain[3] = {}, speed[3] = {};
	void Reset() { vel.Reset(); jump.Reset(); blind.Reset(); }
	void Add(double now, double t, const float (&p)[3], const float (&v)[3], const float (&q)[4]) {
		vel.Update(t, now, p, v); XMVECTOR a = XMVectorSet(p[0], p[1], p[2], 0), r = XMVectorSet(q[0], q[1], q[2], q[3]); jump.Update(now, t, a, r, vel.jump);
		XMFLOAT4 s; XMStoreFloat4(&s, a); shown[0] = plain[0] = s.x; shown[1] = plain[1] = s.y; shown[2] = plain[2] = s.z; for (int i = 0; i < 3; i++) speed[i] = v[i];
		blind.Update(t, { p[0], p[1], p[2] }, { v[0], v[1], v[2] }, shown, speed);
	}
};
static double Distance(const double (&a)[3], const double (&b)[3]) { return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2])); }
struct Result { double off = 0, step = 0, atFind = 0, plainAtFind = 0, end = 0; int returns = 0; };
// The hand moves along x(t). Cameras correct every 32 ms, by millimeters, unless blind(t). Then the sensors drift away at drift m/s for half a second and stop.
static Result Run(double seconds, std::function<double(double)> x, std::function<bool(double)> blind, double drift, double steps = 0.002) {
	Chain c; Result r; std::mt19937 g(1); std::normal_distribution<double> n(0, 1); double off = 0, since = -1, stop = 0, last = 0; bool was = false;
	for (int i = 0; i * 0.002 < seconds; i++) {
		const double s = i * 0.002, v = (x(s + 1e-4) - x(s - 1e-4)) / 2e-4; const bool b = blind(s); double shownV = v, p;
		if (b) { if (since < 0) since = s; if (s - since < 0.5) { off += (drift - v) * 0.002; shownV = drift; stop = x(s) + off; p = stop; } else { p = stop; shownV = 0; off = p - x(s); } }
		else { since = -1; if (i % 16 == 0) off = steps * n(g); p = x(s) + off; }
		const float pos[3] = { (float)p, 0, 0 }, w[3] = { (float)shownV, 0, 0 }, q[4] = { 0, 0, 0, 1 }; c.Add(50 + s, 50 + s, pos, w, q);
		const double e = fabs(c.shown[0] - x(s)); if (!b && !was) r.off = (std::max)(r.off, fabs(c.shown[0] - c.plain[0])); if (i) r.step = (std::max)(r.step, fabs(c.shown[0] - last)); last = c.shown[0];
		if (b) { r.atFind = e; r.plainAtFind = fabs(p - x(s)); } was = was || b; if (c.blind.IsReturning()) r.returns++; r.end = e;
	}
	return r;
}
int main() {
	auto never = [](double) { return false; }; auto from2 = [](double d) { return [d](double t) { return t >= 2 && t < 2 + d; }; }; auto rest = [](double) { return 0.3; }; auto swing = [](double t) { return 0.3 * sin(5 * t); }; auto slow = [](double t) { return 0.03 * sin(t); };
	Result r = Run(6, rest, from2(1.5), 0.4); Check("drifts off at 0.4 m/s and stops", r.atFind < 0.01 && r.step < 0.01 /* the corrections in view are as large */ && r.end < 0.01, "found %.0f mm away instead of %.0f, largest step %.1f mm", r.atFind * 1000, r.plainAtFind * 1000, r.step * 1000);
	r = Run(6, swing, never, 0); Check("swings at 1.5 m/s in view", r.returns == 0 && r.off == 0, "touched for %d poses", r.returns);
	r = Run(6, slow, never, 0, 0.0008); Check("slow hand in view, small corrections", r.off < 0.002, "at most %.1f mm changed", r.off * 1000);
	r = Run(6, swing, from2(0.25), 1.4); Check("out of view for a quarter of a second", r.returns == 0, "touched for %d poses", r.returns);
	r = Run(6, swing, never, 0, 0); Check("a runtime without camera steps, fast", r.returns == 0, "touched for %d poses", r.returns);
	r = Run(6, slow, from2(1), 0.3, 0); Check("a runtime without camera steps, lost", r.returns == 0, "touched for %d poses", r.returns);
	r = Run(8, swing, from2(2), -0.6); Check("lost while swinging", r.step < 0.03 && r.end < 0.01, "found %.0f mm away instead of %.0f, largest step %.1f mm, ends %.1f mm off", r.atFind * 1000, r.plainAtFind * 1000, r.step * 1000, r.end * 1000);
	for (const char* name : { "recording-dream-air-se-worn.txt", "recording-dream-air-se.txt", "recording-crystal-og.txt" }) {
		FILE* f = fopen(name, "r"); if (!f) { printf("%s: not there, skipped\n", name); continue; }
		struct Row { double asked, t; int flags; float q[4], p[3], w[3], v[3]; } row; int d; Chain c[3]; double raw[3][3] = {}, before[3][3] = {}, largest[3] = {}, away[3] = {}; bool was[3] = {}; std::vector<double> old, now; int longest = 0; double worse = 0;
		while (fscanf(f, "%d %lf %lf %d %f %f %f %f %f %f %f %f %f %f %f %f %f", &d, &row.asked, &row.t, &row.flags, row.q, row.q + 1, row.q + 2, row.q + 3, row.p, row.p + 1, row.p + 2, row.w, row.w + 1, row.w + 2, row.v, row.v + 1, row.v + 2) == 17) {
			if (d < 1 || d > 2) continue; if (row.flags != 3) { c[d].Reset(); was[d] = false; continue; }
			c[d].Add(row.asked, row.t, row.p, row.v, row.q); const double p[3] = { row.p[0], row.p[1], row.p[2] };
			if (was[d] && !c[d].blind.IsReturning()) { old.push_back(1000 * Distance(raw[d], p)); now.push_back(1000 * Distance(before[d], p)); worse = (std::max)(worse, now.back() - old.back()); }
			was[d] = c[d].blind.IsReturning(); std::copy_n(p, 3, raw[d]); std::copy_n(c[d].shown, 3, before[d]); }
		fclose(f); std::vector<double> o, n; for (size_t i = 0; i < old.size(); i++) if (old[i] > 50) { o.push_back(old[i]); n.push_back(now[i]); } auto mid = [](std::vector<double> v) { if (v.empty()) return 0.; std::sort(v.begin(), v.end()); return v.size() % 2 ? v[v.size() / 2] : (v[v.size() / 2 - 1] + v[v.size() / 2]) / 2; }; auto mean = [](const std::vector<double>& v) { double s = 0; for (double x : v) s += x; return v.empty() ? 0. : s / v.size(); };
		Check(name, worse < 25, "%d returns, %d found over 50 mm away: mean %.0f -> %.0f, median %.0f -> %.0f mm, at most %.0f mm worse", (int)old.size(), (int)o.size(), mean(o), mean(n), mid(o), mid(n), worse);
	}
	puts(bad ? "FAILED" : "all passed"); return bad;
}
