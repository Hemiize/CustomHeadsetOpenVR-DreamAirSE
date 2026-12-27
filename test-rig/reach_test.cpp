// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// A controller that tracking lets fly away: made up cases and both recordings, through the driver's own PoseJumpSmoother and
// PoseReachLimit in the order of UpdateTrackingState.
#include "../CustomHeadsetOpenVR/src/Helpers/PoseVelocity.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseJumpSmoother.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseReachLimit.h"
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>
static int logs = 0; void DriverLog(const char* f, ...) { if (std::string(f).find("Holding") == 0) logs++; }
using namespace DirectX;
static int bad = 0;
static void Check(const char* what, bool ok, const char* f, ...) { printf("%-7s %-46s ", ok ? "ok" : "FAULT", what); va_list a; va_start(a, f); vprintf(f, a); va_end(a); puts(""); bad += !ok; }
struct Result { double farthest = 0, step = 0, held = 0, end = 0; };
// x(t) along one axis from the head, velocity as the sensors would report it
static Result Run(double seconds, std::function<double(double)> x, std::function<double(double)> v, std::function<bool(double)> head = [](double) { return true; }) {
	PoseVelocity vel("t"); PoseJumpSmoother jump("t"); PoseReachLimit reach("t"); Result r; double last = 0;
	for (int i = 0; i * 0.002 < seconds; i++) {
		const double t = 100 + i * 0.002; const float p[3] = { 0, 0, (float)x(i * 0.002) }, w[3] = { 0, 0, (float)v(i * 0.002) };
		vel.Update(t, t, p, w); XMVECTOR a = XMVectorSet(p[0], p[1], p[2], 0), q = XMQuaternionIdentity(); jump.Update(t, t, a, q, vel.jump);
		double s[3] = { XMVectorGetX(a), XMVectorGetY(a), XMVectorGetZ(a) }, u[3] = { w[0], w[1], w[2] };
		if (head(i * 0.002)) reach.Update(t, { 0, 0, 0 }, { p[0], p[1], p[2] }, { w[0], w[1], w[2] }, s, u); else reach.Reset();
		if (i) r.step = (std::max)(r.step, fabs(s[2] - last)); last = s[2]; r.farthest = (std::max)(r.farthest, fabs(s[2])); r.held += reach.IsHeld() * 0.002; r.end = s[2];
	}
	return r;
}
int main() {
	auto fly = [](double t) { return t < 1 ? 0.5 : t < 1.8 ? 0.5 + 2.5 * (t - 1) : t < 2.6 ? 2.5 : 0.6; }; auto flyV = [](double t) { return t >= 1 && t < 1.8 ? 2.5 : 0.; };
	Result r = Run(4, fly, flyV); Check("flies off at 2.5 m/s, snaps back", r.farthest < 1.35 && r.step < 0.03 && fabs(r.end - 0.6) < 1e-3, "farthest %.2f m, largest step %.1f mm, held %.2f s, ends %.3f m", r.farthest, r.step * 1000, r.held, r.end);
	r = Run(8, [](double t) { return t < 1 ? 0.5 : t < 1.8 ? 0.5 + 2.5 * (t - 1) : 2.5; }, flyV); Check("flies off and stays, let go after 2 s", fabs(r.end - 2.5) < 1e-3 && r.held < 2.1 && r.step < 0.05, "ends %.3f m, held %.2f s, largest step %.1f mm", r.end, r.held, r.step * 1000);
	r = Run(6, [](double t) { return 0.5 + 0.8 * (std::min)(t, 3.); }, [](double t) { return t < 3 ? 0.8 : 0.; }); Check("put down far away at 0.8 m/s", r.held == 0 && fabs(r.end - 2.9) < 1e-3, "held %.2f s, ends %.3f m", r.held, r.end);
	r = Run(6, [](double t) { return 0.65 + 0.45 * sin(9 * t); }, [](double t) { return 4.05 * cos(9 * t); }); Check("wild swings within reach, 4 m/s to 1.1 m", r.held == 0, "held %.2f s, farthest %.2f m", r.held, r.farthest);
	r = Run(6, [](double t) { return 2 + 0.3 * sin(2 * t); }, [](double t) { return 0.6 * cos(2 * t); }); Check("lies and is moved far away from the head", r.held == 0, "held %.2f s", r.held);
	r = Run(4, fly, flyV, [](double) { return false; }); Check("head not tracked: nothing is held", r.held == 0 && r.farthest > 2.4, "farthest %.2f m", r.farthest);
	r = Run(4, [&](double t) { return t < 1.8 ? fly(t) : t < 2.6 ? 2.5 - 2.4 * (t - 1.8) : 0.58; }, [](double t) { return t >= 1 && t < 1.8 ? 2.5 : t >= 1.8 && t < 2.6 ? -2.4 : 0.; }); Check("comes back without a jump", r.step < 0.05 && fabs(r.end - 0.58) < 1e-3, "largest step %.1f mm, ends %.3f m", r.step * 1000, r.end);
	// After a lost connection the controllers get other coordinates. They have to be there at once, not to fly through the room.
	for (double leaving : { 0., 2.5 }) { double between = 0; auto place = [&](double t) { return t < 1 ? 11 + leaving * (t > .9 ? t - .9 : 0) : 0.5; }; PoseVelocity vel("t"); PoseJumpSmoother jump("t"); PoseReachLimit reach("t");
		for (int i = 0; i < 1000; i++) { const double t = 100 + i * 0.002; const float p[3] = { 0, 0, (float)place(i * 0.002) }, w[3] = { 1e-6f, 0, (float)(i >= 450 && i < 500 ? leaving : 0) }; vel.Update(t, t, p, w); XMVECTOR a = XMVectorSet(0, 0, p[2], 0), q = XMQuaternionIdentity(); jump.Update(t, t, a, q, vel.jump); double s[3] = { 0, 0, XMVectorGetZ(a) }, u[3] = { 0, 0, w[2] }; reach.Update(t, { 0, 0, 0 }, { 0, 0, p[2] }, { 0, 0, w[2] }, s, u); between += (s[2] > 0.6 && s[2] < 10.9) * 0.002; }
		Check(leaving ? "gets other coordinates while it is held" : "gets other coordinates, 11 m away", between == 0, "%.3f s between the two places", between); }
	for (const char* name : { "recording-dream-air-se-worn.txt", "recording-dream-air-se.txt", "recording-crystal-og.txt" }) {
		FILE* f = fopen(name, "r"); if (!f) { printf("%s: not there, skipped\n", name); continue; }
		struct Row { double asked, t; int flags; float q[4], p[3], w[3], v[3]; } row, head = {}; int d; PoseVelocity vel[3] = { PoseVelocity("h"), PoseVelocity("l"), PoseVelocity("r") }; PoseJumpSmoother jump[3] = { PoseJumpSmoother("h"), PoseJumpSmoother("l"), PoseJumpSmoother("r") }; PoseReachLimit reach[3] = { PoseReachLimit("h"), PoseReachLimit("l"), PoseReachLimit("r") }; double held[3] = {}, before[3] = {}, after[3] = {}, last[3] = {}; int touched = 0;
		while (fscanf(f, "%d %lf %lf %d %f %f %f %f %f %f %f %f %f %f %f %f %f", &d, &row.asked, &row.t, &row.flags, row.q, row.q + 1, row.q + 2, row.q + 3, row.p, row.p + 1, row.p + 2, row.w, row.w + 1, row.w + 2, row.v, row.v + 1, row.v + 2) == 17) {
			if (d == 0) { head = row; continue; } if (d > 2) continue; if (row.flags != 3) { vel[d].Reset(); jump[d].Reset(); reach[d].Reset(); continue; }
			vel[d].Update(row.t, row.asked, row.p, row.v); XMVECTOR a = XMVectorSet(row.p[0], row.p[1], row.p[2], 0), q = XMVectorSet(row.q[0], row.q[1], row.q[2], row.q[3]); jump[d].Update(row.asked, row.t, a, q, vel[d].jump);
			double s[3] = { XMVectorGetX(a), XMVectorGetY(a), XMVectorGetZ(a) }, u[3] = {}, o[3] = { s[0], s[1], s[2] }; const double h[3] = { head.p[0], head.p[1], head.p[2] }; if (head.flags & 2) reach[d].Update(row.asked, h, { row.p[0], row.p[1], row.p[2] }, { row.v[0], row.v[1], row.v[2] }, s, u);
			double x = 0, y = 0; for (int i = 0; i < 3; i++) { x += (o[i] - h[i]) * (o[i] - h[i]); y += (s[i] - h[i]) * (s[i] - h[i]); } before[d] = (std::max)(before[d], sqrt(x)); after[d] = (std::max)(after[d], sqrt(y)); if (reach[d].IsHeld()) held[d] += (std::min)(row.asked - last[d], 0.1); last[d] = row.asked; }
		fclose(f); Check(name, held[1] + held[2] < 4, "farthest left %.2f -> %.2f, right %.2f -> %.2f m, held %.2f / %.2f s", before[1], after[1], before[2], after[2], held[1], held[2]);
	}
	puts(bad ? "FAILED" : "all passed"); return bad;
}
