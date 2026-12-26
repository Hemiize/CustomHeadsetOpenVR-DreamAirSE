// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Asks SteamVR for predicted poses of the real headset and compares each with where the device really was at that time.
#include "truth.h"
#include <openvr.h>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <string>
#include <algorithm>
struct S { double t; bool ok; V3 p; Q4 q; };
static Q4 Q(const vr::HmdMatrix34_t& a) { auto& m = a.m; double w = sqrt((std::max)(0.0, 1.0 + m[0][0] + m[1][1] + m[2][2])) / 2, x = sqrt((std::max)(0.0, 1.0 + m[0][0] - m[1][1] - m[2][2])) / 2, y = sqrt((std::max)(0.0, 1.0 - m[0][0] + m[1][1] - m[2][2])) / 2, z = sqrt((std::max)(0.0, 1.0 - m[0][0] - m[1][1] + m[2][2])) / 2; return { w, copysign(x, m[2][1] - m[1][2]), copysign(y, m[0][2] - m[2][0]), copysign(z, m[1][0] - m[0][1]) }; }
static double Len(V3 v) { return sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
static double Rms(std::vector<double>& v, double& p99) { if (v.empty()) return p99 = -1; std::sort(v.begin(), v.end()); p99 = v[size_t(.99 * (v.size() - 1))]; size_t n = size_t(.999 * v.size()); double s = 0; for (size_t i = 0; i < n; i++) s += v[i] * v[i]; return n ? sqrt(s / n) : 0; }
int main(int argc, char** argv) {
	double secs = argc > 1 ? atof(argv[1]) : 60; vr::EVRInitError e; vr::IVRSystem* s = nullptr; for (int i = 0; i < 60 && !s; i++) { s = vr::VR_Init(&e, vr::VRApplication_Background); if (!s) Sleep(500); } if (!s) return 1;
	const float A[4] = { 0, .011f, .025f, .04f }; std::vector<S> r[3][4]; double t0 = Now(), lastB = 0; int idx[3] = { 0, -1, -1 };
	while (Now() - t0 < secs) {
		if (Now() - lastB > 1) { lastB = Now(); for (unsigned i = 1; i < 16; i++) { char b[64] = {}; s->GetStringTrackedDeviceProperty(i, vr::Prop_SerialNumber_String, b, 64); if (!strcmp(b, "PIMAXLEFT")) idx[1] = i; if (!strcmp(b, "PIMAXRIGHT")) idx[2] = i; } }
		for (int k = 0; k < 4; k++) { vr::TrackedDevicePose_t p[16]; double a = Now(); s->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, A[k], p, 16); double t = (a + Now()) / 2; for (int d = 0; d < 3; d++) if (idx[d] >= 0) { auto& q = p[idx[d]]; auto& m = q.mDeviceToAbsoluteTracking; r[d][k].push_back({ t + A[k], q.bPoseIsValid && q.bDeviceIsConnected, { m.m[0][3], m.m[1][3], m.m[2][3] }, Q(m) }); } }
		Sleep(2);
	}
	const char* N[3] = { "head", "left", "right" };
	for (int d = 0; d < 3; d++) { auto& z = r[d][0]; int ok = 0; double lo = 1e9, hi = -1e9, step = 0; for (size_t i = 0; i < z.size(); i++) if (z[i].ok) { ok++; lo = (std::min)(lo, z[i].p.y); hi = (std::max)(hi, z[i].p.y); if (i && z[i - 1].ok) step = (std::max)(step, 1000 * Len({ z[i].p.x - z[i - 1].p.x, z[i].p.y - z[i - 1].p.y, z[i].p.z - z[i - 1].p.z })); }
		printf("%s: %d samples, %d valid, height %.2f to %.2f m, largest step %.0f mm\n", N[d], (int)z.size(), ok, lo, hi, step);
		for (int k = 1; k < 4; k++) { std::vector<double> mv, rest, tu, nmv, ntu; size_t j = 0; for (size_t i = 0; i < r[d][k].size(); i++) { auto& x = r[d][k][i]; while (j + 1 < z.size() && z[j + 1].t < x.t) j++; if (j + 1 >= z.size() || !x.ok || !z[i].ok || !z[j].ok || !z[j + 1].ok || z[j + 1].t - z[j].t > 0.02) continue;
				double f = (x.t - z[j].t) / (z[j + 1].t - z[j].t); V3 p = { z[j].p.x + f * (z[j + 1].p.x - z[j].p.x), z[j].p.y + f * (z[j + 1].p.y - z[j].p.y), z[j].p.z + f * (z[j + 1].p.z - z[j].p.z) }; Q4 g = f < .5 ? z[j].q : z[j + 1].q;
				V3 dn = { p.x - z[i].p.x, p.y - z[i].p.y, p.z - z[i].p.z }; double none = 1000 * Len(dn), err = 1000 * Len({ p.x - x.p.x, p.y - x.p.y, p.z - x.p.z }), rn = 180 / PI * Len(Log(Mul(Inv(z[i].q), g))), re = 180 / PI * Len(Log(Mul(Inv(x.q), g))); if (none > 150) continue;
				if (none > 50 * A[k]) { mv.push_back(err); nmv.push_back(none); } else rest.push_back(err); if (rn > 30 * A[k]) { tu.push_back(re); ntu.push_back(rn); } }
			double a, b, c, u, v, A1 = Rms(mv, a), B = Rms(rest, b), C = Rms(tu, c), U = Rms(nmv, u), V = Rms(ntu, v); printf("  %2.0f ms ahead: moving %.2f/%.2f mm (without prediction %.2f), at rest %.2f/%.2f mm, turning %.2f/%.2f deg (without prediction %.2f)  [%d %d %d]\n", A[k] * 1000, A1, a, U, B, b, C, c, V, (int)mv.size(), (int)rest.size(), (int)tu.size()); } }
	vr::VR_Shutdown();
}
