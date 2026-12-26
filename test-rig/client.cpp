// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Asks SteamVR for predicted poses and compares them with the known motion.
#include "truth.h"
#include <openvr.h>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <set>
#include <string>
#include <algorithm>
#include <thread>
#include <atomic>
struct Stat { std::vector<double> v; void add(double x) { v.push_back(x); } double q(double f) { if (v.empty()) return -1; std::sort(v.begin(), v.end()); return v[size_t(f * (v.size() - 1))]; } double rms() { double s = 0; for (double x : v) s += x * x; return v.empty() ? -1 : sqrt(s / v.size()); } };
static Q4 FromM(const vr::HmdMatrix34_t& a) { auto& m = a.m; double w = sqrt((std::max)(0.0, 1.0 + m[0][0] + m[1][1] + m[2][2])) / 2, x = sqrt((std::max)(0.0, 1.0 + m[0][0] - m[1][1] - m[2][2])) / 2, y = sqrt((std::max)(0.0, 1.0 - m[0][0] + m[1][1] - m[2][2])) / 2, z = sqrt((std::max)(0.0, 1.0 - m[0][0] - m[1][1] + m[2][2])) / 2; return { w, copysign(x, m[2][1] - m[1][2]), copysign(y, m[0][2] - m[2][0]), copysign(z, m[1][0] - m[0][1]) }; }
// The driver puts the pose at the origin of the controller model. That offset is measured while everything is still.
static Pose offset[3] = { { {}, { 1, 0, 0, 0 } }, { {}, { 1, 0, 0, 0 } }, { {}, { 1, 0, 0, 0 } } };
static Pose Want(int d, double t) { Pose w = Truth(d, t); V3 o = Rot(w.q, offset[d].p); return { { w.p.x + o.x, w.p.y + o.y, w.p.z + o.z }, Mul(w.q, offset[d].q) }; }
static void MeasureOffset(vr::IVRSystem* s, const int (&idx)[3]) {
	while (PhaseTime(Now()) < 1 || PhaseTime(Now()) > STILL - 1.5) Sleep(5);
	V3 p[3] = {}; Q4 q[3] = {}; int n[3] = {};
	for (int i = 0; i < 300; i++, Sleep(3)) { vr::TrackedDevicePose_t a[16]; s->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, 0, a, 16); for (int d = 1; d < 3; d++) { if (idx[d] < 0 || !a[idx[d]].bPoseIsValid) continue; Pose w = Truth(d, Now()); auto& m = a[idx[d]].mDeviceToAbsoluteTracking; Q4 r = Mul(Inv(w.q), FromM(m)); V3 o = Rot(Inv(w.q), { m.m[0][3] - w.p.x, m.m[1][3] - w.p.y, m.m[2][3] - w.p.z }); double g = r.w < 0 ? -1 : 1; p[d] = { p[d].x + o.x, p[d].y + o.y, p[d].z + o.z }; q[d] = { q[d].w + g * r.w, q[d].x + g * r.x, q[d].y + g * r.y, q[d].z + g * r.z }; n[d]++; } }
	for (int d = 1; d < 3; d++) if (n[d]) { double l = sqrt(q[d].w * q[d].w + q[d].x * q[d].x + q[d].y * q[d].y + q[d].z * q[d].z); offset[d] = { { p[d].x / n[d], p[d].y / n[d], p[d].z / n[d] }, { q[d].w / l, q[d].x / l, q[d].y / l, q[d].z / l } }; V3 v = Log(offset[d].q); printf("model offset %s: %.1f %.1f %.1f mm, turned %.2f %.2f %.2f deg\n", d == 1 ? "left" : "right", offset[d].p.x * 1000, offset[d].p.y * 1000, offset[d].p.z * 1000, v.x * 180 / PI, v.y * 180 / PI, v.z * 180 / PI); }
}
int main(int argc, char** argv) {
	double secs = argc > 1 ? atof(argv[1]) : 40; vr::EVRInitError e = vr::VRInitError_None; vr::IVRSystem* s = nullptr;
	for (int i = 0; i < 60 && !s; i++) { s = vr::VR_Init(&e, vr::VRApplication_Background); if (!s) Sleep(500); }
	if (!s) { printf("VR_Init failed: %s\n", vr::VR_GetVRInitErrorAsEnglishDescription(e)); return 1; }
	int idx[3] = { 0, -1, -1 }; double t0 = Now();
	while (Now() - t0 < 40 && (idx[1] < 0 || idx[2] < 0 || !s->IsTrackedDeviceConnected(0))) { for (unsigned i = 1; i < 16; i++) { char b[64] = {}; s->GetStringTrackedDeviceProperty(i, vr::Prop_SerialNumber_String, b, 64); if (!strcmp(b, "PIMAXLEFT")) idx[1] = i; if (!strcmp(b, "PIMAXRIGHT")) idx[2] = i; } Sleep(200); }
	printf("devices: hmd 0, left %d, right %d\n", idx[1], idx[2]); Sleep(4000);
	if (getenv("QUIET")) { /* QUIET=1: only ask for poses 90 times a second, as a game does, to measure what the driver costs */ for (double q = Now(); Now() - q < secs; Sleep(11)) { vr::TrackedDevicePose_t p[16]; s->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0.02f, p, 16); vr::VREvent_t ev; while (s->PollNextEvent(&ev, sizeof ev)) {} } vr::VR_Shutdown(); return 0; }
	{ char b[8] = {}; GetEnvironmentVariableA("MEASURE", b, 8); if (*b) MeasureOffset(s, idx); }
	const double ahead[4] = { 0, 0.011, 0.025, 0.040 }; Stat pe[3][2][4], re[3][2][4]; int bad = 0, n = 0; t0 = Now(); std::set<int> ipds, fovs; double far_[3] = {}, invalid[3] = {}, frozen[3] = {}, lastT = Now(), lastX[3] = {}; std::atomic<bool> run{ true }; std::atomic<int> dist{ 0 }, badDist{ 0 };
	std::thread buzz([&] { while (run) { if (idx[1] > 0) s->TriggerHapticPulse(idx[1], 0, 2000); Sleep(5); } });
	std::thread probe([&] { for (int i = 0; run; i++) { for (int eye = 0; eye < 2; eye++) { vr::DistortionCoordinates_t c = {}; if (s->ComputeDistortion((vr::EVREye)eye, (i % 33) / 32.f, (i / 33 % 33) / 32.f, &c)) { dist++; for (float v : { c.rfRed[0], c.rfRed[1], c.rfGreen[0], c.rfGreen[1], c.rfBlue[0], c.rfBlue[1] }) if (!(fabs(v) < 5)) badDist++; } } if (i % 50 == 0) Sleep(1); } });
	double handWorst[2] = {}; int handValid[2] = {}, handLinks[2] = {}, handWas[2] = { -1, -1 }, headFallback = 0; double headFastest = 0;
	std::set<std::string> seen[2][10]; int inputs = 0;
	 int links = 0, jumps = 0; bool was[3] = { true, true, true }; double lastErr[3] = { NAN, NAN, NAN }, worstStep = 0, lateWorst = 0, lateFar = 0; int lateN = 0;
	while (Now() - t0 < secs) {
		for (int k = 0; k < 4; k++) {
			vr::TrackedDevicePose_t p[16]; double a = Now(); s->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, (float)ahead[k], p, 16); double t = (a + Now()) / 2; double c = PhaseTime(t); int ph = c > 0.5 && c < STILL - 0.2 ? 0 : c > STILL + 0.5 && c < CYCLE - 1 ? 1 : -1;
			if (ph < 0) continue; n++;
			for (int d = 0; d < 3; d++) { if (idx[d] < 0) continue; auto& q = p[idx[d]]; if (!q.bPoseIsValid) { bad++; continue; } Pose w = Want(d, t + ahead[k]); auto& m = q.mDeviceToAbsoluteTracking.m; double dx = m[0][3] - w.p.x, dy = m[1][3] - w.p.y, dz = m[2][3] - w.p.z; V3 r = Log(Mul(FromM(q.mDeviceToAbsoluteTracking), Inv(w.q))); { double deg = sqrt(r.x * r.x + r.y * r.y + r.z * r.z) * 180 / PI, mm = 1000 * sqrt(dx * dx + dy * dy + dz * dz); if (k < 2 && deg > 1.5) { Q4 g = FromM(q.mDeviceToAbsoluteTracking); printf("OUTLIER %s at %.3f, %.0f ms ahead: %.2f deg, %.2f mm, call took %.2f ms, got %.4f %.4f %.4f %.4f want %.4f %.4f %.4f %.4f\n", d ? d == 1 ? "left" : "right" : "head", t, ahead[k] * 1000, deg, mm, (Now() - a) * 1000, g.w, g.x, g.y, g.z, w.q.w, w.q.x, w.q.y, w.q.z); } } pe[d][ph][k].add(1000 * sqrt(dx * dx + dy * dy + dz * dz)); re[d][ph][k].add(180 / PI * sqrt(r.x * r.x + r.y * r.y + r.z * r.z)); }
		}
		{ vr::TrackedDevicePose_t all[vr::k_unMaxTrackedDeviceCount]; s->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, 0, all, vr::k_unMaxTrackedDeviceCount); double tn = Now();
			if (all[0].bPoseIsValid) { double v = 0; for (int i = 0; i < 3; i++) v += all[0].vVelocity.v[i] * all[0].vVelocity.v[i]; headFastest = (std::max)(headFastest, sqrt(v)); if (all[0].eTrackingResult != vr::TrackingResult_Running_OK) headFallback++; }
			for (uint32_t i = 1; i < vr::k_unMaxTrackedDeviceCount; i++) { if (s->GetTrackedDeviceClass(i) != vr::TrackedDeviceClass_Controller) continue; char sn[64] = {}; s->GetStringTrackedDeviceProperty(i, vr::Prop_SerialNumber_String, sn, 64); int h = !strcmp(sn, "PIMAXHANDLEFT") ? 0 : !strcmp(sn, "PIMAXHANDRIGHT") ? 1 : -1; if (h < 0) continue;
				int con = all[i].bDeviceIsConnected; if (handWas[h] >= 0 && handWas[h] != con) handLinks[h]++; handWas[h] = con; if (!all[i].bPoseIsValid) continue; handValid[h]++; Pose p = Truth(h + 1, tn); auto& m = all[i].mDeviceToAbsoluteTracking.m; double e = sqrt(pow(m[0][3] - p.p.x, 2) + pow(m[1][3] - p.p.y, 2) + pow(m[2][3] - p.p.z, 2)); handWorst[h] = (std::max)(handWorst[h], e); } }
		{ double c = fmod(Now() * 2, 10); int k2 = (int)c; if (c - k2 > 0.3 && c - k2 < 0.9) for (int h = 0; h < 2; h++) { vr::VRControllerState_t cs = {}; if (idx[h + 1] > 0 && s->GetControllerState(idx[h + 1], &cs, sizeof cs)) { inputs++; std::string x; for (int b = 0; b < 64; b++) if (cs.ulButtonPressed >> b & 1) x += "b" + std::to_string(b) + " "; for (int a2 = 0; a2 < 5; a2++) if (fabs(cs.rAxis[a2].x) > 0.02 || fabs(cs.rAxis[a2].y) > 0.02) { char q[48]; sprintf_s(q, "axis%d(%.2f,%.2f) ", a2, cs.rAxis[a2].x, cs.rAxis[a2].y); x += q; } seen[h][k2].insert(x.empty() ? "-" : x); } } }
		float l, r, tp, bt; s->GetProjectionRaw(vr::Eye_Left, &l, &r, &tp, &bt); fovs.insert((int)lround((atan(r) - atan(l)) * 1800 / PI));
		ipds.insert((int)lround(s->GetFloatTrackedDeviceProperty(0, vr::Prop_UserIpdMeters_Float) * 1e5));
		vr::TrackedDevicePose_t p[16]; double a = Now(); s->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, 0.025f, p, 16); const double took = Now() - a, t = a + took / 2 + 0.025; const bool late = took > 0.004; if (late) { lateN++; lateWorst = (std::max)(lateWorst, took); }
		for (int d = 0; d < 3; d++) { if (idx[d] < 0) continue; auto& q = p[idx[d]]; if (q.bDeviceIsConnected != was[d]) { links++; was[d] = q.bDeviceIsConnected; } double now = Now(); if (d == 2) { lastT = now; } if (!q.bPoseIsValid) { invalid[d] += 0.003; continue; }
			{ Pose w = Want(d, t); auto& m = q.mDeviceToAbsoluteTracking.m; double e = sqrt(pow(m[0][3] - w.p.x, 2) + pow(m[1][3] - w.p.y, 2) + pow(m[2][3] - w.p.z, 2)); if (late) lateFar = (std::max)(lateFar, e); else if (e > far_[d]) far_[d] = e; if (m[0][3] == lastX[d]) frozen[d] += 0.003; lastX[d] = m[0][3]; }
			Pose w = Want(d, t); if (late) continue; double x = 1000 * (q.mDeviceToAbsoluteTracking.m[0][3] - w.p.x), st = fabs(x - lastErr[d]); lastErr[d] = x; if (d) { if (st > 30) jumps++; if (st > worstStep) worstStep = st; } }
		Sleep(3);
	}
	const char* D[3] = { "head", "left", "right" }; const char* P[2] = { "still ", "moving" };
	printf("%d samples, %d invalid poses\n%-6s %-7s %-8s %12s %12s %12s %12s\n", n, bad, "device", "phase", "ahead", "pos rms mm", "pos p99 mm", "rot rms deg", "rot p99 deg");
	for (int d = 0; d < 3; d++) for (int ph = 0; ph < 2; ph++) for (int k = 0; k < 4; k++) printf("%-6s %-7s %4.0f ms  %12.2f %12.2f %12.3f %12.3f\n", D[d], P[ph], ahead[k] * 1000, pe[d][ph][k].rms(), pe[d][ph][k].q(.99), re[d][ph][k].rms(), re[d][ph][k].q(.99));
	printf("interrupted queries left out %d, longest %.0f ms, would have been %.2f m off\n", lateN, lateWorst * 1000, lateFar);
	printf("distinct IPD values seen %d | connect/disconnect changes %d | hand jumps over 30 mm %d, worst %.0f mm\n", (int)ipds.size(), links, jumps, worstStep);
	run = false; probe.join(); buzz.join();
	for (int d = 0; d < 3; d++) printf("%s: furthest from the truth while valid %.2f m, invalid about %.1f s, frozen about %.1f s\n", D[d], far_[d], invalid[d], frozen[d]);
	printf("fastest headset velocity %.2f m/s | samples with rotation only %d\n", headFastest, headFallback);
	for (int h = 0; h < 2; h++) if (handWas[h] >= 0) printf("camera hand %d: %d valid samples, worst error %.0f mm, appeared/disappeared %d times\n", h, handValid[h], handWorst[h] * 1000, handLinks[h]);
	const char* C[10] = { "pi", "menu", "trigger", "grip", "touchpad", "stick click", "A/X", "B/Y", "stick 0.6,-0.3", "nothing" };
	for (int k2 = 0; k2 < 10 && inputs; k2++) { printf("control %-14s", C[k2]); for (int h = 0; h < 2; h++) { printf(" | %s:", h ? "right" : "left"); for (auto& x : seen[h][k2]) printf(" [%s]", x.c_str()); } printf("\n"); }
	uint32_t hidden[2] = { s->GetHiddenAreaMesh(vr::Eye_Left).unTriangleCount, s->GetHiddenAreaMesh(vr::Eye_Right).unTriangleCount };
	printf("distinct FOV values seen %d | distortion queries %d, bad %d | hidden area triangles %u %u\n", (int)fovs.size(), (int)dist, (int)badDist, hidden[0], hidden[1]);
	vr::VR_Shutdown();
}
