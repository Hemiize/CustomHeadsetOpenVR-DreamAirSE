// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Runs the driver's turn rate code on a recording of a real headset (attached to upstream issue #150) and on made-up faults.
#include "../CustomHeadsetOpenVR/src/Helpers/PoseTurnRate.h"
#include "truth.h"
#include <cstdarg>
#include <cstdio>
#include <vector>
#include <algorithm>
#include <random>
void DriverLog(const char* f, ...) { va_list a; va_start(a, f); printf("   log: "); vprintf(f, a); printf("\n"); va_end(a); }
struct Row { double t; Q4 q; V3 w; };
static Q4 Exp(V3 v) { double a = sqrt(v.x * v.x + v.y * v.y + v.z * v.z); return a > 1e-9 ? Axis(v.x / a, v.y / a, v.z / a, a) : Q4{ 1, v.x / 2, v.y / 2, v.z / 2 }; }
static double Len(V3 v) { return sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
static V3 Feed(PoseTurnRate& r, double t, Q4 q, V3 w) { float o[4] = { (float)q.x, (float)q.y, (float)q.z, (float)q.w }, g[3] = { (float)w.x, (float)w.y, (float)w.z }; r.Update(t, o, g); return { r.velocity[0], r.velocity[1], r.velocity[2] }; }
static int bad; static void Check(const char* what, double is, double limit) { bad += !(is <= limit); printf("%-66s %7.3f (limit %.3f) %s\n", what, is, limit, is <= limit ? "ok" : "FAULT"); }
int main() {
	std::vector<Row> rows; FILE* f = fopen("recording-crystal-og.txt", "r"); char line[600]; double x;
	while (f && fgets(line, 600, f)) { Row r; if (sscanf(line, "%lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", &r.t, &x, &x, &x, &r.q.w, &r.q.x, &r.q.y, &r.q.z, &x, &x, &x, &r.w.x, &r.w.y, &r.w.z) == 14) rows.push_back(r); }
	const bool recorded = rows.size() >= 1000; if (!recorded) printf("recording-crystal-og.txt: not there, skipped\n");
	for (int yaw : { 0, 45, 90, 180 }) { if (!recorded) break;
		PoseTurnRate rate("the headset"); double sum[3] = {}, still = 0; int n = 0; const int ahead = 20; // 40 ms
		for (size_t i = 0; i + ahead < rows.size(); i++) {
			V3 g = Rot(Axis(0, 1, 0, yaw * PI / 180), rows[i].w), w = Feed(rate, rows[i].t, rows[i].q, g); double dt = rows[i + ahead].t - rows[i].t;
			auto error = [&](V3 v) { return Len(Log(Mul(Inv(Mul(rows[i].q, Exp({ v.x * dt, v.y * dt, v.z * dt }))), rows[i + ahead].q))) * 180 / PI; };
			if (rows[i].t > 38.62 && rows[i].t < 39.9) { double a = error(w), b = error(g), c = error({}); sum[0] += a * a; sum[1] += b * b; sum[2] += c * c; n++; } else if (rows[i].t > 37.05 && rows[i].t < 38.4) still = (std::max)(still, error(w));
		}
		for (double& s : sum) s = sqrt(s / n);
		printf("real movement, recentred by %3d deg: 40 ms ahead, Pimax's value %.2f deg off, no prediction %.2f\n", yaw, sum[1], sum[2]); Check("   this driver", sum[0], 0.9); /* one second of tremor on another headset, where the acceleration costs 0.28; it gains on every device of the Dream Air SE */ Check("   this driver, lying still, worst", still, 0.06);
	}
	std::mt19937 g(1); std::normal_distribution<double> noise(0, 1);
	auto run = [&](double hz, double degPerSec, double noiseDeg, double stepDeg, double from, bool tellSpeed = true) { // worst error of the turn rate in degrees after 30 ms
		PoseTurnRate r("x"); double worst = 0; Q4 fix = Axis(0, 1, 0, 0); for (int i = 0; i < hz; i++) { double t = i / hz, a = degPerSec * t * PI / 180; if (i == (int)(hz / 2)) fix = Axis(0, 1, 0, stepDeg * PI / 180);
			Q4 q = Mul(fix, Mul(Axis(0, 1, 0, 1), Mul(Axis(1, 0, 0, a), Axis(0, 0, 1, noiseDeg * PI / 180 * noise(g))))); V3 real = { degPerSec * PI / 180, 0, 0 }, w = Feed(r, 10 + t, q, tellSpeed ? Rot(Axis(0, 1, 0, 2), V3{ real.x + 0.02, 0, 0 }) : V3{});
			if (t >= from) worst = (std::max)(worst, Len({ w.x - real.x, w.y - real.y, w.z - real.z }) * 0.03 * 180 / PI); } return worst; };
	for (double hz : { 500., 400., 120. }) for (double dps : { 0., 100., 1500. }) { char n[99]; sprintf_s(n, "steady %.0f deg/s at %.0f Hz", dps, hz); Check(n, run(hz, dps, 0, 0, 0.02), (std::max)(0.01, 0.035)); }
	Check("recentred by 170 deg while turning at 100 deg/s", run(500, 100, 0.0005, 170, 0.02), 0.15);
	Check("recentred by 170 deg while still", run(500, 0, 0.0005, 170, 0.02), 0.15);
	Check("tracking corrected by 0.15 deg while still", run(500, 0, 0.0005, 0.15, 0.02), 0.15);
	Check("tracking corrected by 1 deg while turning at 60 deg/s", run(500, 60, 0.0005, 1, 0.02), 0.2);
	Check("noise of 0.03 deg while still", run(500, 0, 0.03, 0, 0.02), 0.15);
	Check("runtime reports no turn rate at all, 100 deg/s", run(500, 100, 0, 0, 0.02, false), 0.02);
	{ PoseTurnRate r("x"); V3 w = {}; for (int i = 0; i < 200; i++) { double t = i * 0.002, a = (std::min)(i, 100) * 0.01; w = Feed(r, 10 + t, Axis(1, 0, 0, a), i > 100 ? V3{} : V3{ 5, 0, 0 }); if (i == 101) Check("held still by Pimax: turn rate right after", Len(w), 0); } }
	{ PoseTurnRate r("x"); V3 w = {}; for (int i = 0; i < 200; i++) { double t = i * 0.002, a = (std::min)(i, 100) * 0.01; w = Feed(r, 10 + t, Axis(1, 0, 0, a), { 5, 0, 0 }); if (i == 112) Check("pose frozen because it is lost: turn rate after 24 ms", Len(w), 0); } }
	auto flick = [&](bool taught) { // worst error in degrees of the orientation predicted 30 ms ahead
		PoseTurnRate r("x"); double worst = 0; Q4 q{ 1, 0, 0, 0 }, twist = Axis(0, 1, 0, 130 * PI / 180); double t = 0; if (taught) for (int i = 0; i < 1000; i++, t += 0.002) { V3 w = { 2 * sin(5 * t), 2 * cos(4 * t), sin(7 * t) }; Feed(r, 10 + t, q, Rot(twist, w)); q = Mul(q, Exp({ w.x * 0.002, w.y * 0.002, w.z * 0.002 })); }
		Q4 at = q; for (int i = 0; i < 200; i++, t += 0.002) { double s = i * 0.002 * 80; q = Mul(at, Axis(1, 0, 0, 0.5 * s * i * 0.002)); V3 w = Feed(r, 10 + t, q, Rot(twist, V3{ s, 0, 0 })); if (i > 10) worst = (std::max)(worst, Len({ (w.x - s) * 0.03 - 0.5 * 80 * 0.03 * 0.03, w.y * 0.03, w.z * 0.03 }) * 180 / PI); } return worst; };
	Check("hand flicked with 80 rad/s2, 30 ms ahead, twist not learned yet", flick(false), 3.2); Check("hand flicked with 80 rad/s2, 30 ms ahead, twist learned", flick(true), 1.0);
	for (int yaw : { 0, 5, 90, 130, 179, 180 }) for (int mount : { 0, 15 }) { // how quickly it learns, and that a recenter while turning does no harm
		PoseTurnRate r("x"); Q4 q{ 1, 0, 0, 0 }, twist = Mul(Axis(0, 1, 0, yaw * PI / 180), Axis(1, 0, 0, mount * PI / 180)); double late = 0, after = 0, end = 0; for (int i = 0; i < 4000; i++) { double t = i * 0.002; V3 w = { 2 * sin(5 * t), 2 * cos(4 * t), sin(7 * t) }, o = Feed(r, 10 + t, q, Rot(twist, w)); double e = Len({ o.x - w.x, o.y - w.y, o.z - w.z }) * 0.03 * 180 / PI;
			if (i > 1000 && i < 2000) late = (std::max)(late, e); if (i >= 2000 && i < 3000) after = (std::max)(after, e); if (i >= 3000) end = (std::max)(end, e); if (i == 1999) { q = Mul(Axis(0, 1, 0, 2), q); twist = Mul(Axis(0, 1, 0, 2), twist); } q = Mul(q, Exp({ w.x * 0.002, w.y * 0.002, w.z * 0.002 })); }
		char n[99]; sprintf_s(n, "twist %d/%d deg, off after 2 s of turning", yaw, mount); Check(n, late, 0.35); sprintf_s(n, "   recentred by 115 deg while turning, worst"); Check(n, after, 0.35); sprintf_s(n, "   2 s later"); Check(n, end, 0.35); }
	{ PoseTurnRate r("x"); double worst = 0; for (int i = 0; i < 300; i++) { bool gap = i > 150 && i < 170; if (gap) continue; double t = i * 0.002; V3 w = Feed(r, 10 + t, Axis(1, 0, 0, 2 * t), { 2, 0, 0 }); if (i > 10) worst = (std::max)(worst, fabs(w.x - 2)); } Check("no data for 40 ms while turning at 115 deg/s, rad/s off", worst, 0.01); }
	{ PoseTurnRate r("x"); float zero[4] = {}, w[3] = { 1, 1, 1 }; r.Update(1, zero, w); float nan[4] = { NAN, NAN, NAN, NAN }; r.Update(2, nan, w); Check("empty and invalid orientations", Len({ r.velocity[0], r.velocity[1], r.velocity[2] }), 0); }
	printf(bad ? "FAILED %d\n" : "all passed\n", bad); return bad;
}
