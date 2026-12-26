// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Replays a recording of a Dream Air SE made with record.exe through the driver's own velocity code.
#include "../CustomHeadsetOpenVR/src/Helpers/PoseVelocity.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseTurnRate.h"
#include "../CustomHeadsetOpenVR/src/Helpers/PoseVelocityOffset.h"
#include "truth.h"
#include <cstdarg>
#include <cstdio>
#include <vector>
#include <algorithm>
void DriverLog(const char* f, ...) { va_list a; va_start(a, f); printf("   log: "); vprintf(f, a); printf("\n"); va_end(a); }
struct Row { double asked, t; int flags; float q[4], p[3], w[3], v[3]; };
static double Len(V3 v) { return sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
static Q4 Exp(V3 v) { double a = Len(v); return a > 1e-9 ? Axis(v.x / a, v.y / a, v.z / a, a) : Q4{ 1, v.x / 2, v.y / 2, v.z / 2 }; }
struct Err { std::vector<double> v; double q(double f) { if (v.empty()) return -1; std::sort(v.begin(), v.end()); return v[size_t(f * (v.size() - 1))]; } double rms() { double s = 0; size_t n = 0; double top = q(.999); for (double x : v) if (x <= top) { s += x * x; n++; } return n ? sqrt(s / n) : -1; } };
int main() {
	std::vector<Row> rows[3]; FILE* f = fopen("recording-dream-air-se.txt", "r"); int d; Row r;
	while (f && fscanf(f, "%d %lf %lf %d %f %f %f %f %f %f %f %f %f %f %f %f %f", &d, &r.asked, &r.t, &r.flags, r.q, r.q + 1, r.q + 2, r.q + 3, r.p, r.p + 1, r.p + 2, r.w, r.w + 1, r.w + 2, r.v, r.v + 1, r.v + 2) == 17) rows[d].push_back(r);
	const char* N[3] = { "head", "left", "right" };
	for (d = 0; d < 3; d++) {
		PoseVelocity vel(N[d], d ? PoseVelocity::hand : PoseVelocity::head); PoseTurnRate turn(N[d]); PoseVelocityOffset off; auto& x = rows[d]; Err lin[3][3][2], ang[3][3]; int jumps = 0;
		for (size_t i = 0; i + 20 < x.size(); i++) {
			if (x[i].flags != 3) { vel.Reset(); turn.Reset(); continue; }
			turn.Update(x[i].t, x[i].q, x[i].w); float cv[3] = { x[i].v[0], x[i].v[1], x[i].v[2] }; if (!d) off.Update(x[i].t, x[i].p, x[i].q, turn.current, cv); vel.Update(x[i].t, x[i].asked, x[i].p, cv); jumps += vel.jump[0] != 0 || vel.jump[1] != 0 || vel.jump[2] != 0;
			const int A[3] = { 5, 12, 20 }; for (int k = 0; k < 3; k++) { auto& y = x[i + A[k]]; if (y.flags != 3) continue; double h = y.t - x[i].t; bool fast = Len({ x[i].v[0], x[i].v[1], x[i].v[2] }) > 0.05;
				double real = Len({ y.p[0] - x[i].p[0], y.p[1] - x[i].p[1], y.p[2] - x[i].p[2] }); if (real > 0.15) continue; // a tracking correction, nothing can predict that
				auto e = [&](double a, double b, double c) { return 1000 * Len({ x[i].p[0] + a * h - y.p[0], x[i].p[1] + b * h - y.p[1], x[i].p[2] + c * h - y.p[2] }); };
				lin[0][k][fast].v.push_back(e(0, 0, 0)); lin[1][k][fast].v.push_back(e(x[i].v[0], x[i].v[1], x[i].v[2])); lin[2][k][fast].v.push_back(e(vel.prediction[0], vel.prediction[1], vel.prediction[2]));
				if (Len({ x[i].w[0], x[i].w[1], x[i].w[2] }) > 0.5) { Q4 q = { x[i].q[3], x[i].q[0], x[i].q[1], x[i].q[2] }, z = { y.q[3], y.q[0], y.q[1], y.q[2] }; auto g = [&](V3 w) { return 180 / PI * Len(Log(Mul(Inv(Mul(q, Exp({ w.x * h, w.y * h, w.z * h }))), z))); };
					ang[0][k].v.push_back(g({})); ang[1][k].v.push_back(g({ x[i].w[0], x[i].w[1], x[i].w[2] })); ang[2][k].v.push_back(g({ turn.velocity[0], turn.velocity[1], turn.velocity[2] })); } }
		}
		printf("== %s, %d jumps found, velocity offset %.1f %.1f %.1f mm\n", N[d], jumps, 1000 * off.offset[0], 1000 * off.offset[1], 1000 * off.offset[2]); const char* H[3] = { "10", "24", "40" };
		for (int k = 0; k < 3; k++) { printf("%s ms", H[k]); const char* M[3] = { "none", "Pimax", "driver" }; for (int m = 0; m < 3; m++) printf(" | %s: moving %.2f/%.2f mm, rest %.2f/%.2f mm, turning %.2f/%.2f deg", M[m], lin[m][k][1].rms(), lin[m][k][1].q(.99), lin[m][k][0].rms(), lin[m][k][0].q(.99), ang[m][k].rms(), ang[m][k].q(.99)); printf("\n"); }
	}
}
