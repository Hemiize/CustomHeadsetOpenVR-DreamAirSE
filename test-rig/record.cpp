// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Records the raw poses of the headset (0) and both controllers (1, 2) from Pimax's service, in the format of recording-dream-air-se.txt:
// device, time asked for, time of the pose, flags, orientation x y z w, position, turn rate, velocity. Only reads.
#include <PVR_API.h>
#include <windows.h>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#pragma comment(lib, "winmm.lib")
int main(int argc, char** argv) {
	if (argc < 3) { printf("record <file> <seconds>\n"); return 1; }
	if (GetFileAttributesA(argv[1]) != INVALID_FILE_ATTRIBUTES) { printf("%s exists already\n", argv[1]); return 1; }
	pvrEnvHandle env = {}; if (pvr_initialise(&env) != pvr_success) { printf("no Pimax service\n"); return 1; }
	pvrSessionHandle s = {}; if (pvr_createSession(env, &s) != pvr_success) { printf("no session\n"); return 1; }
	FILE* f = fopen(argv[1], "w"); if (!f) return 1; Sleep(500); timeBeginPeriod(1);
	double secs = atof(argv[2]), start = pvr_getTimeSeconds(env), next = start, told = start; int n = 0, ok[3] = {}, moving[3] = {}, asleep = 0; float top[3] = {};
	while (next - start < secs) {
		while (pvr_getTimeSeconds(env) < next) Sleep(next - pvr_getTimeSeconds(env) > .0015 ? 1 : 0);
		double now = pvr_getTimeSeconds(env); pvrTrackingState t = {}; if (pvr_getTrackingState(s, now, &t) != pvr_success) asleep++;
		for (int d = 0; d < 3; d++) { auto& p = d ? t.HandPoses[d - 1] : t.HeadPose; auto& q = p.ThePose.Orientation; auto& x = p.ThePose.Position; auto& w = p.AngularVelocity; auto& v = p.LinearVelocity;
			fprintf(f, "%d %.6f %.6f %u %.7g %.7g %.7g %.7g %.7g %.7g %.7g %.7g %.7g %.7g %.7g %.7g %.7g\n", d, now - start + 10, p.TimeInSeconds ? p.TimeInSeconds - start + 10 : 0, p.StatusFlags, q.x, q.y, q.z, q.w, x.x, x.y, x.z, w.x, w.y, w.z, v.x, v.y, v.z);
			float u = sqrtf(v.x * v.x + v.y * v.y + v.z * v.z); if (p.StatusFlags == 3) { ok[d]++; moving[d] += u > .05f; if (u > top[d]) top[d] = u; } }
		n++; next += .002; if (now > next + .1) next = now;
		if (now - told > 15) { told = now; fflush(f); printf("%3.0f s: tracked %.0f/%.0f/%.0f %%, moving %.0f/%.0f/%.0f %%, fastest %.1f/%.1f/%.1f m/s (headset/left/right)\n", now - start, 100. * ok[0] / n, 100. * ok[1] / n, 100. * ok[2] / n, 100. * moving[0] / n, 100. * moving[1] / n, 100. * moving[2] / n, top[0], top[1], top[2]); fflush(stdout); }
	}
	fclose(f); timeEndPeriod(1); printf("%d samples in %.0f s, %d failed calls, tracked %d/%d/%d\n", n, secs, asleep, ok[0], ok[1], ok[2]); pvr_destroySession(s); pvr_shutdown(env);
}
