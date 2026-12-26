// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Does the playspace stay where it is when the connection comes back? Made up cases through the driver's own PoseOrigin.
// "origin_test real" does it with Pimax's service and the real headset instead, which should lie still. It only recenters its
// own sessions.
#include "../CustomHeadsetOpenVR/src/Helpers/PoseOrigin.h"
#include "truth.h"
#include <PVR_API.h>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <string>
static std::string logged; void DriverLog(const char* f, ...) { char b[300]; va_list a; va_start(a, f); vsnprintf(b, 300, f, a); va_end(a); logged = b; }
static int bad = 0;
struct P { double p[3], q[4]; };
static P Make(double x, double y, double z, Q4 q) { return { { x, y, z }, { q.x, q.y, q.z, q.w } }; }
static P Moved(const P& a, double yaw, double x, double y, double z) { Q4 t = Axis(0, 1, 0, yaw * PI / 180), q = Mul(t, { a.q[3], a.q[0], a.q[1], a.q[2] }); V3 p = Rot(t, { a.p[0], a.p[1], a.p[2] }); return Make(p.x + x, p.y + y, p.z + z, q); }
static P Applied(const PoseOrigin& o, const P& a) { vr::DriverPose_t d = {}; d.qWorldFromDriverRotation.w = 1; o.Apply(d); auto& r = d.qWorldFromDriverRotation; Q4 t = { r.w, r.x, r.y, r.z }, q = Mul(t, { a.q[3], a.q[0], a.q[1], a.q[2] }); V3 p = Rot(t, { a.p[0], a.p[1], a.p[2] }); auto& v = d.vecWorldFromDriverTranslation; return Make(p.x + v[0], p.y + v[1], p.z + v[2], q); }
static void Same(const char* what, const P& a, const P& b, double mm = 1e-3, double deg = 1e-3) {
	double e = 0; for (int i = 0; i < 3; i++) e += (a.p[i] - b.p[i]) * (a.p[i] - b.p[i]); e = 1000 * sqrt(e); V3 r = Log(Mul({ a.q[3], a.q[0], a.q[1], a.q[2] }, Inv({ b.q[3], b.q[0], b.q[1], b.q[2] }))); double d = 180 / PI * sqrt(r.x * r.x + r.y * r.y + r.z * r.z); bool ok = e < mm && d < deg; bad += !ok;
	printf("%-5s %-58s %8.3f mm %7.3f deg off\n", ok ? "ok" : "FAULT", what, e, d);
}
static void Said(const char* what, const char* part) { bool ok = logged.find(part) != std::string::npos; bad += !ok; printf("%-5s %-58s \"%s\"\n", ok ? "ok" : "FAULT", what, logged.c_str()); }
static pvrEnvHandle env;
static P Ask(pvrSessionHandle s, double t, int& flags) { pvrTrackingState r = {}; pvr_getTrackingState(s, t, &r); flags = r.HeadPose.StatusFlags; auto& a = r.HeadPose.ThePose; return { { a.Position.x, a.Position.y, a.Position.z }, { a.Orientation.x, a.Orientation.y, a.Orientation.z, a.Orientation.w } }; }
static int Real() {
	PoseOrigin o; P space = {}; int f = 0;
	for (int i = 0; i < 3; i++) {
		env = {}; pvrSessionHandle s = {}; if (pvr_initialise(&env) != pvr_success || pvr_createSession(env, &s) != pvr_success) { puts("no headset"); return 1; } Sleep(500);
		pvr_setTrackingOriginType(s, pvrTrackingOrigin_FloorLevel); double t = pvr_getTimeSeconds(env); P raw = Ask(s, t, f);
		if (!i) { pvr_recenterTrackingOrigin(s); space = Ask(s, t, f); o.Learn(raw.p, raw.q, space.p, space.q); printf("tracked: %s\n", f & 2 ? "yes" : "rotation only"); o.Reuse(); Same("the first session, by itself", Applied(o, raw), space, 1, .1); }
		else { o.Reuse(); Same(i == 1 ? "the second session" : "the third session", Applied(o, raw), space, 20, .5); printf("      without it %.2f m away\n", sqrt(pow(raw.p[0] - space.p[0], 2) + pow(raw.p[1] - space.p[1], 2) + pow(raw.p[2] - space.p[2], 2))); }
		pvr_destroySession(s); pvr_shutdown(env); Sleep(300);
	}
	return bad;
}
int main(int argc, char** argv) {
	if (argc > 1 && !strcmp(argv[1], "real")) return Real();
	const Q4 look = Mul(Axis(0, 1, 0, 2.5), Mul(Axis(1, 0, 0, -.6), Axis(0, 0, 1, .3))); const P first = Make(.3, 1.6, -.2, look), later = Make(1.1, 1.2, .7, Mul(Axis(0, 1, 0, -1), Axis(1, 0, 0, .5)));
	for (double yaw : { 0., 83., 180., -170. }) {
		PoseOrigin o; auto raw = [&](const P& a) { return Moved(a, yaw, 8, -3, 5); }; char n[80];
		P r = raw(first); o.Learn(r.p, r.q, first.p, first.q); o.Follow(first.p, first.q, true); sprintf(n, "map turned by %.0f deg: untouched while Pimax does it", yaw); Same(n, Applied(o, first), first);
		o.Reuse(); r = raw(later); sprintf(n, "map turned by %.0f deg: right from the first pose", yaw); Same(n, Applied(o, r), later); o.Follow(r.p, r.q, false); logged = ""; o.Follow(r.p, r.q, true); Same("  and after the check", Applied(o, r), later); Said("  ", "Kept the playspace");
		// another map, seen from the last place
		P other = Moved(later, 50, -20, 1, 3); o.Reuse(); o.Follow(other.p, other.q, true); Same("  another map, headset still there", Applied(o, other), later); Said("  ", "have changed");
		o.Reuse(); P again = Moved(later, 20, 30, 2, -9); o.Follow(again.p, again.q, false); Same("  yet another one, before it is settled", Applied(o, again), later); P mine = Moved(later, 50, -20, 1, 3); o.Follow(mine.p, mine.q, false); Same("  the known map is found again", Applied(o, mine), later); o.Follow(mine.p, mine.q, true); Said("  ", "Kept the playspace");
		o.Reuse(); again = Moved(later, 20, 30, 2, -9); o.Follow(again.p, again.q, false); P jump = Moved(later, -60, -40, 0, 9); o.Follow(jump.p, jump.q, false); Same("  a new map that jumps while it settles", Applied(o, jump), later); o.Follow(jump.p, jump.q, true); Same("  and is settled", Applied(o, jump), later); Said("  ", "have changed"); o.Reuse(); o.Follow(other.p, other.q, true);
		P moved = Moved(first, 50, -20, 1, 3); Same("  moved in the other map", Applied(o, moved), first);
		o.Reuse(); logged = ""; o.Follow(moved.p, moved.q, true); Same("  a third session with the same map", Applied(o, moved), first); Said("  ", "Kept the playspace");
	}
	PoseOrigin o; o.Reuse(); Same("nothing known yet: untouched", Applied(o, first), first); o.Follow(first.p, first.q, true); Same("  still", Applied(o, first), first);
	puts(bad ? "FAILED" : "all passed"); return bad;
}
