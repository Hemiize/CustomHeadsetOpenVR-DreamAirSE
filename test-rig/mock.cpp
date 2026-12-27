// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Stand-in for LibPVRClient64.dll: a Dream Air SE with two controllers and known motion.
// MOCK_VEL=position (default) reproduces the Pimax fault from upstream issue #150, MOCK_VEL=true reports real velocities.
#include <algorithm>
#include "truth.h"
#include <PVR_Interface.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
static bool FaultyVelocity() { static bool f = [] { char b[32] = {}; GetEnvironmentVariableA("MOCK_VEL", b, 32); return strcmp(b, "true") != 0; }(); return f; }
// MOCK_STEP=n: poses only change n times a second although their timestamp keeps advancing
static double Step() { static double n = [] { char b[32] = {}; GetEnvironmentVariableA("MOCK_STEP", b, 32); return atof(b); }(); return n; }
static double Env(const char* n) { char b[32] = {}; GetEnvironmentVariableA(n, b, 32); return atof(b); }
// MOCK_GLITCH=1: every 2 s each hand is 10 cm off for 60 ms, like Pimax losing and finding a controller again
static bool Glitch(double t) { static bool on = Env("MOCK_GLITCH") > 0; return on && fmod(t, 2.0) < 0.06; }
// MOCK_OFF=1: the left controller switches off for 2 of every 6 s, but its last pose keeps its tracked flags
static bool LeftOff(double t) { static bool on = Env("MOCK_OFF") > 0; return on && fmod(t, 6.0) < 2.0; }
// MOCK_OUT=s: the service is gone for a moment every s seconds, so the driver waits 3 s before it tries again, as in the real log of 19 December
// The driver unloads this DLL when it disconnects, so the state is kept in the environment.
static void Keep(const char* n, double v);
// MOCK_HALF=s: the first session after a start or an outage knows the headset but not its display for s seconds and then ends, as in both real logs
static bool Half() { return Env("MOCK_HALFUNTIL") > Now(); }
static void Keep(const char* n, double v) { char b[32]; snprintf(b, 32, "%.6f", v); SetEnvironmentVariableA(n, b); }
// call rates and session counts, written to MOCK_LOG
#include <atomic>
#include <mutex>
static std::atomic<int> Inits, Creates, Destroys, Live, MaxLive;
struct Rate { const char* name; std::mutex m; double last = 0, start = 0, worst = 0; int n = 0; void Hit() { std::lock_guard<std::mutex> l(m); double t = Now(); if (!start) start = t; if (last && t - last > worst) worst = t - last; last = t; n++;
	if (t - start > 5) { char f[260] = {}; GetEnvironmentVariableA("MOCK_LOG", f, 260); if (FILE* o = f[0] ? fopen(f, "a") : nullptr) { fprintf(o, "%s %.0f/s, longest gap %.1f ms | sessions created %d, destroyed %d, most at once %d\n", name, n / (t - start), worst * 1000, (int)Creates, (int)Destroys, (int)MaxLive); fclose(o); } start = t; n = 0; worst = 0; } } };
static Rate Tracking{ "tracking" }, Input{ "input" };
static int Hmd; static std::atomic<bool> QuitUntilDestroyed;
static thread_local std::mt19937 g(GetCurrentThreadId());
static double Gauss() { thread_local std::normal_distribution<double> n(0, 1); if (Step() > 0) n.reset(); return n(g); }
static pvrPoseStatef State(int d, double t) {
	const double asked = t; if (Step() > 0) t = floor(t * Step()) / Step();
	// MOCK_AGE=ms: as on the real Dream Air SE, the pose is predicted from sensor data that old, and the velocities are not. About 0.6 of it for the headset.
	static double old = Env("MOCK_AGE") / 1000; const double age = d ? old : 0.6 * old; t -= age;
	Pose a = Truth(d, t - 0.002), b = Truth(d, t + 0.002), p = Truth(d, t);
	V3 v = { (b.p.x - a.p.x) / 0.004, (b.p.y - a.p.y) / 0.004, (b.p.z - a.p.z) / 0.004 };
	V3 w = Log(Mul(b.q, Inv(a.q))); w = { w.x / 0.004, w.y / 0.004, w.z / 0.004 };
	V3 body = Rot(Inv(p.q), w);
	if (age > 0) { p.p = { p.p.x + v.x * age, p.p.y + v.y * age, p.p.z + v.z * age }; double n = sqrt(w.x * w.x + w.y * w.y + w.z * w.z); if (n > 1e-9) p.q = Mul(Axis(w.x / n, w.y / n, w.z / n, n * age), p.q); t += age; }
	if (Step() > 0) g.seed((unsigned)(t * 1000) * 3 + d);
	double np = d ? 0.0003 : 0.00005, nr = (d ? 0.03 : 0.01) * PI / 180;
	p.q = Mul(p.q, Axis(1, 0, 0, nr * Gauss())); p.q = Mul(p.q, Axis(0, 1, 0, nr * Gauss()));
	p.p = { p.p.x + np * Gauss(), p.p.y + np * Gauss(), p.p.z + np * Gauss() };
	pvrPoseStatef s = {};
	s.ThePose.Position = { (float)p.p.x, (float)p.p.y, (float)p.p.z };
	s.ThePose.Orientation = { (float)p.q.x, (float)p.q.y, (float)p.q.z, (float)p.q.w };
	// As read from pi_server.exe: the sensor's own axes, without the angle it is mounted at (MOCK_MOUNT), turned by the recenter yaw (MOCK_YAW).
	static double yaw = Env("MOCK_YAW"), mount = Env("MOCK_MOUNT");
	if (!d) body = { body.x - 0.0257, body.y - 0.0397, body.z - 0.01 };
	V3 sensor = Rot(Axis(0, 1, 0, yaw * PI / 180), Rot(Axis(1, 0, 0, mount * PI / 180), body));
	s.AngularVelocity = { (float)sensor.x, (float)sensor.y, (float)sensor.z };
	if (FaultyVelocity()) { V3 l = Rot(p.q, { 0.054, 0.024, -0.030 }); s.LinearVelocity = { (float)(p.p.x + l.x), (float)(p.p.y + l.y), (float)(p.p.z + l.z) }; }
	else s.LinearVelocity = { (float)v.x, (float)v.y, (float)v.z };
	// MOCK_LEVER=1: the velocity of the headset is that of a point 6 cm away, as measured on the real Dream Air SE
	static bool lever = Env("MOCK_LEVER") > 0; if (lever && !d) { V3 r = { 0.0504, -0.0009, 0.036 }, b2 = Rot(Inv(p.q), w), l = Rot(p.q, { b2.y * r.z - b2.z * r.y, b2.z * r.x - b2.x * r.z, b2.x * r.y - b2.y * r.x }); s.LinearVelocity.x -= (float)l.x; s.LinearVelocity.y -= (float)l.y; s.LinearVelocity.z -= (float)l.z; }
	s.TimeInSeconds = asked; s.StatusFlags = 3;
	// MOCK_HOLD=1: Pimax repeats the last pose of a controller that turns slower than 0.02 rad/s and blends up to 0.2 rad/s
	static bool hold = Env("MOCK_HOLD") > 0;
	if (d && hold) {
		static pvrPoseStatef kept[3]; static bool has[3]; static std::mutex m; std::lock_guard<std::mutex> l(m); pvrPoseStatef& k = kept[d];
		double speed = sqrt(body.x * body.x + body.y * body.y + body.z * body.z), f = (speed - 0.02) / 0.18;
		if (has[d] && f < 0) { s.ThePose = k.ThePose; s.AngularVelocity = s.LinearVelocity = {}; }
		else if (has[d] && f < 1) {
			auto mix = [&](pvrVector3f& a, const pvrVector3f& b) { a = { (float)(f * a.x + (1 - f) * b.x), (float)(f * a.y + (1 - f) * b.y), (float)(f * a.z + (1 - f) * b.z) }; };
			mix(s.ThePose.Position, k.ThePose.Position); mix(s.AngularVelocity, k.AngularVelocity); mix(s.LinearVelocity, k.LinearVelocity);
			auto& q = s.ThePose.Orientation; const auto& r = k.ThePose.Orientation; double g = q.x * r.x + q.y * r.y + q.z * r.z + q.w * r.w < 0 ? -1 : 1;
			double x = f * q.x + (1 - f) * g * r.x, y = f * q.y + (1 - f) * g * r.y, z = f * q.z + (1 - f) * g * r.z, w = f * q.w + (1 - f) * g * r.w, n = sqrt(x * x + y * y + z * z + w * w); q = { (float)(x / n), (float)(y / n), (float)(z / n), (float)(w / n) };
		}
		k = s; has[d] = true;
	}
	// MOCK_RUNAWAY=1: every 4 s the hands fly off at 2.5 m/s for 0.8 s, stay out there and are found again 0.4 s later
	static const bool runs = Env("MOCK_RUNAWAY") > 0; const double away = fmod(asked, 4.0) - 2.0;
	if (d && runs && away >= 0 && away < 1.2) { const double distance = 2.5 * (std::min)(away, 0.8), speed = away < 0.8 ? 2.5 : 0; const float side = d == 1 ? -1.f : 1.f; s.ThePose.Position.x += side * (float)distance; s.LinearVelocity.x += side * (float)speed; }
	// MOCK_FAR=1: for the last 2 of every 8 s the controllers are in other coordinates, 11 m away, as after a restart of Pimax's service
	static const bool far_ = Env("MOCK_FAR") > 0; if (d && far_ && fmod(asked, 8.0) > 6) { s.ThePose.Position.x += 9; s.ThePose.Position.z -= 6.3f; }
	// MOCK_BLIND=1: every 4 s the cameras lose the hands for 1.4 s. The sensors move them on for half a second, at first right and then at 0.4 m/s to the side, and stop. Without the noise that stands for camera corrections.
	static const bool blind = Env("MOCK_BLIND") > 0; const double lost = fmod(asked, 4.0) - 2.0;
	if (d && blind && lost >= 0 && lost < 1.4) { const double from = asked - lost, on = (std::min)(lost, 0.5); Pose x = Truth(d, from - 0.002), y = Truth(d, from + 0.002), z = Truth(d, from); const V3 u = { (y.p.x - x.p.x) / 0.004 + (d == 1 ? -0.4 : 0.4), (y.p.y - x.p.y) / 0.004, (y.p.z - x.p.z) / 0.004 };
		s.ThePose.Position = { (float)(z.p.x + u.x * on), (float)(z.p.y + u.y * on), (float)(z.p.z + u.z * on) }; s.LinearVelocity = lost < 0.5 ? pvrVector3f{ (float)u.x, (float)u.y, (float)u.z } : pvrVector3f{}; }
	// MOCK_PAUSE=ms: twice a second Pimax repeats the state of the controllers for that long although they move
	static const double pause = Env("MOCK_PAUSE") / 1000; static pvrPoseStatef held[3]; static bool holds[3];
	if (d && pause > 0) { if (fmod(asked, 0.53) < pause && holds[d]) { const double time = s.TimeInSeconds; s = held[d]; s.TimeInSeconds = time; } else { held[d] = s; holds[d] = true; } }
	// MOCK_GLITCH=2: the same, but Pimax admits that the position is a guess
	if (d && Glitch(asked)) { s.ThePose.Position.x += 0.1f; static bool admits = Env("MOCK_GLITCH") > 1; if (admits) s.StatusFlags = 1; }
	return s;
}
// MOCK_MAP=1: as on the real Dream Air SE, every session starts in the coordinates of a room map until it is recentered. 2: and it is
// another map after the first session, as if the service had been restarted. The first recenter leads to the known motion.
struct Map { double yaw = 0; V3 to = {}; };
static Map Now_; static int Origin_; static std::mutex MapLock;
static void NewSession() { std::lock_guard<std::mutex> l(MapLock); Origin_ = 0; Now_ = {}; if (Env("MOCK_MAP") > 0) Now_ = Env("MOCK_MAP") > 1 && Env("MOCK_MAPDONE") > 0 ? Map{ -40 * PI / 180, { -9, 1, 3 } } : Map{ 83 * PI / 180, { 4, -2, -6 } }; }
static void ToMap(pvrPoseStatef& s) { std::lock_guard<std::mutex> l(MapLock); Q4 t = Axis(0, 1, 0, Now_.yaw); auto& p = s.ThePose.Position; auto& o = s.ThePose.Orientation; auto& v = s.LinearVelocity; V3 a = Rot(t, { p.x, p.y, p.z }), b = Rot(t, { v.x, v.y, v.z }); Q4 q = Mul(t, { o.w, o.x, o.y, o.z });
	p = { (float)(a.x + Now_.to.x), (float)(a.y + Now_.to.y - (!Origin_ ? 1.675 : 0)), (float)(a.z + Now_.to.z) }; o = { (float)q.x, (float)q.y, (float)q.z, (float)q.w }; v = { (float)b.x, (float)b.y, (float)b.z }; }
static void Recenter() { if (!(Env("MOCK_MAP") > 0)) return; pvrPoseStatef h = State(0, Now()); ToMap(h); std::lock_guard<std::mutex> l(MapLock); if (!(Env("MOCK_MAPDONE") > 0)) { Keep("MOCK_MAPDONE", 1); Now_ = {}; return; }
	auto& q = h.ThePose.Orientation; auto& p = h.ThePose.Position; double y = -2 * atan2(q.y, q.w); V3 a = Rot(Axis(0, 1, 0, y), { p.x, 0, p.z }), b = Rot(Axis(0, 1, 0, y), Now_.to); Now_ = { Now_.yaw + y, { b.x - a.x, Now_.to.y, b.z - a.z } }; }
// MOCK_LOST=1: for 1.5 of every 8 s the headset only knows its rotation, the position stays where it was, as in the logs after standby
static bool Lost(double t) { static bool on = Env("MOCK_LOST") > 0; return on && fmod(t, 8.0) < 1.5; }
// MOCK_HANDS=1: camera hand tracking, both hands visible for 4 of every 6 s
static bool Hands() { static bool on = Env("MOCK_HANDS") > 0; return on; }
static bool HandSeen(double t) { return fmod(t, 6.0) >= 2.0; }
static uintptr_t Stub() { return 0; }
static pvrInterface I;
extern "C" __declspec(dllexport) pvrInterface* getPvrInterface(uint32_t, uint32_t) {
	void** f = (void**)&I; for (size_t i = 0; i < sizeof(I) / sizeof(void*); i++) f[i] = (void*)Stub;
	I.initialise = [] { return pvr_success; };
	I.shutdown = [] {};
	I.createHmd = [](pvrHmdHandle* h) { if (Env("MOCK_OUTUNTIL") > Now()) { Sleep(300); return (pvrResult)-1; } /* MOCK_HALFN=n: that many sessions in a row */ if (Env("MOCK_HALF") > 0 && Env("MOCK_HALFDONE") < (Env("MOCK_HALFN") > 1 ? Env("MOCK_HALFN") : 1)) { Keep("MOCK_HALFDONE", Env("MOCK_HALFDONE") + 1); Keep("MOCK_HALFUNTIL", Now() + Env("MOCK_HALF")); } Creates++; NewSession(); int l = ++Live; if (l > MaxLive) MaxLive = l; Sleep(20); *h = (pvrHmdHandle)&Hmd; return (pvrResult)pvr_success; };
	I.destroyHmd = [](pvrHmdHandle) { Destroys++; Live--; QuitUntilDestroyed = false; };
	I.setTrackingOriginType = [](pvrHmdHandle, pvrTrackingOrigin o) { Origin_ = o; return pvr_success; };
	I.getTrackingOriginType = [](pvrHmdHandle, pvrTrackingOrigin* o) { *o = (pvrTrackingOrigin)Origin_; return pvr_success; };
	I.recenterTrackingOrigin = [](pvrHmdHandle) { Recenter(); return pvr_success; };
	I.getVersionString = []() -> const char* { return "mock"; };
	I.getTimeSeconds = [] { return Now(); };
	I.getHmdInfo = [](pvrHmdHandle, pvrHmdInfo* o) { *o = {}; strcpy_s(o->ProductName, "Pimax Dream Air SE"); strcpy_s(o->Manufacturer, "Pimax"); strcpy_s(o->SerialNumber, "MOCK0000"); o->ProductId = 0x42; o->VendorId = 0x34A4; o->Resolution = { 5088, 2544 }; return pvr_success; };
	I.getEyeDisplayInfo = [](pvrHmdHandle, pvrEyeType, pvrDisplayInfo* o) { *o = {}; if (Half()) return pvr_success; o->edid_vid = 53826; o->width = 5088; o->height = 2544; o->refresh_rate = 72; return pvr_success; };
	I.getEyeRenderInfo = [](pvrHmdHandle, pvrEyeType e, pvrEyeRenderInfo* o) { *o = {}; if (Half()) return pvr_success; o->Fov = { 1, 1, 1, 1 }; o->HmdToEyePose.Orientation.w = 1; o->HmdToEyePose.Position.x = e == pvrEye_Left ? -0.034f : 0.034f; return pvr_success; };
	// MOCK_DROP=n: report ShouldQuit every n seconds to exercise the driver's reconnect path
	I.getHmdStatus = [](pvrHmdHandle, pvrHmdStatus* o) { *o = {}; o->IsVisible = o->HmdPresent = o->HmdMounted = o->ServiceReady = 1;
		// MOCK_LATE=s: the headset only appears s seconds after SteamVR started
		static double from = Now() + Env("MOCK_LATE"); if (Now() < from) { o->HmdPresent = 0; return pvr_success; }
		if (Env("MOCK_HALFUNTIL") > 0 && !Half()) { Keep("MOCK_HALFUNTIL", 0); QuitUntilDestroyed = true; }
		if (QuitUntilDestroyed) { o->ShouldQuit = 1; return pvr_success; }
		static double n = [] { char b[32] = {}; GetEnvironmentVariableA("MOCK_DROP", b, 32); return atof(b); }(); static double next = Now() + 14;
		static double out = Env("MOCK_OUT"), outFrom = Now() + 12; static double nextOut = 0;
		if (out > 0 && Now() > outFrom && Now() > nextOut && fabs(PhaseTime(Now()) - 9.1) < 0.2) { nextOut = Now() + out; Keep("MOCK_OUTUNTIL", Now() + 0.5); Keep("MOCK_HALFDONE", 0); o->ShouldQuit = 1; }
		if (n > 0 && Now() > next) { next = Now() + n; o->ShouldQuit = 1; } return pvr_success; };
	I.getTrackingState = [](pvrHmdHandle, double t, pvrTrackingState* o) { Tracking.Hit(); *o = {}; /* MOCK_STALL=ms: twice a second the answer takes that long, as when Windows is busy */ static double stall = Env("MOCK_STALL"), nextStall = 0; if (stall > 0 && Now() > nextStall) { nextStall = Now() + 0.37 + 0.001 * (rand() % 250); Sleep((DWORD)stall); } static bool blank = Env("MOCK_BLANK") > 0; if (blank && fmod(t, 3.0) < 0.05) { /* MOCK_BLANK=1: the server doesn't know the client for a moment */ o->HeadPose.ThePose.Orientation.w = o->HandPoses[0].ThePose.Orientation.w = o->HandPoses[1].ThePose.Orientation.w = 1; for (int h = 0; h < 2; h++) { o->HandPoses[h].ThePose.Orientation.y = -0.906f; o->HandPoses[h].ThePose.Orientation.w = 0.424f; o->HandPoses[h].ThePose.Position = { 0.352f, 5.713f, -2.533f }; } /* as recorded on a Dream Air SE: its origin after a recenter */ return pvr_success; } o->HeadPose = State(0, t); if (Lost(t)) { o->HeadPose.StatusFlags = 1; o->HeadPose.ThePose.Position = State(0, floor(t / 8.0) * 8.0).ThePose.Position; } o->HandPoses[0] = State(1, t); o->HandPoses[1] = State(2, t); static const bool map = Env("MOCK_MAP") > 0; if (map) { ToMap(o->HeadPose); ToMap(o->HandPoses[0]); ToMap(o->HandPoses[1]); } return pvr_success; };
	I.getEyeTrackingInfo = [](pvrHmdHandle, double t, pvrEyeTrackingInfo* o) { *o = {}; static bool fr = [] { char b[32] = {}; GetEnvironmentVariableA("MOCK_GAZE", b, 32); return !strcmp(b, "freeze"); }(); static double first = t; o->TimeInSeconds = t; double g = fr && t - first > 10 ? 0.1 : 0.1 + 0.001 * Gauss(); o->GazeTan[0] = o->GazeTan[1] = { (float)g, (float)g }; return pvr_success; };
	I.getInputState = [](pvrHmdHandle, pvrInputState* o) { Input.Hit(); memset(o, 0, sizeof *o); o->TimeInSeconds = Now();
		// one control after the other, half a second each; the client knows the same timetable
		int k = (int)(Now() * 2) % 10; for (int h = 0; h < 2; h++) { if (k < 8) o->HandButtons[h] = 1u << k; if (k == 2) o->Trigger[h] = 0.75f; if (k == 3) o->Grip[h] = 0.5f; if (k == 8) o->JoyStick[h] = { 0.6f, -0.3f }; }
		return pvr_success; };
	if (Hands()) {
		I.getHandTrackingSkeletalData = [](pvrHmdHandle, pvrHandDeviceType h, double t, pvrSkeletalData* o) { *o = {}; if (!HandSeen(t)) return pvr_success; o->boneCount = 32; pvrPoseStatef m = State(1 + h, t); if (Env("MOCK_MAP") > 0) ToMap(m); pvrPosef w = m.ThePose;
			for (int b = 0; b < 32; b++) { o->boneTransforms[b] = w; if (b > 1) o->boneTransforms[b].Position.y += 0.01f * ((b - 2) % 5 + 1); } o->boneTransforms[0].Position = { NAN, NAN, NAN }; return pvr_success; };
		I.getHandTrackingInputState = [](pvrHmdHandle, pvrHandTrackingInputState* o) { *o = {}; o->TimeInSeconds = Now(); o->IsValid[0] = o->IsValid[1] = HandSeen(Now()); return pvr_success; };
	} else { I.getHandTrackingSkeletalData = nullptr; I.getHandTrackingInputState = nullptr; }
	I.triggerHapticPulse = [](pvrHmdHandle h, pvrTrackedDeviceType, float, float, float) { if (h != (pvrHmdHandle)&Hmd) Keep("MOCK_BADHANDLE", Env("MOCK_BADHANDLE") + 1); else Keep("MOCK_PULSES", Env("MOCK_PULSES") + 1); static double last = 0; if (Now() - last > 0.2) { last = Now(); char f[260] = {}; GetEnvironmentVariableA("MOCK_LOG", f, 260); if (FILE* o = f[0] ? fopen((std::string(f) + ".haptics").c_str(), "w") : nullptr) { fprintf(o, "vibration calls %.0f, with a garbage device handle %.0f", Env("MOCK_PULSES"), Env("MOCK_BADHANDLE")); fclose(o); } } return pvr_success; };
	I.getIntConfig = [](pvrHmdHandle, const char* k, int d) { return !strcmp(k, "no_render") ? 1 : d; };
	I.getFloatConfig = [](pvrHmdHandle, const char* k, float d) { /* MOCK_FLOOR=m: Pimax finds a floor that far below the headset */ return Env("MOCK_FLOOR") > 0 && !strcmp(k, "suggest_floor_level_height") ? (float)Env("MOCK_FLOOR") : d; };
	I.getStringConfig = [](pvrHmdHandle, const char*, char* v, int n) { if (v && n) *v = 0; return 0; };
	I.getTrackedDeviceIntProperty = [](pvrHmdHandle, pvrTrackedDeviceType, pvrTrackedDeviceProp p, int d) { return p == pvrTrackedDeviceProp_Prop_HmdTrackingStyle_Int ? (int)pvrHmdTrackingStyle_InsideOutCameras : p == pvrTrackedDeviceProp_BatteryPercent_int ? 80 : d; };
	I.getTrackedDeviceStringProperty = [](pvrHmdHandle, pvrTrackedDeviceType dev, pvrTrackedDeviceProp p, char* v, int n) { const char* s = p == pvrTrackedDeviceProp_ControllerType_String && !(dev == pvrTrackedDevice_LeftController && LeftOff(Now())) ? "pimax_crystal" : ""; int l = (int)strlen(s) + 1; if (v && n >= l) memcpy(v, s, l); return l; };
	return &I;
}
