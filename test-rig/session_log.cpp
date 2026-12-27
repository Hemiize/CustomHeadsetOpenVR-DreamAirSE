// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Logs a whole VR session next to SteamVR: session_log <new folder> [hours]. Only reads. Ends when SteamVR closes.
// poses.bin    what Pimax reports, every 2 ms, see Raw. session_report.py can turn a part into the text format of record.cpp
// shown.bin    what SteamVR shows, every 4 ms, see Shown
// frames.txt   every frame: index, time, times presented, dropped, reprojection flags, GPU ms (app, total, compositor), CPU ms (compositor, idle), app frame interval, pose to frame ms
// events.txt   time, clock, kind, text. Pressing both sticks for a second writes a marker.
// All times are seconds on the same clock.
#include <PVR_API.h>
#include <openvr.h>
#include <windows.h>
#include <tlhelp32.h>
#include <psapi.h>
#include <intrin.h>
#include <cstdio>
#include <cstdlib>
#include <cstdarg>
#include <cmath>
#include <atomic>
#include <map>
#include <string>
#include <thread>
#include <algorithm>
#pragma comment(lib, "winmm.lib")
#pragma pack(push, 1)
struct Raw { double time; struct { float flags, orientation[4], position[3], turnRate[3], velocity[3]; } device[3]; }; // orientation x y z w, headset, left, right
struct Shown { double time; struct { float result, orientation[4], position[3], velocity[3]; } device[3]; }; // result 0 = not valid
#pragma pack(pop)
static double Qpc() { static LARGE_INTEGER f = [] { LARGE_INTEGER v; QueryPerformanceFrequency(&v); return v; }(); LARGE_INTEGER t; QueryPerformanceCounter(&t); return double(t.QuadPart) / f.QuadPart; }
static double began; static FILE* events;
static double Time() { return Qpc() - began + 10; }
static void Event(const char* kind, const char* format, ...) {
	char text[512]; va_list a; va_start(a, format); vsnprintf(text, sizeof text, format, a); va_end(a); SYSTEMTIME c; GetLocalTime(&c);
	fprintf(events, "%.3f\t%04d-%02d-%02d %02d:%02d:%02d.%03d\t%s\t%s\n", Time(), c.wYear, c.wMonth, c.wDay, c.wHour, c.wMinute, c.wSecond, c.wMilliseconds, kind, text); fflush(events);
	if (strcmp(kind, "load")) { printf("%02d:%02d:%02d %s: %s\n", c.wHour, c.wMinute, c.wSecond, kind, text); fflush(stdout); }
}
static std::string Name(DWORD pid) { char b[MAX_PATH] = "?"; if (HANDLE h = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, pid)) { DWORD n = MAX_PATH; if (!QueryFullProcessImageNameA(h, 0, b, &n)) strcpy_s(b, "?"); CloseHandle(h); } const char* s = strrchr(b, '\\'); return s ? s + 1 : b; }
static DWORD Find(const char* name) { DWORD id = 0; HANDLE h = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0); PROCESSENTRY32 e = { sizeof e }; for (BOOL ok = Process32First(h, &e); ok; ok = Process32Next(h, &e)) if (!_stricmp(e.szExeFile, name)) { id = e.th32ProcessID; break; } CloseHandle(h); return id; }
static double Used(FILETIME a, FILETIME b) { return ((uint64_t(a.dwHighDateTime) << 32 | a.dwLowDateTime) + (uint64_t(b.dwHighDateTime) << 32 | b.dwLowDateTime)) / 1e7; }
// CPU seconds and megabytes of a process. Counts cycles, because the times Windows keeps miss threads that only run for microseconds.
static double Hertz() { static double hz = [] { double a = Qpc(); uint64_t c = __rdtsc(); Sleep(100); return (__rdtsc() - c) / (Qpc() - a); }(); return hz; }
static bool Load(DWORD pid, double& cpu, double& mb) { HANDLE h = pid ? OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, pid) : nullptr; if (!h) return false; ULONG64 c = 0; PROCESS_MEMORY_COUNTERS m = { sizeof m }; bool ok = QueryProcessCycleTime(h, &c) && GetProcessMemoryInfo(h, &m, sizeof m); if (ok) cpu = c / Hertz(), mb = m.WorkingSetSize / 1048576.; CloseHandle(h); return ok; }
struct Pimax {
	pvrEnvHandle env = {}; pvrSessionHandle session = {}; std::atomic<bool> on = false; double shift = 0; // Pimax's clock to ours
	bool Open() { if (pvr_initialise(&env) != pvr_success) return false; if (pvr_createSession(env, &session) != pvr_success) { pvr_shutdown(env); return false; } shift = Time() - pvr_getTimeSeconds(env); on = true; return true; }
	void Close() { if (on) { pvr_destroySession(session); pvr_shutdown(env); on = false; } }
};
static FILE* Create(const std::string& path) { FILE* f = fopen(path.c_str(), "wbx"); if (!f) { printf("cannot create %s\n", path.c_str()); exit(1); } setvbuf(f, nullptr, _IOFBF, 1 << 20); return f; }
// Waits without using the CPU, Sleep is too coarse for 2 ms
static void Wait(double seconds) { static HANDLE timer = CreateWaitableTimerExW(nullptr, nullptr, 2 /* CREATE_WAITABLE_TIMER_HIGH_RESOLUTION */, TIMER_ALL_ACCESS); LARGE_INTEGER t; t.QuadPart = -(LONGLONG)(seconds * 1e7); if (seconds <= 0) return; if (timer && SetWaitableTimer(timer, &t, 0, nullptr, nullptr, FALSE)) WaitForSingleObject(timer, 100); else Sleep(1); }
int main(int argc, char** argv) {
	if (argc < 2) { printf("session_log <new folder> [hours]\n"); return 1; }
	const std::string folder = argv[1]; const double limit = 3600 * (argc > 2 ? atof(argv[2]) : 6); CreateDirectoryA(argv[1], nullptr); began = Qpc();
	vr::EVRInitError e = vr::VRInitError_None; vr::IVRSystem* system = nullptr; printf("waiting for SteamVR\n"); fflush(stdout);
	while (!(system = vr::VR_Init(&e, vr::VRApplication_Background)) && Qpc() - began < 3600) Sleep(2000); // doesn't start SteamVR
	if (!system) { printf("SteamVR didn't start\n"); return 1; }
	ULARGE_INTEGER space; if (GetDiskFreeSpaceExA(argv[1], &space, nullptr, nullptr)) { const double free = space.QuadPart / 1073741824.; printf("%.0f GB free, enough for %.0f hours\n", free, (std::max)(0., free - 8) / .5); if (free < 9) { printf("Too little. Please free some space, it stops at 8 GB.\n"); vr::VR_Shutdown(); return 2; } }
	began = Qpc(); events = Create(folder + "\\events.txt"); FILE *raw = Create(folder + "\\poses.bin"), *shown = Create(folder + "\\shown.bin"), *frames = Create(folder + "\\frames.txt");
	timeBeginPeriod(1); Hertz(); Event("log", "started"); Pimax pimax; if (pimax.Open()) Event("pimax", "connected"); else Event("pimax", "no connection");
	int tick = 0, lost[3] = {}, bad = 0; bool wasValid[3] = { true, true, true }, wasTracked[3] = { true, true, true }; double next = Time(), slow = 0, told = next, pressed = 0, late = 0; bool marked = false, quit = false;
	std::atomic<int> index[3]; index[0] = 0; index[1] = index[2] = -1; const DWORD server = Find("vrserver.exe"); uint32_t lastFrame = 0; double frameShift = 0; uint64_t dropped = 0, seen = 0; static vr::Compositor_FrameTiming timing[128];
	std::atomic<bool> stop = false; // set by the thread below, or at the end
	// Looking at the processes takes up to 20 ms and looking for Pimax up to 2 s, that would leave holes in the poses
	std::thread watch([&] { DWORD scene = 0; std::map<std::string, double> before; double idleBefore = 0, allBefore = 0, loadBefore = 0; float battery[3] = { -1, -1, -1 };
		for (double load = 0; !stop; Sleep(100)) { const double now = Time(); if (now < load) continue; load = now + 5;
			if (!pimax.on && pimax.Open()) Event("pimax", "connected");
			if (server && !Find("vrserver.exe")) { Event("steamvr", "is gone"); stop = true; break; }
			DWORD app = vr::VRCompositor() ? vr::VRCompositor()->GetCurrentSceneFocusProcess() : 0; if (app != scene) { scene = app; Event("app", "%s", app ? Name(app).c_str() : "none"); }
			FILETIME i, k, u; GetSystemTimes(&i, &k, &u); double idle = Used(i, {}), all = Used(k, u); MEMORYSTATUSEX m = { sizeof m }; GlobalMemoryStatusEx(&m); std::string text; char b[160];
			for (auto& [name, pid] : std::map<std::string, DWORD>{ { "vrserver", server }, { "app", scene }, { "logger", GetCurrentProcessId() }, { "pi_server", Find("pi_server.exe") } }) { double cpu, mb; if (Load(pid, cpu, mb)) { if (before.count(name) && cpu >= before[name]) { snprintf(b, sizeof b, " %s=%.1f/%.0f", name.c_str(), 100 * (cpu - before[name]) / (now - loadBefore), mb); text += b; } before[name] = cpu; } }
			if (allBefore) Event("load", "cpu=%.1f memory=%u%s", 100 * (1 - (idle - idleBefore) / (all - allBefore)), (unsigned)m.dwMemoryLoad, text.c_str()); // percent of one core / megabytes for each program
			idleBefore = idle; allBefore = all; loadBefore = now;
			for (int d = 1; d < 3; d++) if (index[d] >= 0) { vr::ETrackedPropertyError pe; float c = system->GetFloatTrackedDeviceProperty(index[d], vr::Prop_DeviceBatteryPercentage_Float, &pe); if (!pe && fabsf(c - battery[d]) >= .05f) { battery[d] = c; Event("battery", "%s %.0f %%", d == 1 ? "left" : "right", 100 * c); } }
			ULARGE_INTEGER space; if (GetDiskFreeSpaceExA(argv[1], &space, nullptr, nullptr) && space.QuadPart < 8ull << 30) { Event("log", "less than 8 GB free on the disk"); stop = true; }
		} });
	while (!quit && !stop && Time() < limit) {
		Wait(next - Time());
		double now = Time(); late = (std::max)(late, now - next); next += .002; if (now > next + .1) { Event("log", "gap of %.0f ms", 1000 * (now - next)); next = now; }
		// what Pimax reports
		if (pimax.on) {
			pvrTrackingState t = {}; Raw row = { now }; bool ok = pvr_getTrackingState(pimax.session, now - pimax.shift, &t) == pvr_success; bad = ok ? 0 : bad + 1;
			for (int d = 0; ok && d < 3; d++) { auto& p = d ? t.HandPoses[d - 1] : t.HeadPose; auto &q = p.ThePose.Orientation; auto &x = p.ThePose.Position, &w = p.AngularVelocity, &v = p.LinearVelocity;
				row.device[d] = { p.TimeInSeconds ? (float)p.StatusFlags : 0, { q.x, q.y, q.z, q.w }, { x.x, x.y, x.z }, { w.x, w.y, w.z }, { v.x, v.y, v.z } };
				bool tracked = p.StatusFlags == 3; if (tracked != wasTracked[d]) { wasTracked[d] = tracked; Event("pimax", "%s %s (flags %u)", d ? d == 1 ? "left" : "right" : "headset", tracked ? "tracked" : p.StatusFlags & 1 ? "lost its position" : "not tracked", p.StatusFlags); } }
			if (ok) fwrite(&row, sizeof row, 1, raw);
			if (tick % 10 == 0) { pvrInputState in = {}; bool both = pvr_getInputState(pimax.session, &in) == pvr_success && (in.HandButtons[0] & pvrButton_JoyStick) && (in.HandButtons[1] & pvrButton_JoyStick);
				if (!both) pressed = 0, marked = false; else if (!pressed) pressed = now; else if (!marked && now - pressed > 1) { marked = true; Event("marker", "both sticks pressed"); std::thread([] { Beep(880, 80); }).detach(); } }
			if (bad > 500) { Event("pimax", "connection lost"); pimax.Close(); bad = 0; }
		}
		// what SteamVR shows
		if (tick % 2 == 0) {
			vr::TrackedDevicePose_t p[16]; Shown row = {}; double a = Time(); system->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseRawAndUncalibrated, 0, p, 16); row.time = (a + Time()) / 2;
			for (int d = 0; d < 3; d++) if (index[d] >= 0) { auto& s = p[index[d]]; auto& m = s.mDeviceToAbsoluteTracking.m; auto& v = s.vVelocity.v; bool valid = s.bPoseIsValid && s.bDeviceIsConnected; auto root = [](double x) { return sqrt((std::max)(0., 1 + x)) / 2; };
				row.device[d] = { valid ? (float)s.eTrackingResult : 0, { (float)copysign(root(m[0][0] - m[1][1] - m[2][2]), m[2][1] - m[1][2]), (float)copysign(root(m[1][1] - m[0][0] - m[2][2]), m[0][2] - m[2][0]), (float)copysign(root(m[2][2] - m[0][0] - m[1][1]), m[1][0] - m[0][1]), (float)root(m[0][0] + m[1][1] + m[2][2]) }, { m[0][3], m[1][3], m[2][3] }, { v[0], v[1], v[2] } };
				if (valid != wasValid[d]) { wasValid[d] = valid; lost[d] += !valid; Event("steamvr", "%s %s", d ? d == 1 ? "left" : "right" : "headset", valid ? "is back" : "has no valid pose"); } }
			fwrite(&row, sizeof row, 1, shown);
		}
		if (now > slow) { slow = now + .5;
			for (unsigned i = 1; i < 16; i++) { char b[64] = {}; system->GetStringTrackedDeviceProperty(i, vr::Prop_SerialNumber_String, b, 64); if (!strcmp(b, "PIMAXLEFT")) index[1] = i; if (!strcmp(b, "PIMAXRIGHT")) index[2] = i; }
			if (vr::VRCompositor()) { timing[0].m_nSize = sizeof(vr::Compositor_FrameTiming); uint32_t n = vr::VRCompositor()->GetFrameTimings(timing, 128); // oldest first, the newest are not finished yet
				if (n && !frameShift) frameShift = Time() - timing[n - 1].m_flSystemTimeInSeconds; // SteamVR counts from another start, right to about a frame
				for (uint32_t i = 0; i + 4 < n; i++) { auto& f = timing[i]; if (f.m_nFrameIndex <= lastFrame && lastFrame - f.m_nFrameIndex < 1000) continue; lastFrame = f.m_nFrameIndex; seen++; dropped += f.m_nNumDroppedFrames;
					fprintf(frames, "%u %.6f %u %u %u %.3f %.3f %.3f %.3f %.3f %.3f %.3f\n", f.m_nFrameIndex, f.m_flSystemTimeInSeconds + frameShift, f.m_nNumFramePresents, f.m_nNumDroppedFrames, f.m_nReprojectionFlags, f.m_flPreSubmitGpuMs + f.m_flPostSubmitGpuMs, f.m_flTotalRenderGpuMs, f.m_flCompositorRenderGpuMs, f.m_flCompositorRenderCpuMs, f.m_flCompositorIdleCpuMs, f.m_flClientFrameIntervalMs, f.m_flNewFrameReadyMs - f.m_flNewPosesReadyMs); } }
			vr::VREvent_t v; while (system->PollNextEvent(&v, sizeof v)) switch (v.eventType) {
				case vr::VREvent_Quit: system->AcknowledgeQuit_Exiting(); quit = true; Event("steamvr", "closing"); break;
				case vr::VREvent_TrackedDeviceActivated: case vr::VREvent_TrackedDeviceDeactivated: case vr::VREvent_TrackedDeviceUserInteractionStarted: case vr::VREvent_TrackedDeviceUserInteractionEnded: case vr::VREvent_EnterStandbyMode: case vr::VREvent_LeaveStandbyMode: case vr::VREvent_TrackedDeviceRoleChanged:
				case vr::VREvent_DashboardActivated: case vr::VREvent_DashboardDeactivated: case vr::VREvent_SceneApplicationChanged: case vr::VREvent_ChaperoneUniverseHasChanged: case vr::VREvent_StandingZeroPoseReset: case vr::VREvent_SeatedZeroPoseReset: case vr::VREvent_ProcessDisconnected:
					Event("steamvr", "%s, device %d", system->GetEventTypeNameFromEnum((vr::EVREventType)v.eventType), (int)v.trackedDeviceIndex); } }
		if (now - told > 60) { told = now; printf("%4.0f min: %llu frames, %llu dropped, no valid pose %d/%d/%d times (headset/left/right), at most %.0f ms late\n", now / 60, seen, dropped, lost[0], lost[1], lost[2], 1000 * late); fflush(stdout); late = 0; fflush(raw); fflush(shown); fflush(frames); }
		tick++;
	}
	stop = true; watch.join(); Event("log", "ended"); fclose(raw); fclose(shown); fclose(frames); fclose(events); timeEndPeriod(1); pimax.Close(); vr::VR_Shutdown();
}
