# SPDX-License-Identifier: MIT
# Copyright (c) 2026 hemiize
"""Send Pimax eye tracking to VRChat over OSC while the sboys3 SteamVR driver is in use.

Pimax's own "OSC Transmission (VRChat)" only sends while Pimax's compositor sees VRChat
running. With the CustomHeadsetOpenVR driver VRChat renders through SteamVR, so Pimax never
sees it and VRChat gets no eye data. The driver does hand the gaze to SteamVR, though, so
this bridge reads it back (IVRSystem::GetEyeTrackedFoveationCenter) and sends it to VRChat
as /tracking/eye/CenterVec on 127.0.0.1:9000.

Eyelids are not sent (the driver has no blink data), so VRChat keeps its own auto-blink.

Eye tracker repair: when SteamVR starts, Pimax restarts its Tobii eye tracker, and sometimes
the tracker comes back without sending gaze (sboys3 issue #115). If Pimax sees eyes but has
logged no gaze rate for a while and the gaze stays frozen, the bridge does what EVO's "Eye
tracking" switch does: off, 5 s, on (PiPlayService.dll, the same calls as jcooray's
PimaxEyeTrackingMonitor). At most 3 tries per SteamVR session.

Usage:
    pythonw eye_osc_bridge.py            run in the background, log to eye_osc_bridge.log
    python  eye_osc_bridge.py --print    also print every sent vector
    python  eye_osc_bridge.py --flip-y   if looking up moves the avatar's eyes down
"""

import ctypes
import logging
import math
import os
import socket
import struct
import sys
import time

OPENVR_DLL = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR\bin\win64\openvr_api.dll"
APP_BACKGROUND = 3
EVENT_QUIT = 700
VREVENT_SIZE = 64  # sizeof(vr::VREvent_t) on Windows

# Indices in VR_IVRSystem_FnTable (openvr_capi.h, IVRSystem_026).
SYS_GET_PROJECTION_RAW = 2
SYS_POLL_NEXT_EVENT = 30
SYS_GET_FOVEATION_CENTER = 35
SYS_ACK_QUIT = 47

VRCHAT_OSC = ("127.0.0.1", 9000)
ADDRESS = "/tracking/eye/CenterVec"

SEND_HZ = 90
RETRY_SECONDS = 5.0
FROZEN_SECONDS = 1.5  # real gaze always jitters; an unchanged value this long means the tracker stalled

HERE = os.path.dirname(os.path.abspath(__file__))
log = logging.getLogger("eye_osc_bridge")

PIMAX_RUNTIME_LOGS = os.path.join(os.environ.get("LOCALAPPDATA", ""), "Pimax", "runtime")
PIMAX_LAUNCHER_LOGS = os.path.join(os.environ.get("LOCALAPPDATA", ""), "Pimax", "PiService")
PIPLAY_SERVICE_DLL = r"C:\Program Files\Pimax\Runtime\PiPlayService.dll"
EYE_KEY = b"piplay_enable_eye_tracking"
REPAIR_AFTER_SECONDS = 15   # gaze frozen this long while Pimax sees eyes
GAZE_LOG_SILENT_SECONDS = 10  # pi_server logs the gaze rate every 3 s while the tracker streams
REPAIR_GAP_SECONDS = 60
REPAIR_MAX = 3


def _log_time(line):
    # lines start like "[26-12-08 15:29:39.788]"
    try:
        return time.mktime(time.strptime(line[1:18], "%y-%m-%d %H:%M:%S"))
    except ValueError:
        return None


def tracker_stalled():
    """True if Pimax's newest runtime log says eyes are seen but the tracker sends no gaze."""
    logs = [os.path.join(PIMAX_RUNTIME_LOGS, n) for n in os.listdir(PIMAX_RUNTIME_LOGS) if n.startswith("pvr_srv_log_")]
    if not logs:
        return False
    newest = max(logs, key=os.path.getmtime)
    eyes_seen, last_gaze = False, None
    with open(newest, encoding="utf-8", errors="ignore") as f:
        for line in f:
            if "User eye detected info changed to" in line:
                eyes_seen = line.strip().endswith("1")
            elif "tobii_gaze:" in line:
                last_gaze = _log_time(line)
    silent = last_gaze is None or time.time() - last_gaze > GAZE_LOG_SILENT_SECONDS
    return eyes_seen and silent


def pimax_busy():
    """True if Pimax's launcher logged a command in the last 12 s (a restart may be under way)."""
    try:
        logs = [os.path.join(PIMAX_LAUNCHER_LOGS, n) for n in os.listdir(PIMAX_LAUNCHER_LOGS) if n.startswith("launcher_")]
        return bool(logs) and time.time() - max(os.path.getmtime(p) for p in logs) < 12
    except OSError:
        return False


def restart_eye_tracking():
    """Pimax EVO's eye tracking switch: off, 5 s, on. Returns False if eye tracking is switched off on purpose."""
    dll = ctypes.CDLL(PIPLAY_SERVICE_DLL)
    dll.PiServiceInit.restype = ctypes.c_int
    dll.PiService_SetIntConfig.restype = ctypes.c_int
    dll.PiService_SetIntConfig.argtypes = [ctypes.c_char_p, ctypes.c_int]
    dll.PiService_GetIntConfig.restype = ctypes.c_int
    dll.PiService_GetIntConfig.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_int)]
    r = -1
    for _ in range(3):
        r = dll.PiServiceInit()
        if r == 0:
            break
        time.sleep(0.5)
    if r != 0:
        raise RuntimeError(f"PiServiceInit failed ({r})")
    was = ctypes.c_int(-1)
    dll.PiService_GetIntConfig(EYE_KEY, ctypes.byref(was))
    if was.value == 0:
        return False
    dll.PiService_SetIntConfig(EYE_KEY, 0)
    time.sleep(5)
    dll.PiService_SetIntConfig(EYE_KEY, 1)
    return True


class Vec2(ctypes.Structure):
    _fields_ = [("x", ctypes.c_float), ("y", ctypes.c_float)]


def osc_message(address, *floats):
    def pad(b):
        return b + b"\0" * (4 - len(b) % 4)
    return pad(address.encode()) + pad(("," + "f" * len(floats)).encode()) + struct.pack(">" + "f" * len(floats), *floats)


class SteamVR:
    def __init__(self):
        self.vr = ctypes.WinDLL(OPENVR_DLL)
        self.vr.VR_InitInternal2.restype = ctypes.c_uint32
        self.vr.VR_InitInternal2.argtypes = [ctypes.POINTER(ctypes.c_int), ctypes.c_int, ctypes.c_char_p]
        self.vr.VR_GetGenericInterface.restype = ctypes.c_void_p
        self.vr.VR_GetGenericInterface.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_int)]
        err = ctypes.c_int(0)
        self.vr.VR_InitInternal2(ctypes.byref(err), APP_BACKGROUND, None)
        if err.value != 0:
            raise RuntimeError(f"SteamVR not reachable (VRInitError {err.value})")
        e = ctypes.c_int(0)
        p = self.vr.VR_GetGenericInterface(b"FnTable:IVRSystem_026", ctypes.byref(e))
        if not p or e.value != 0:
            self.vr.VR_ShutdownInternal()
            raise RuntimeError(f"IVRSystem_026 unavailable (error {e.value})")
        t = ctypes.cast(p, ctypes.POINTER(ctypes.c_void_p))
        f = ctypes.POINTER(ctypes.c_float)
        self._raw = ctypes.CFUNCTYPE(None, ctypes.c_int, f, f, f, f)(t[SYS_GET_PROJECTION_RAW])
        self._poll = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_uint32)(t[SYS_POLL_NEXT_EVENT])
        self._center = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.POINTER(Vec2), ctypes.POINTER(Vec2))(t[SYS_GET_FOVEATION_CENTER])
        self._ack_quit = ctypes.CFUNCTYPE(None)(t[SYS_ACK_QUIT])
        self._event = ctypes.create_string_buffer(VREVENT_SIZE)
        self.projection = [self._projection(0), self._projection(1)]

    def _projection(self, eye):
        l, r, t, b = (ctypes.c_float() for _ in range(4))
        self._raw(eye, ctypes.byref(l), ctypes.byref(r), ctypes.byref(t), ctypes.byref(b))
        return l.value, r.value, t.value, b.value

    def quit_requested(self):
        while self._poll(self._event, VREVENT_SIZE):
            if struct.unpack_from("<I", self._event, 0)[0] == EVENT_QUIT:
                self._ack_quit()
                return True
        return False

    def gaze_tangents(self):
        """Average gaze of both eyes as (tan right, tan up), or None."""
        left, right = Vec2(), Vec2()
        if not self._center(ctypes.byref(left), ctypes.byref(right)):
            return None
        tx = ty = 0.0
        for ndc, (l, r, t, b) in ((left, self.projection[0]), (right, self.projection[1])):
            tx += l + (ndc.x + 1) / 2 * (r - l)
            # The Dream Air SE is vertically symmetric (t = -b); NDC y has the same sign as the
            # driver's gaze angle, which is positive looking up.
            ty += ndc.y * (b - t) / 2
        return tx / 2, ty / 2

    def close(self):
        self.vr.VR_ShutdownInternal()


def run(show, flip_y):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while True:
        vr = None
        try:
            vr = SteamVR()
            log.info("Connected to SteamVR, sending eye look to VRChat %s:%d", *VRCHAT_OSC)
            last, last_change, sending = None, time.monotonic(), None
            repairs, last_repair, last_check = 0, 0.0, 0.0
            while not vr.quit_requested():
                gaze = vr.gaze_tangents()
                now = time.monotonic()
                if gaze != last:
                    last, last_change = gaze, now
                live = gaze is not None and now - last_change < FROZEN_SECONDS
                if live != sending:
                    sending = live
                    log.info("Gaze %s", "live, sending" if live else "missing or frozen, paused (VRChat falls back to auto look)")
                if (not live and now - last_change > REPAIR_AFTER_SECONDS and repairs < REPAIR_MAX
                        and now - last_repair > REPAIR_GAP_SECONDS and now - last_check > 5):
                    last_check = now
                    try:
                        if tracker_stalled() and not pimax_busy():
                            repairs += 1
                            last_repair = now
                            log.info("Eyes seen but no gaze: restarting eye tracking (try %d of %d)", repairs, REPAIR_MAX)
                            if not restart_eye_tracking():
                                log.info("Eye tracking is switched off in Pimax EVO, leaving it off")
                                repairs = REPAIR_MAX
                    except Exception as e:
                        log.warning("Eye tracking repair failed: %s", e)
                if live:
                    x, y = gaze[0], -gaze[1] if flip_y else gaze[1]
                    n = math.sqrt(x * x + y * y + 1)
                    sock.sendto(osc_message(ADDRESS, x / n, y / n, 1 / n), VRCHAT_OSC)
                    if show:
                        print(f"{x / n:+.3f} {y / n:+.3f} {1 / n:+.3f}  yaw {math.degrees(math.atan(x)):+5.1f}  pitch-up {math.degrees(math.atan(y)):+5.1f}", flush=True)
                time.sleep(1 / SEND_HZ)
            log.info("SteamVR is quitting, disconnected")
        except Exception as e:
            log.warning("%s; retrying in %.0f s", e, RETRY_SECONDS)
        finally:
            if vr is not None:
                try:
                    vr.close()
                except Exception:
                    pass
        time.sleep(RETRY_SECONDS)


def main():
    show = "--print" in sys.argv
    handlers = [logging.FileHandler(os.path.join(HERE, "eye_osc_bridge.log"), encoding="utf-8")]
    if sys.stdout is not None:
        handlers.append(logging.StreamHandler(sys.stdout))
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s", handlers=handlers)
    run(show, "--flip-y" in sys.argv)


if __name__ == "__main__":
    main()
