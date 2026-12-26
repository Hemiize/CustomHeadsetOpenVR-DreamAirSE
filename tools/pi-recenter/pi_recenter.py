# SPDX-License-Identifier: MIT
# Copyright (c) 2026 hemiize
"""Recenter Pimax SLAM tracking when the controller's Pi button is pressed.

The sboys3 CustomHeadsetOpenVR driver ignores the Pi (pvrButton_System) button,
so this helper opens its own PVR session to watch the controller buttons. On a
Pi press it moves SteamVR's standing playspace origin to the headset's current
spot and facing (floor height kept). PVR's own recenterTrackingOrigin only
affects the calling session, so it can't recenter the driver from outside.

Usage:
    pythonw pi_recenter.py            run in the background, log to pi_recenter.log
    python  pi_recenter.py --probe    print every button change to the console
"""

import ctypes
import logging
import logging.handlers
import os
import sys
import time

PVR_MAJOR, PVR_MINOR = 1, 32
PVR_SUCCESS = 0
BUTTON_SYSTEM = 0x01  # pvrButton_System = the Pi button

# Order of function pointers in pvrInterfaceV32 (PVR_Interface.h).
IDX_INITIALISE = 0
IDX_SHUTDOWN = 1
IDX_CREATE_HMD = 2
IDX_DESTROY_HMD = 3
IDX_GET_HMD_STATUS = 9
IDX_GET_INPUT_STATE = 15

POLL_SECONDS = 1 / 60
DEBOUNCE_SECONDS = 1.0
RETRY_SECONDS = 5.0
STATUS_SECONDS = 1.0

HERE = os.path.dirname(os.path.abspath(__file__))


class Vec2(ctypes.Structure):
    _fields_ = [("x", ctypes.c_float), ("y", ctypes.c_float)]


class InputState(ctypes.Structure):
    _fields_ = [
        ("TimeInSeconds", ctypes.c_double),
        ("HandButtons", ctypes.c_uint32 * 2),
        ("HandTouches", ctypes.c_uint32 * 2),
        ("Trigger", ctypes.c_float * 2),
        ("Grip", ctypes.c_float * 2),
        ("TouchPad", Vec2 * 2),
        ("JoyStick", Vec2 * 2),
        ("GripForce", ctypes.c_float * 2),
        ("TouchPadForce", ctypes.c_float * 2),
        ("fingerIndex", ctypes.c_float * 2),
        ("fingerMiddle", ctypes.c_float * 2),
        ("fingerRing", ctypes.c_float * 2),
        ("fingerPinky", ctypes.c_float * 2),
        ("_pad", ctypes.c_uint8 * 64),  # headroom in case the runtime struct is larger
    ]


class HmdStatus(ctypes.Structure):
    _fields_ = [(n, ctypes.c_char) for n in (
        "IsVisible", "HmdPresent", "HmdMounted", "DisplayLost", "ServiceReady", "ShouldQuit", "HasInputFocus")] + [
        ("_pad", ctypes.c_uint8 * 57)]


class Pvr:
    def __init__(self):
        self.dll = ctypes.CDLL("LibPVRClient64.dll")
        get_iface = self.dll.getPvrInterface
        get_iface.restype = ctypes.c_void_p
        get_iface.argtypes = [ctypes.c_uint32, ctypes.c_uint32]
        self.iface = get_iface(PVR_MAJOR, PVR_MINOR)
        if not self.iface:
            raise RuntimeError("getPvrInterface returned NULL")
        self.table = ctypes.cast(self.iface, ctypes.POINTER(ctypes.c_void_p))
        self.hmd = ctypes.c_void_p()

    def fn(self, idx, restype, *argtypes):
        return ctypes.CFUNCTYPE(restype, *argtypes)(self.table[idx])

    def open(self):
        r = self.fn(IDX_INITIALISE, ctypes.c_int)()
        if r != PVR_SUCCESS:
            raise RuntimeError(f"initialise failed: {r}")
        r = self.fn(IDX_CREATE_HMD, ctypes.c_int, ctypes.POINTER(ctypes.c_void_p))(ctypes.byref(self.hmd))
        if r != PVR_SUCCESS or not self.hmd:
            raise RuntimeError(f"createHmd failed: {r}")

    def close(self):
        if self.hmd:
            self.fn(IDX_DESTROY_HMD, None, ctypes.c_void_p)(self.hmd)
            self.hmd = ctypes.c_void_p()
        self.fn(IDX_SHUTDOWN, None)()

    def input_state(self, state):
        return self.fn(IDX_GET_INPUT_STATE, ctypes.c_int, ctypes.c_void_p, ctypes.POINTER(InputState))(
            self.hmd, ctypes.byref(state))

    def check_alive(self):
        """Raise if the session is dead.

        After Pimax Play restarts, getInputState keeps returning success with old data, so only the status shows it.
        """
        status = HmdStatus()
        r = self.fn(IDX_GET_HMD_STATUS, ctypes.c_int, ctypes.c_void_p, ctypes.POINTER(HmdStatus))(
            self.hmd, ctypes.byref(status))
        if r != PVR_SUCCESS:
            raise RuntimeError(f"getHmdStatus failed: {r}")
        if status.ShouldQuit != b"\0":
            raise RuntimeError("Pimax runtime closed the session")
        if status.ServiceReady == b"\0" or status.HmdPresent == b"\0":
            raise RuntimeError("headset not connected")



OPENVR_DLL = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR\bin\win64\openvr_api.dll"
APP_BACKGROUND = 3
UNIVERSE_RAW = 2
CHAPERONE_LIVE = 1
# Indices in VR_IVRSystem_FnTable / VR_IVRChaperoneSetup_FnTable (openvr_capi.h, IVRSystem_026 / IVRChaperoneSetup_007).
SYS_GET_DEVICE_POSE = 12
CS_COMMIT = 0
CS_REVERT = 1
CS_GET_STANDING = 7
CS_SET_STANDING = 12


class Matrix34(ctypes.Structure):
    _fields_ = [("m", (ctypes.c_float * 4) * 3)]


class TrackedDevicePose(ctypes.Structure):
    _fields_ = [
        ("mDeviceToAbsoluteTracking", Matrix34),
        ("vVelocity", ctypes.c_float * 3),
        ("vAngularVelocity", ctypes.c_float * 3),
        ("eTrackingResult", ctypes.c_int),
        ("bPoseIsValid", ctypes.c_bool),
        ("bDeviceIsConnected", ctypes.c_bool),
    ]


def steamvr_recenter():
    """Move SteamVR's standing origin to the headset's spot and facing, keeping floor height.

    Connects to SteamVR only for the moment of the recenter, so nothing stays attached to it.
    """
    import math
    vr = ctypes.WinDLL(OPENVR_DLL)
    vr.VR_InitInternal2.restype = ctypes.c_uint32
    vr.VR_InitInternal2.argtypes = [ctypes.POINTER(ctypes.c_int), ctypes.c_int, ctypes.c_char_p]
    vr.VR_GetGenericInterface.restype = ctypes.c_void_p
    vr.VR_GetGenericInterface.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_int)]
    err = ctypes.c_int(0)
    vr.VR_InitInternal2(ctypes.byref(err), APP_BACKGROUND, None)
    if err.value != 0:
        raise RuntimeError(f"SteamVR not reachable (VRInitError {err.value})")
    try:
        def table(name):
            e = ctypes.c_int(0)
            p = vr.VR_GetGenericInterface(("FnTable:" + name).encode(), ctypes.byref(e))
            if not p or e.value != 0:
                raise RuntimeError(f"{name} unavailable (error {e.value})")
            return ctypes.cast(p, ctypes.POINTER(ctypes.c_void_p))

        sys_t = table("IVRSystem_026")
        cs_t = table("IVRChaperoneSetup_007")

        poses = (TrackedDevicePose * 1)()
        ctypes.CFUNCTYPE(None, ctypes.c_int, ctypes.c_float, ctypes.POINTER(TrackedDevicePose), ctypes.c_uint32)(
            sys_t[SYS_GET_DEVICE_POSE])(UNIVERSE_RAW, 0.0, poses, 1)
        if not poses[0].bPoseIsValid:
            raise RuntimeError("headset pose not valid")
        hmd = poses[0].mDeviceToAbsoluteTracking.m

        ctypes.CFUNCTYPE(None)(cs_t[CS_REVERT])()  # working copy = live config
        zero = Matrix34()
        ok = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.POINTER(Matrix34))(cs_t[CS_GET_STANDING])(ctypes.byref(zero))
        if not ok:
            raise RuntimeError("could not read the standing zero pose")

        # Headset forward (-Z) flattened onto the floor gives the new yaw.
        fx, fz = -hmd[0][2], -hmd[2][2]
        length = math.hypot(fx, fz)
        if length < 1e-3:
            raise RuntimeError("headset is pointing straight up or down")
        sin_t, cos_t = -fx / length, -fz / length
        new = Matrix34()
        rows = [
            [cos_t, 0.0, sin_t, hmd[0][3]],
            [0.0, 1.0, 0.0, zero.m[1][3]],  # keep the floor height
            [-sin_t, 0.0, cos_t, hmd[2][3]],
        ]
        for r in range(3):
            for c in range(4):
                new.m[r][c] = rows[r][c]

        ctypes.CFUNCTYPE(None, ctypes.POINTER(Matrix34))(cs_t[CS_SET_STANDING])(ctypes.byref(new))
        ok = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.c_int, ctypes.c_bool)(cs_t[CS_COMMIT])(CHAPERONE_LIVE, False)
        if not ok:
            raise RuntimeError("CommitWorkingCopy failed")
        return math.degrees(math.atan2(sin_t, cos_t))
    finally:
        vr.VR_ShutdownInternal()


def run(probe):
    log = logging.getLogger("pi_recenter")
    last_error = None
    while True:
        pvr = None
        try:
            pvr = Pvr()
            pvr.open()
            pvr.check_alive()
            log.info("PVR session open")
            last_error = None
            next_check = time.monotonic() + STATUS_SECONDS
            state = InputState()
            last = (0, 0)
            last_recenter = 0.0
            failures = 0
            while True:
                if time.monotonic() >= next_check:
                    pvr.check_alive()
                    next_check = time.monotonic() + STATUS_SECONDS
                r = pvr.input_state(state)
                if r != PVR_SUCCESS:
                    failures += 1
                    if failures > 120:
                        raise RuntimeError(f"getInputState keeps failing: {r}")
                    time.sleep(POLL_SECONDS)
                    continue
                failures = 0
                buttons = (state.HandButtons[0], state.HandButtons[1])
                if buttons != last:
                    if probe:
                        print(f"left=0x{buttons[0]:04x} right=0x{buttons[1]:04x}", flush=True)
                    pressed = any((b & BUTTON_SYSTEM) and not (l & BUTTON_SYSTEM) for b, l in zip(buttons, last))
                    now = time.monotonic()
                    if pressed and now - last_recenter > DEBOUNCE_SECONDS:
                        last_recenter = now
                        try:
                            yaw = steamvr_recenter()
                            log.info("Pi pressed -> SteamVR playspace recentered (yaw %.0f deg)", yaw)
                        except Exception as e:
                            log.warning("Pi pressed, recenter failed: %s", e)
                    last = buttons
                time.sleep(POLL_SECONDS)
        except Exception as e:  # PVR not running yet, headset off, etc.
            if str(e) != last_error:  # log each reason once, not every retry
                log.warning("%s; retrying every %.0f s", e, RETRY_SECONDS)
                last_error = str(e)
        finally:
            if pvr is not None:
                try:
                    pvr.close()
                except Exception:
                    pass
        time.sleep(RETRY_SECONDS)


def main():
    probe = "--probe" in sys.argv
    handlers = [logging.handlers.RotatingFileHandler(
        os.path.join(HERE, "pi_recenter.log"), maxBytes=500_000, backupCount=1, encoding="utf-8")]
    if probe or sys.stdout is not None:
        handlers.append(logging.StreamHandler(sys.stdout))
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s", handlers=handlers)
    run(probe)


if __name__ == "__main__":
    main()
