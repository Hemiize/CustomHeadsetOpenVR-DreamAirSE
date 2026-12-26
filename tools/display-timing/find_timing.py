# SPDX-License-Identifier: MIT
# Copyright (c) 2026 hemiize
"""Find the display timing of a headset by looking at how still the world is.

SteamVR has to know how long after the start of a frame the picture is really lit. If that value is wrong, everything moves a
little along with the head or against it whenever you turn. It can't be measured without looking through the lenses, so this
lets you turn it with the controllers and does the bookkeeping. You don't see the number, and every round starts somewhere
else, so the rounds can be compared.

    right grip              later
    left grip               earlier
    both grips for 1 s      this is the best one, next round

    python find_timing.py                 do it. SteamVR must be running with this driver, best in a calm place without a game
    python find_timing.py --rounds 7      more rounds than 5
    python find_timing.py --headset NAME  the block in settings.json, if it isn't dreamAirSE

Nothing is saved without asking. Until then the driver only borrows the value and goes back when this ends.
"""

import argparse
import ctypes
import json
import os
import random
import shutil
import statistics
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "pi-recenter"))
from pi_recenter import APP_BACKGROUND, OPENVR_DLL, PVR_SUCCESS, InputState, Pvr  # noqa: E402

KEY = "secondsFromVsyncToPhotons"
LOWEST, HIGHEST = 0, 20  # ms
FIRST_STEP, STEP = 2, 1  # ms, rough until the direction changes for the first time
HOLD_SECONDS = 1.0
UNSURE_MS = 2.5  # rounds that differ by more than this say little
BUTTON_GRIP = 0x08
LEFT, RIGHT = 0, 1
PROP_VSYNC_TO_PHOTONS = 2001
SYS_INDEX_FOR_ROLE, SYS_GET_FLOAT, SYS_HAPTIC = 18, 23, 39  # in VR_IVRSystem_FnTable, IVRSystem_026


class Driver:
    """Sends settings to the driver's pipe. The driver forgets them when the pipe is closed."""

    def __init__(self, headset):
        self.headset = headset
        self.pipe = open(r"\\.\pipe\CustomHeadset", "r+b", buffering=0)
        self.send("PauseOutput", b"")  # there is nobody here to read what it says

    def send(self, name, data):
        name = name.encode()
        self.pipe.write(bytes([len(name)]) + name + b"\0" + len(data).to_bytes(4, "little") + data + b"\0")

    def set(self, ms):
        self.send("ConfigOverride", json.dumps({self.headset: {KEY: ms / 1000}}).encode())

    def close(self):
        self.pipe.close()


class SteamVR:
    """Vibration, and what SteamVR uses at the moment."""

    def __init__(self):
        self.vr = ctypes.WinDLL(OPENVR_DLL)
        self.vr.VR_InitInternal2.restype = ctypes.c_uint32
        self.vr.VR_InitInternal2.argtypes = [ctypes.POINTER(ctypes.c_int), ctypes.c_int, ctypes.c_char_p]
        self.vr.VR_GetGenericInterface.restype = ctypes.c_void_p
        self.vr.VR_GetGenericInterface.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_int)]
        err = ctypes.c_int(0)
        self.vr.VR_InitInternal2(ctypes.byref(err), APP_BACKGROUND, None)
        if err.value:
            raise RuntimeError(f"SteamVR is not running (VRInitError {err.value})")
        table = self.vr.VR_GetGenericInterface(b"FnTable:IVRSystem_026", ctypes.byref(err))
        if not table:
            raise RuntimeError("this version of SteamVR is not supported")
        table = ctypes.cast(table, ctypes.POINTER(ctypes.c_void_p))
        self.index_for_role = ctypes.CFUNCTYPE(ctypes.c_uint32, ctypes.c_int)(table[SYS_INDEX_FOR_ROLE])
        self.get_float = ctypes.CFUNCTYPE(
            ctypes.c_float, ctypes.c_uint32, ctypes.c_int, ctypes.POINTER(ctypes.c_int))(table[SYS_GET_FLOAT])
        self.haptic = ctypes.CFUNCTYPE(None, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_ushort)(table[SYS_HAPTIC])

    def timing(self):
        err = ctypes.c_int(0)
        value = self.get_float(0, PROP_VSYNC_TO_PHOTONS, ctypes.byref(err))
        if err.value:
            raise RuntimeError(f"SteamVR has no display timing for this headset (error {err.value})")
        return value * 1000

    def buzz(self, hands, seconds=0.0):
        end = time.monotonic() + seconds
        while True:
            for hand in hands:
                self.haptic(self.index_for_role(hand + 1), 0, 3000)
            if time.monotonic() >= end:
                return
            time.sleep(0.01)

    def close(self):
        self.vr.VR_ShutdownInternal()


class Grips:
    """Turns the two grip buttons into "later", "earlier" and "done". One alone counts when it is let go."""

    def __init__(self):
        self.pressed = [False, False]
        self.both_since = None
        self.was_both = False

    def update(self, left, right, now):
        event = None
        if left and right:
            self.was_both = True
            if self.both_since is None:
                self.both_since = now
            elif self.both_since and now - self.both_since >= HOLD_SECONDS:
                self.both_since = False  # only once
                event = "done"
        else:
            self.both_since = None
            if not self.was_both:
                if self.pressed[LEFT] and not left:
                    event = "earlier"
                elif self.pressed[RIGHT] and not right:
                    event = "later"
            if not left and not right:
                self.was_both = False
        self.pressed = [left, right]
        return event


def read_grips(pvr, state, grips):
    """Waits for the next event."""
    next_check = time.monotonic() + 1
    while True:
        now = time.monotonic()
        if now > next_check:
            pvr.check_alive()
            next_check = now + 1
        if pvr.input_state(state) == PVR_SUCCESS:
            event = grips.update(
                bool(state.HandButtons[LEFT] & BUTTON_GRIP), bool(state.HandButtons[RIGHT] & BUTTON_GRIP), now)
            if event:
                return event
        time.sleep(1 / 120)


def one_round(start, next_event, driver, steamvr):
    value, step, last = start, FIRST_STEP, None
    while True:
        driver.set(value)
        deadline = time.monotonic() + 2
        while abs(steamvr.timing() - value) > 0.01:
            if time.monotonic() > deadline:
                raise RuntimeError("SteamVR doesn't take the value over. Is the headset running with this driver?")
            time.sleep(0.02)
        event = next_event()
        if event == "done":
            steamvr.buzz((LEFT, RIGHT), 0.4)
            return value
        if last and event != last:
            step = STEP
        last = event
        wanted = value + (step if event == "later" else -step)
        value = min(max(wanted, LOWEST), HIGHEST)
        steamvr.buzz((RIGHT if event == "later" else LEFT,), 0.3 if value != wanted else 0)  # long at the end of the range


def starts(rounds):
    """Alternately from below and above, so that stopping too early in one direction cancels out."""
    low_first = random.random() < 0.5
    return [random.randint(LOWEST, 4) if (i % 2 == 0) == low_first else random.randint(14, HIGHEST) for i in range(rounds)]


def save(path, headset, ms):
    with open(path, encoding="utf-8") as f:
        settings = json.load(f)
    if not isinstance(settings.get(headset), dict):
        raise RuntimeError(f"there is no {headset} in {path}")
    backup = f"{path}.backup-{time.strftime('%Y-%m-%d-%H%M%S')}"
    shutil.copy2(path, backup)
    settings[headset][KEY] = round(ms / 1000, 4)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(settings, f, indent=4, ensure_ascii=False)
    print(f"Saved. The old settings are in {backup}")


def main():
    parser = argparse.ArgumentParser(description="Find the display timing by eye.")
    parser.add_argument("--rounds", type=int, default=5)
    parser.add_argument("--headset", default="dreamAirSE")
    args = parser.parse_args()
    if args.rounds < 2:
        parser.error("it takes at least 2 rounds to see whether they agree")

    steamvr = driver = pvr = None
    try:
        steamvr = SteamVR()
        before = steamvr.timing()
        driver = Driver(args.headset)
        pvr = Pvr()
        pvr.open()
        pvr.check_alive()
        state, grips = InputState(), Grips()
        print("Look at something fixed about 2 m away and turn your head quickly left and right, again and again.\n"
              "Find the spot where it stays put and moves neither with you nor against you.\n"
              "  right grip: later    left grip: earlier    both grips for 1 s: best, next round\n"
              "A long buzz means that it doesn't go further.\n")
        found = []
        for i, start in enumerate(starts(args.rounds)):
            print(f"Round {i + 1} of {args.rounds} ...", flush=True)
            found.append(one_round(start, lambda: read_grips(pvr, state, grips), driver, steamvr))
        for _ in range(3):
            steamvr.buzz((LEFT, RIGHT), 0.25)
            time.sleep(0.25)
        best, spread = statistics.median(found), statistics.stdev(found)
        driver.set(best)
        print(f"\nYou can take the headset off.\nRounds: {', '.join(f'{v:g}' for v in found)} ms. Until now: {before:g} ms.")
        if spread > UNSURE_MS:
            print(f"They differ too much (by {spread:.1f} ms) to say that {best:g} ms is better. Leaving everything as it was.")
            return 0
        print(f"Best: {best:g} ms, the rounds differ by {spread:.1f} ms.")
        if abs(best - before) < 0.5:
            print("That is what it already uses.")
            return 0
        if input("Save it? [y/N] ").strip().lower() == "y":
            save(os.path.join(os.environ["APPDATA"], "CustomHeadset", "settings.json"), args.headset, best)
        return 0
    except KeyboardInterrupt:
        print("\nStopped, nothing was changed.")
        return 1
    except (OSError, RuntimeError) as e:
        print(f"That didn't work: {e}")
        return 1
    finally:
        if driver:
            driver.close()
        if pvr:
            try:
                pvr.close()
            except OSError:
                pass
        if steamvr:
            steamvr.close()


if __name__ == "__main__":
    sys.exit(main())
