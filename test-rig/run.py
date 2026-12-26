# SPDX-License-Identifier: GPL-2.0-only
# Copyright (C) 2026 hemiize
"""Run a driver build against the mock headset in an isolated vrserver.

python run.py <driver folder> [seconds] [NAME=VALUE ...]
The driver folder is copied; in the copy only the runtime's DLL name is changed to the mock's.
SteamVR config, logs and %APPDATA% are redirected, so the real setup is not touched.
"""
import json, os, shutil, subprocess, sys, threading, time
HERE = os.path.dirname(os.path.abspath(__file__))
STEAMVR = r"C:\Program Files (x86)\Steam\steamapps\common\SteamVR"
src, secs = sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "36"
extra = dict(a.split("=", 1) for a in sys.argv[3:])
if "vrserver.exe" in subprocess.run(["tasklist"], capture_output=True, text=True, errors="ignore").stdout:
    sys.exit("SteamVR is running, not touching it")
box = os.path.join(HERE, "box")
for _ in range(40):  # the server of the last run may still have its log open
    shutil.rmtree(box, ignore_errors=True)
    if not os.path.exists(box): break
    time.sleep(0.25)
for d in ("config", "logs", "appdata/CustomHeadset", "localappdata/openvr"):
    os.makedirs(os.path.join(box, d))
drv = os.path.join(box, "CustomHeadsetOpenVR")
shutil.copytree(src, drv)
dll = os.path.join(drv, "bin", "win64", "driver_CustomHeadsetOpenVR.dll")
b = open(dll, "rb").read()
assert b.count(b"libPVRClient64.dll") >= 1
real = extra.pop("REAL", None)  # REAL=1: the real Pimax runtime and headset, unmodified driver, with real.exe instead of client.exe
if not real: open(dll, "wb").write(b.replace(b"libPVRClient64.dll", b"mockPVRClient6.dll"))
edits = int(extra.pop("EDITS", 0))  # EDITS=n: change the IPD n times, as the GUI does
overrides = int(extra.pop("OVERRIDES", 0))  # OVERRIDES=n: n FOV changes over the pipe, each followed at once by an unrelated one
lone = extra.pop("LONE", None)  # LONE=1: without the unrelated change
profiles = int(extra.pop("PROFILES", 0))  # PROFILES=n: switch the lens profile n times
badpipe = extra.pop("BADPIPE", None)  # BADPIPE=1: send broken messages over the pipe
quit_ = extra.pop("QUIT", None)  # QUIT=1: let vrserver end by itself and check how
model = extra.pop("MODEL", None)  # MODEL=1: with Pimax's controller models, so the controller poses get the offset from them
nullhmd = extra.pop("NULLHMD", None)  # NULLHMD=1: SteamVR's own test headset, to see what SteamVR costs without this driver
room = extra.pop("ROOM", None)  # ROOM=<chaperone_info.vrchap>: start with a copy of that room, for tests that move the playspace
if room: shutil.copy(room, os.path.join(box, "config", "chaperone_info.vrchap"))
settings = extra.pop("SETTINGS", os.path.join(os.environ["APPDATA"], "CustomHeadset", "settings.json"))
shutil.copy(settings, os.path.join(box, "appdata", "CustomHeadset", "settings.json"))
paths = os.path.join(box, "openvrpaths.vrpath")
drivers = [drv]
if model:  # only the resources, none of Pimax's code
    aapvr = os.path.join(box, "aapvr"); drivers.insert(0, aapvr)
    shutil.copytree(r"C:\Program Files\Pimax\SteamVRSupport\drivers\aapvr\resources", os.path.join(aapvr, "resources"))
    json.dump({"alwaysActivate": False, "name": "aapvr", "directory": "", "resourceOnly": True, "hmd_presence": []}, open(os.path.join(aapvr, "driver.vrdrivermanifest"), "w"))
cfg = {"config": [os.path.join(box, "config")], "external_drivers": drivers, "jsonid": "vrpathreg", "log": [os.path.join(box, "logs")], "runtime": [STEAMVR], "version": 1}
json.dump(cfg, open(paths, "w"), indent=1)
off = {f"driver_{n}": {"enable": False} for n in ("slimevr", "vrlink", "lighthouse", "oculus", "oculus_legacy", "gamepad", "null", "prism", "htc")}
if nullhmd: off["driver_null"] = {"enable": True, "loadPriority": -999}
json.dump({"steamvr": {"enableHomeApp": False, **({"forcedDriver": "null", "activateMultipleDrivers": True} if nullhmd else {})}, **off, "driver_CustomHeadsetOpenVR": {"enable": True}}, open(os.path.join(box, "config", "steamvr.vrsettings"), "w"), indent=1)
env = dict(os.environ, MOCK_LOG=os.path.join(box, "mock.log"), VR_PATHREG_OVERRIDE=paths, APPDATA=os.path.join(box, "appdata"), LOCALAPPDATA=os.path.join(box, "localappdata"), PATH=os.path.join(HERE, "bin") + ";" + os.environ["PATH"], **extra)
import ctypes
from ctypes import wintypes as w
class Mem(ctypes.Structure): _fields_ = [("cb", w.DWORD), ("faults", w.DWORD)] + [(n, ctypes.c_size_t) for n in ("pws", "ws", "a", "b", "c", "d", "pagefile", "ppagefile", "private")]
def usage(h):
    m = Mem(); m.cb = ctypes.sizeof(m); n = w.DWORD(); k = ctypes.WinDLL("kernel32"); k.K32GetProcessMemoryInfo.argtypes = [w.HANDLE, ctypes.c_void_p, w.DWORD]; k.GetProcessHandleCount.argtypes = [w.HANDLE, ctypes.c_void_p]
    k.K32GetProcessMemoryInfo(int(h), ctypes.byref(m), m.cb); k.GetProcessHandleCount(int(h), ctypes.byref(n)); return m.private / 1e6, n.value
def watch():
    time.sleep(16)
    while srv.poll() is None: use.append(usage(srv._handle)); time.sleep(2)
use = []
srv = subprocess.Popen([os.path.join(STEAMVR, "bin", "win64", "vrserver.exe")] + ([] if quit_ else ["--keepalive"]), env=env, cwd=os.path.join(STEAMVR, "bin", "win64"))
def edit():
    f = os.path.join(box, "appdata", "CustomHeadset", "settings.json")
    time.sleep(12)
    for i in range(edits):
        j = json.load(open(f))
        j["dreamAirSE"]["ipd"] = 60 + i * 0.1
        text = json.dumps(j, indent=4)
        # hit the moment where the driver writes its own file into the same folder
        d = os.path.join(box, "appdata", "CustomHeadset", "diagnostic.json"); m = os.path.getmtime(d)
        while os.path.getmtime(d) == m: time.sleep(0.0005)
        open(f, "w").write(text)
        time.sleep(0.4)
def send(p, name, data):
    n, data = name.encode(), data.encode() if isinstance(data, str) else data
    p.write(bytes([len(n)]) + n + b"\0" + len(data).to_bytes(4, "little") + data + b"\0")
def pipe():
    time.sleep(10)
    p = open(r"\\.\pipe\CustomHeadset", "r+b", buffering=0)
    for i in range(overrides):
        o = {"dreamAirSE": {"maxFovX": 60 + i}}
        send(p, "ConfigOverride", json.dumps(o)); lone or send(p, "ConfigOverride", json.dumps({**o, "forceTracking": False})); time.sleep(0.8)
    for i in range(profiles):
        send(p, "ConfigOverride", json.dumps({"dreamAirSE": {"distortionProfile": ["Dream Air SE Default", "Dream Air SE like Pimax", "missing"][i % 3]}})); time.sleep(0.1)
    if badpipe:
        for m in badpipe.split("|") if badpipe != "1" else ("{", "null", "5", "[]", '"x"', '{"dreamAirSE": 5}', '{"dreamAirSE": {"subpixelOffsets": ["a"]}}'):
            try: send(p, "ConfigOverride", m)
            except OSError as e: print("pipe lost after", m, e, flush=True); break
            time.sleep(0.5); print("sent", m, "| vrserver alive:", srv.poll() is None, flush=True)
            if srv.poll() is not None: break
try:
    if overrides or profiles or badpipe: threading.Thread(target=pipe, daemon=True).start()
    threading.Thread(target=watch, daemon=True).start()
    if edits: threading.Thread(target=edit, daemon=True).start()
    time.sleep(3)
    print("vrserver running:", srv.poll() is None, flush=True)
    r = subprocess.run([os.path.join(HERE, "bin", "real.exe" if real else "client.exe"), secs], env=env, timeout=float(secs) + 120)
    if not real: print(*open(os.path.join(box, "mock.log")).read().splitlines()[-2:], sep="\n")
    h = os.path.join(box, "mock.log.haptics"); print(open(h).read() if os.path.exists(h) else "no vibration calls")
    print("gaze valid at the end:", json.load(open(os.path.join(box, "appdata", "CustomHeadset", "diagnostic.json")))["eyeTracking"]["valid"])
    if use: print("vrserver memory MB", " ".join(f"{m:.0f}" for m, _ in use), "| handles", " ".join(str(n) for _, n in use))
    if quit_:
        t = time.time()
        try: srv.wait(30); print(f"vrserver ended by itself after {time.time() - t:.1f} s with code {srv.returncode}")
        except subprocess.TimeoutExpired: print("vrserver did not end by itself within 30 s")
    print("client exit", r.returncode, "| vrserver still alive:", srv.poll() is None)
finally:
    if srv.poll() is None:
        srv.terminate()
        srv.wait(10)
