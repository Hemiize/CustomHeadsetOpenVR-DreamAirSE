# SPDX-License-Identifier: GPL-2.0-only
# Copyright (C) 2026 hemiize
"""CPU time per thread of the simulated vrserver, by the module the thread was started in. python cpu.py <driver> <label> [seconds] [NAME=VALUE...]"""
import ctypes, subprocess, sys, time, collections, os
from ctypes import wintypes as w
RIG=os.path.dirname(os.path.abspath(__file__))
k=ctypes.WinDLL("kernel32",use_last_error=True); nt=ctypes.WinDLL("ntdll"); ps=ctypes.WinDLL("psapi")
k.OpenThread.restype=k.OpenProcess.restype=k.CreateToolhelp32Snapshot.restype=w.HANDLE
for f in (k.CloseHandle,): f.argtypes=[w.HANDLE]
k.QueryThreadCycleTime.argtypes=[w.HANDLE,ctypes.c_void_p]; nt.NtQueryInformationThread.argtypes=[w.HANDLE,ctypes.c_int,ctypes.c_void_p,w.ULONG,ctypes.c_void_p]
class TE(ctypes.Structure): _fields_=[("s",w.DWORD),("u",w.DWORD),("tid",w.DWORD),("pid",w.DWORD),("b",w.LONG),("d",w.LONG),("f",w.DWORD)]
class PE(ctypes.Structure): _fields_=[("s",w.DWORD),("u",w.DWORD),("pid",w.DWORD),("h",ctypes.c_size_t),("m",w.DWORD),("t",w.DWORD),("pp",w.DWORD),("pc",w.LONG),("f",w.DWORD),("exe",ctypes.c_wchar*260)]
class ME(ctypes.Structure): _fields_=[("s",w.DWORD),("m",w.DWORD),("pid",w.DWORD),("g",w.DWORD),("pc",w.DWORD),("base",ctypes.c_void_p),("size",w.DWORD),("h",w.HMODULE),("name",ctypes.c_wchar*256),("path",ctypes.c_wchar*260)]
def snap(flag,T,first,nxt,pid=0):
    h=w.HANDLE(k.CreateToolhelp32Snapshot(flag,pid)); e=T(); e.s=ctypes.sizeof(T); out=[]; ok=getattr(k,first)(h,ctypes.byref(e))
    while ok:
        c=T(); ctypes.pointer(c)[0]=e; out.append(c); ok=getattr(k,nxt)(h,ctypes.byref(e))
    k.CloseHandle(h); return out
def pid():
    r=[p.pid for p in snap(2,PE,"Process32FirstW","Process32NextW") if p.exe=="vrserver.exe"]; return r[0] if r else 0
def sample(p):
    out={}
    for t in snap(4,TE,"Thread32First","Thread32Next"):
        if t.pid!=p: continue
        h=k.OpenThread(0x40|0x800,False,t.tid)
        if not h: continue
        h=w.HANDLE(h); a=ctypes.c_void_p(); c=ctypes.c_ulonglong(); nt.NtQueryInformationThread(h,9,ctypes.byref(a),8,None); k.QueryThreadCycleTime(h,ctypes.byref(c)); out[t.tid]=(a.value or 0,c.value); k.CloseHandle(h)
    return out
drv,label=sys.argv[1:3]; secs=int(sys.argv[3]) if len(sys.argv)>3 else 30
r=subprocess.Popen([sys.executable,"run.py",drv,str(secs+14)]+sys.argv[4:],cwd=RIG,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
time.sleep(14); p=pid(); mods=[(m.base,m.size,m.name) for m in snap(0x18,ME,"Module32FirstW","Module32NextW",p)]
f=ctypes.c_ulonglong; 
def cyc():
    c=f(); k.QueryProcessCycleTime(w.HANDLE(-1),ctypes.byref(c)); return c.value
t0=time.perf_counter(); c0=cyc()
while time.perf_counter()-t0<.2: pass
hz=(cyc()-c0)/.2   # cycles of one fully used core
a=sample(p); t=time.perf_counter(); time.sleep(secs-6); b=sample(p); t=time.perf_counter()-t; r.communicate()
by=collections.Counter(); rows=[]
for tid,(ad,c) in b.items():
    d=c-a.get(tid,(0,0))[1]; m=next((n for x,s,n in mods if x<=ad<x+s),"?"); by[m]+=d; rows.append((d/hz/t*100,m,tid,ad-next((x for x,s,n in mods if x<=ad<x+s),0)))
print(f"## {label}: % of one core over {t:.0f} s | total {sum(by.values())/hz/t*100:.2f}"); [print(f"   {m:38s}{c/hz/t*100:7.3f}") for m,c in by.most_common(8)]
print("   top threads:"); [print(f"   {x:7.3f} {m} +{o:x}") for x,m,_,o in sorted(rows,reverse=True)[:12]]
