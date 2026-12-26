// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// What each Pimax call of the driver costs, in this process and in Pimax's service. Only sets view_rotation_fix to the value it already has.
#include <PVR_API.h>
#include <windows.h>
#include <tlhelp32.h>
#include <cstdio>
#include <cmath>
#include <vector>
#include <string>
#include <functional>
#include <algorithm>
static double Now(){ LARGE_INTEGER a,f; QueryPerformanceCounter(&a); QueryPerformanceFrequency(&f); return (double)a.QuadPart/f.QuadPart; }
static std::vector<std::pair<std::string,HANDLE>> procs;
static ULONG64 Cyc(HANDLE h){ ULONG64 x=0; QueryProcessCycleTime(h,&x); return x; }
int main(){
	HANDLE sn=CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS,0); PROCESSENTRY32 pe={sizeof pe}; for(BOOL k=Process32First(sn,&pe);k;k=Process32Next(sn,&pe)){ std::string n=pe.szExeFile; if(n.find("pi_")==0||n.find("Pi")==0||n.find("pvr")!=std::string::npos||n.find("latform_")!=std::string::npos||n.find("imax")!=std::string::npos){ HANDLE h=OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION,0,pe.th32ProcessID); if(h)procs.push_back({n,h}); } }
	procs.push_back({"this program",GetCurrentProcess()});
	double t=Now(); ULONG64 c=Cyc(GetCurrentProcess()); while(Now()-t<.2); double hz=(Cyc(GetCurrentProcess())-c)/.2;
	pvrEnvHandle env={}; if(pvr_initialise(&env)!=pvr_success)return 1; pvrSessionHandle s={}; if(pvr_createSession(env,&s)!=pvr_success)return 1; Sleep(1000);
	int fix=pvr_getIntConfig(s,"view_rotation_fix",-1); printf("view_rotation_fix is %d\n",fix);
	auto once=[&](const char*n,std::function<void()>f){ std::vector<double> v; for(int i=0;i<300;i++){ double a=Now(); f(); v.push_back((Now()-a)*1e6); Sleep(1);} std::sort(v.begin(),v.end()); printf("%-26s median %7.1f us  99%% %7.1f  worst %7.1f\n",n,v[150],v[297],v[299]); };
	pvrTrackingState ts; pvrInputState is; pvrHmdStatus hs; pvrEyeRenderInfo er; pvrEyeTrackingInfo et;
	once("time",[&]{pvr_getTimeSeconds(env);}); once("tracking state",[&]{pvr_getTrackingState(s,pvr_getTimeSeconds(env),&ts);}); once("input state",[&]{pvr_getInputState(s,&is);}); once("headset status",[&]{pvr_getHmdStatus(s,&hs);}); once("eye render info",[&]{pvr_getEyeRenderInfo(s,pvrEye_Left,&er);}); once("gaze",[&]{pvr_getEyeTrackingInfo(s,pvr_getTimeSeconds(env),&et);});
	once("get int config",[&]{pvr_getIntConfig(s,"hmd_buttons",0);}); if(fix>=0)once("set int config (same)",[&]{pvr_setIntConfig(s,"view_rotation_fix",fix);});
	once("controller type",[&]{char b[64]; pvr_getTrackedDeviceStringProperty(s,pvrTrackedDevice_LeftController,pvrTrackedDeviceProp_ControllerType_String,b,64);}); once("battery",[&]{pvr_getTrackedDeviceIntProperty(s,pvrTrackedDevice_LeftController,pvrTrackedDeviceProp_BatteryPercent_int,-1);});
	auto load=[&](const char*n,double rate,std::function<void()>f){ std::vector<ULONG64> a; HANDLE tm=CreateWaitableTimerExA(nullptr,nullptr,2,TIMER_ALL_ACCESS); LARGE_INTEGER due; double st=Now(),next=st; for(auto&p:procs)a.push_back(Cyc(p.second)); while(Now()-st<6){ if(f)f(); next+=1/rate; double w=next-Now(); if(w>0){ due.QuadPart=-(LONGLONG)(w*1e7); SetWaitableTimer(tm,&due,0,0,0,0); WaitForSingleObject(tm,1000);} } double e=Now()-st; printf("%-34s",n); for(size_t i=0;i<procs.size();i++){ double q=(Cyc(procs[i].second)-a[i])/hz/e*100; if(q>.15)printf(" | %s %.2f%%",procs[i].first.c_str(),q);} printf("\n"); };
	auto pose=[&]{pvr_getTrackingState(s,pvr_getTimeSeconds(env),&ts);}; auto bg=[&]{ pvr_getHmdStatus(s,&hs); pvr_getIntConfig(s,"hmd_buttons",0); pvr_getEyeRenderInfo(s,pvrEye_Left,&er); pvr_getEyeRenderInfo(s,pvrEye_Right,&er); if(fix>=0)pvr_setIntConfig(s,"view_rotation_fix",fix); for(int d=0;d<2;d++){char b[64]; auto dev=d?pvrTrackedDevice_RightController:pvrTrackedDevice_LeftController; pvr_getTrackedDeviceStringProperty(s,dev,pvrTrackedDeviceProp_ControllerType_String,b,64); pvr_getTrackedDeviceStringProperty(s,dev,pvrTrackedDeviceProp_ControllerType_String,b,64); pvr_getTrackedDeviceIntProperty(s,dev,pvrTrackedDeviceProp_BatteryPercent_int,-1);} pvr_getHmdStatus(s,&hs); pvr_getIntConfig(s,"enable_foveated_rendering",0); };
	int n=0; auto eye=[&]{pvr_getEyeRenderInfo(s,pvrEye_Left,&er); pvr_getEyeRenderInfo(s,pvrEye_Right,&er);}; auto dev=[&](bool type,bool bat){ for(int d=0;d<2;d++){char b[64]; auto v=d?pvrTrackedDevice_RightController:pvrTrackedDevice_LeftController; if(type){ if(pvr_getTrackedDeviceStringProperty(s,v,pvrTrackedDeviceProp_ControllerType_String,nullptr,0)>0) pvr_getTrackedDeviceStringProperty(s,v,pvrTrackedDeviceProp_ControllerType_String,b,64);} if(bat)pvr_getTrackedDeviceIntProperty(s,v,pvrTrackedDeviceProp_BatteryPercent_int,-1);} };
	auto oldBg=[&]{ pvr_getHmdStatus(s,&hs); pvr_getIntConfig(s,"hmd_buttons",0); eye(); if(fix>=0)pvr_setIntConfig(s,"view_rotation_fix",fix); dev(true,true); pvr_getHmdStatus(s,&hs); pvr_getIntConfig(s,"enable_foveated_rendering",0); };
	auto newBg=[&]{ n++; pvr_getHmdStatus(s,&hs); pvr_getIntConfig(s,"hmd_buttons",0); if(n%8==0)eye(); if(n%40==0&&fix>=0)pvr_setIntConfig(s,"view_rotation_fix",fix); if(n%4==0)dev(true,false); if(n%80==0)dev(false,true); if(n%20==0)pvr_getIntConfig(s,"enable_foveated_rendering",0); };
	for(int r=0;r<4;r++){ load("nothing",20,nullptr); load("old background",45,oldBg); load("new background",45,newBg); }
	pvr_destroySession(s); pvr_shutdown(env); }
