// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026 hemiize
// Counts what the mask hides and compares it with the exact circle. Own code from the driver.
#include "../CustomHeadsetOpenVR/src/HiddenArea/HiddenArea.h"
#include "../CustomHeadsetOpenVR/src/Config/Config.h"
#include <cstdio>
#include <cmath>
void DriverLog(const char*, ...) {}
static double Side(vr::HmdVector2_t a, vr::HmdVector2_t b, double x, double y){ return (b.v[0]-a.v[0])*(y-a.v[1])-(b.v[1]-a.v[1])*(x-a.v[0]); }
int main(){ int bad=0;
 for(int eye=0;eye<2;eye++) for(double a : {0.0,44.0,46.0,48.0,50.0,60.0}) { HiddenAreaMeshConfig c; c.enable=true; c.lensAngle=a; HiddenArea::View v; float o=tanf(47.7875f*3.14159265f/180),i=tanf(41.7065f*3.14159265f/180); v.left=eye?-i:-o; v.right=eye?o:i; v.bottom=-tanf(45.98f*3.14159265f/180); v.top=tanf(43.526f*3.14159265f/180); v.uncertainty=tanf(3.14159265f/180);
  double hid[2]={}; double smallest=99; int both=0,none=0; const int N=300; std::vector<vr::HmdVector2_t> m[2]; for(int t=0;t<2;t++){ c.testMode=t; m[t]=HiddenArea::CreateHiddenAreaMesh((vr::EVREye)eye,vr::k_eHiddenAreaMesh_Standard,c,v);} 
  for(int y=0;y<N;y++) for(int x=0;x<N;x++){ double u=(x+.4137)/N,w=(y+.6271)/N; bool in[2]={}; for(int t=0;t<2;t++) for(size_t k=0;k+2<m[t].size();k+=3){ double p=Side(m[t][k],m[t][k+1],u,w),q=Side(m[t][k+1],m[t][k+2],u,w),r=Side(m[t][k+2],m[t][k],u,w); if((p>0&&q>0&&r>0)||(p<0&&q<0&&r<0)) { in[t]=true; hid[t]++; break; } } both+=in[0]&&in[1]; none+=!in[0]&&!in[1]; if(in[0]){ double tx=v.left+u*(v.right-v.left),ty=v.bottom+w*(v.top-v.bottom); smallest=std::min(smallest,atan(hypot(tx,ty))*180/3.14159265); } }
  bool finite=true; for(auto&p:m[0]) finite&=p.v[0]>=-1e-6&&p.v[0]<=1.000001&&p.v[1]>=-1e-6&&p.v[1]<=1.000001; bool ok=finite&&both==0&&none<=3&&(a==0||smallest>std::min(a,45.0)-.35); bad+=!ok;
  printf("eye %d angle %2.0f: %3zu triangles, hidden %5.2f %%, test mode covers %5.2f %%, both %d, neither %d, hidden from %.1f deg %s\n",eye,a,m[0].size()/3,hid[0]/N/N*100,hid[1]/N/N*100,both,none,smallest,ok?"ok":"BAD"); }
 return bad; }
