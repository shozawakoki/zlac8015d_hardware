#pragma once
// Simulated plant and controller, with no transport or device dependency.
// All pairs use right then left. Time is in seconds.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace path_dry {
using Pair = std::array<double,2>;
using State = std::array<double,6>;
constexpr double r=.064, track=.354, a=.177, b=18., pi=3.141592653589793;
constexpr double step=.005, cap=.5, slew=2.; // simulation only
constexpr const char* names[]={"right_wheel_joint","left_wheel_joint"};
struct Pose { double x=0,y=0,h=0; };
struct Request { Pair raw{}; double seq=0; };
enum Phase { waiting=0, running=1, complete=2, fault=3 };

inline bool period_ok(double dt){return dt>0 && dt<=.025;}
inline bool valid(Pair p){return std::isfinite(p[0]) && std::isfinite(p[1]);}

inline Pose integrate(Pose p,Pair dq){
  const double ds=r*(dq[0]+dq[1])/2, dh=r*(dq[0]-dq[1])/track;
  return {p.x+ds*std::cos(p.h+dh/2),p.y+ds*std::sin(p.h+dh/2),p.h+dh};
}

// Exact transaction order: read integrates the previous accepted current,
// update observes the resulting position and that same current, write accepts
// exactly one new R,L pair or latches. No physics is advanced after stopping.
struct Plant {
  Pair pos{},vel{},applied{},raw{};
  double seq=0, elapsed=0;
  Phase phase=waiting;
  void stop(Phase reason=fault){
    if(phase!=fault && phase!=complete) phase=reason;
    applied={};
  }
  void read(double dt){
    if(phase!=running) return;
    if(!period_ok(dt)){stop(); return;}
    for(int i=0;i<2;i++){
      const double dv=dt*b*applied[i];
      pos[i]+=dt*(vel[i]+dv*.5);
      vel[i]+=dv;
      if(!std::isfinite(pos[i]) || !(std::abs(vel[i])<32.)){stop(); return;}
    }
    elapsed+=dt;
  }
  void write(Request cmd,double dt){
    if(phase==fault || phase==complete) return;
    if(phase==waiting && cmd.seq==0 && cmd.raw==Pair{}) return;
    if(phase==running && cmd.seq==-1 && cmd.raw==Pair{}){stop(complete);return;}
    if(!period_ok(dt) || cmd.seq!=seq+1 || !valid(cmd.raw)){stop();return;}
    raw=cmd.raw;
    for(int i=0;i<2;i++){
      const double d=dt*slew;
      applied[i]=std::clamp(std::clamp(raw[i],applied[i]-d,applied[i]+d),-cap,cap);
    }
    phase=running;
    seq=cmd.seq;
  }
};

// A virtual 0.5 m straight or a quarter turn. The test harness uses a
// bounded quintic followed by five seconds of stationary position control.
struct Profile {
  int direction=0; // 0 straight, +1 left, -1 right
  double duration() const {
    const double t=direction==0?1.875*.5/.2:1.875*pi/2/.4;
    return step*std::ceil(t/step-1.e-10);
  }
  State reference(double t) const {
    const double D=duration(), u=std::clamp(t/D,0.,1.);
    const double d=direction==0?.5:direction*pi/2;
    const double s=d*u*u*u*(10+u*(6*u-15)), ds=d*30*u*u*(1-u)*(1-u)/D;
    const double dds=d*60*u*(1-u)*(1-2*u)/(D*D);
    if(!direction) return {s+a,0,ds,0,dds,0};
    const double c=std::cos(s),h=std::sin(s);
    return {a*c,a*h,-a*ds*h,a*ds*c,-a*(ds*ds*c+dds*h),a*(dds*c-ds*ds*h)};
  }
};
inline State derivative(State z,Pose p,Pair current){
  const double c=std::cos(p.h),s=std::sin(p.h);
  const double dx=p.x+a*c-z[0],dy=p.y+a*s-z[1];
  const double m=b*r*(current[0]+current[1])/2;
  const double n=b*r*a*(current[0]-current[1])/track;
  return {z[2]+72*dx,z[3]+72*dy,z[4]+m*c-n*s+1728*dx,
          z[5]+m*s+n*c+1728*dy,13824*dx,13824*dy};
}
inline State add(State x,State k,double dt){
  for(int i=0;i<6;i++) x[i]+=k[i]*dt;
  return x;
}
struct Loop {
  Profile route{};
  State z{a,0,0,0,0,0};
  Pose pose{};
  Pair last_pos{};
  double seq=0,time=0;
  bool failed=false,done=false;
  Request fail(){failed=true;return {{},-2};}
  Request update(Pair pos,Pair applied,double ack,double phase,double dt){
    if(failed || phase==fault) return fail();
    if(done) return {{},-1};
    if(!period_ok(dt)||!valid(pos)||!valid(applied)||ack!=seq||
       phase!=(seq==0?waiting:running)) return fail();
    if(seq==0){
      if(pos!=Pair{} || applied!=Pair{}) return fail();
    }else{
      const auto p=integrate(pose,{pos[0]-last_pos[0],pos[1]-last_pos[1]});
      const Pose mid{(p.x+pose.x)/2,(p.y+pose.y)/2,(p.h+pose.h)/2};
      const auto k1=derivative(z,pose,applied);
      const auto k2=derivative(add(z,k1,dt/2),mid,applied);
      const auto k3=derivative(add(z,k2,dt/2),mid,applied);
      const auto k4=derivative(add(z,k3,dt),p,applied);
      for(int i=0;i<6;i++) z[i]+=dt*(k1[i]+2*k2[i]+2*k3[i]+k4[i])/6;
      time+=dt;
      pose=p;
    }
    last_pos=pos;
    if(time+1.e-10>=route.duration()+5){done=true;return {{},-1};}
    const State ref=route.reference(time);
    const double x=ref[4]+9*(ref[0]-z[0])+6*(ref[2]-z[2])-z[4];
    const double y=ref[5]+9*(ref[1]-z[1])+6*(ref[3]-z[3])-z[5];
    const double c=std::cos(pose.h),s=std::sin(pose.h);
    const double m=x*c+y*s,n=track/(2*a)*(y*c-x*s);
    Pair raw{(m+n)/(r*b),(m-n)/(r*b)};
    if(!valid(raw)) return fail();
    return {raw,++seq};
  }
};
} // namespace path_dry
