#include "zlac8015d_hardware/path_dry.hpp"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <iostream>
#include <iomanip>
using namespace path_dry;
int main(int argc,char**){
  for(int d : {0,1,-1}){
    Plant p; Loop l; l.route.direction=d;
    for(int i=0;i<3000;i++){
      const double dt=argc>2 ? step+((i%5)-2)*.0004 : step;
      p.read(dt);
      Request cmd=l.update(p.pos,p.applied,p.seq,p.phase,dt);
      if(argc>2 && (p.phase==running || p.phase==complete))
        std::cout<<std::setprecision(17)<<d<<','<<p.elapsed<<','<<p.seq<<','<<p.phase<<','
                 <<p.pos[0]<<','<<p.pos[1]<<','<<p.vel[0]<<','<<p.vel[1]<<','
                 <<p.applied[0]<<','<<p.applied[1]<<','<<p.raw[0]<<','<<p.raw[1]<<'\n';
      if(argc==2 && cmd.seq>0)
        std::cout<<std::setprecision(17)<<d<<','<<l.time<<','<<l.pose.x<<','<<l.pose.y<<','
                 <<l.pose.h<<','<<p.applied[0]<<','<<p.applied[1]<<','
                 <<cmd.raw[0]<<','<<cmd.raw[1]<<'\n';
      p.write(cmd,dt);
      assert(p.phase!=fault);
      if(p.phase==complete) {
        if(argc>2){
          std::cout<<d<<','<<p.elapsed<<','<<p.seq<<",2,"<<p.pos[0]<<','<<p.pos[1]<<','
                   <<p.vel[0]<<','<<p.vel[1]<<",0,0,0,0\n";
        }
        break;
      }
    }
    assert(p.phase==complete && p.applied==Pair{});
    assert(std::abs(l.pose.x-(d==0?.5:0.))<.001);
    assert(std::abs(l.pose.h-d*pi/2)<.001);
    p.write({{1.,1.},1.},step);
    assert(p.phase==complete && p.applied==Pair{});
  }
  for(int i=0;i<6;i++){
    Plant p; p.write({{1.,-1.},1},step);
    assert(p.applied[0]==.01 && p.applied[1]==-.01);
    if(i==0) p.write({{1.,1.},1},step);
    if(i==1) p.write({{NAN,1.},2},step);
    if(i==2) p.read(.1);
    if(i==3) p.write({{1.,1.},3},step);
    if(i==4){p.vel[0]=33;p.read(step);}
    if(i==5) p.write({{1.,1.},2},0.);
    assert(p.phase==fault && p.applied==Pair{});
    p.write({{},1},step);
    assert(p.phase==fault);
  }
  Loop l;
  l.update({},{},0,waiting,step);
  assert(l.update({},{},0,running,step).seq==-2);
}
