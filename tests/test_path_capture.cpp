#include "zlac8015d_hardware/path_dry_capture.hpp"
#include <iostream>
#include <string>
using namespace path_dry;
// Use a new temporary parent directory provided by the verification script.
int main(int argc,char** argv){
  if(argc!=2) return 2;
  for(int d:{1,-1,0}){
    const auto dir=std::filesystem::path(argv[1])/std::to_string(d);
    Plant p;
    Loop l;
    l.route.direction=d;
    int64_t ns=1700000000000000000LL;
    {
      Capture c;
      if(!c.start(dir,d)) return 3;
      for(int i=0;i<3000;i++){
        const int64_t period=5000000+((i%5)-2)*400000;
        const double dt=period*1e-9;
        ns+=period;
        p.read(dt);
        c.record(p,ns);
        if(p.phase==complete) {c.record(p,ns); break;}
        p.write(l.update(p.pos,p.applied,p.seq,p.phase,dt),dt);
        if(p.phase==fault) return 4;
      }
    }
    if(!std::filesystem::exists(dir/"cycles.csv") || p.phase!=complete) return 5;
    Capture duplicate;
    if(duplicate.start(dir,d)) return 6;
  }
  return 0;
}
