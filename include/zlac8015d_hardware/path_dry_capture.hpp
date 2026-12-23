#pragma once
#include "zlac8015d_hardware/path_dry.hpp"
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <memory>
#include <thread>

namespace path_dry {
// Single producer, one-shot capture. The worker only reads the buffer after
// release publication. No file system or queue wait in the periodic path.
class Capture {
  struct Sample {
    int64_t stamp,steady;
    Plant plant;
  };
  static constexpr size_t capacity=4096;
  enum Stage {collecting,ready,cancelled,overflow};
  static_assert(std::atomic<Stage>::is_always_lock_free);
  std::atomic<Stage> stage{collecting};
  std::unique_ptr<Sample[]> data;
  size_t count=0;
  bool sealed=false;
  std::thread worker;

  void write_file(const std::filesystem::path &dir, int direction) noexcept {
    try {
      while(stage.load(std::memory_order_acquire)==collecting)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      if(stage.load()!=ready) return;
      const auto tmp=dir/"cycles.partial";
      std::ofstream out;
      out.exceptions(std::ios::badbit|std::ios::failbit);
      out.imbue(std::locale::classic());
      out.open(tmp);
      out<<"stamp_ns,steady_ns,seq,phase,direction,t,posR,posL,qR,qL,rawR,rawL,simR,simL\n";
      out<<std::setprecision(17);
      for(size_t i=0;i<count;i++){
        const auto &s=data[i];
        const auto &p=s.plant;
        out<<s.stamp<<','<<s.steady<<','<<p.seq<<','<<p.phase<<','<<direction<<','<<p.elapsed;
        for(const auto &pair:{p.pos,p.vel,p.raw,p.applied}) out<<','<<pair[0]<<','<<pair[1];
        out<<'\n';
      }
      out.close();
      std::filesystem::rename(tmp,dir/"cycles.csv");
    }catch(...){ /* no final file: caller must reject this capture */ }
  }
public:
  bool start(const std::filesystem::path &dir, int direction){
    try {
      if(data || !dir.is_absolute() || !std::filesystem::create_directory(dir)) return false;
      data=std::make_unique<Sample[]>(capacity);
      worker=std::thread(&Capture::write_file,this,dir,direction);
      return true;
    }catch(...){ return false; }
  }
  void record(const Plant &p, int64_t stamp) noexcept {
    if(!data || sealed || p.phase==waiting) return;
    if(count==capacity){
      sealed=true;
      stage.store(overflow,std::memory_order_release);
      return;
    }
    const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    data[count++]={stamp,ns,p};
    if(p.phase==complete || p.phase==fault){
      sealed=true;
      stage.store(ready,std::memory_order_release);
    }
  }
  ~Capture(){
    Stage expected=collecting;
    stage.compare_exchange_strong(expected,cancelled);
    if(worker.joinable()) worker.join();
  }
};
} // namespace path_dry
