// Independent Humble plugins. No inheritance from or calls into the CAN system.
#include "zlac8015d_hardware/path_dry_capture.hpp"
#include <cstdlib>
#include "hardware_interface/system_interface.hpp"
#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include <string>
#include <vector>

namespace path_dry {
namespace hi=hardware_interface;
namespace ci=controller_interface;
using CB=hi::CallbackReturn;
using Lifecycle=rclcpp_lifecycle::State;
constexpr const char * commands[]={"current_command_a","dry_sequence"};
constexpr const char * states[]={"position","velocity","sim_applied_a","dry_ack",
  "dry_phase","dry_direction","sim_requested_a","dry_time"};
class DrySystem final : public hi::SystemInterface {
  Plant plant;
  Capture capture;
  Request input;
  Pair sequence{};
  double phase=0,direction=0;
  bool activated=false;

public:
  CB on_init(const hi::HardwareInfo & info) override {
    if(hi::SystemInterface::on_init(info)!=CB::SUCCESS || info.joints.size()!=2 ||
       info.hardware_parameters.count("dry_direction")!=1 ||
       info.hardware_parameters.size()!=1) return CB::ERROR;
    const auto & d=info.hardware_parameters.at("dry_direction");
    if(d=="left") direction=1;
    else if(d=="right") direction=-1;
    else if(d!="straight") return CB::ERROR;
    for(const auto *name:names){
      auto j=std::find_if(info.joints.begin(),info.joints.end(),
                          [name](const auto & x){return x.name==name;});
      if(j==info.joints.end() || j->command_interfaces.size()!=2 ||
         j->state_interfaces.size()!=8) return CB::ERROR;
      for(auto *key:commands)
        if(std::none_of(j->command_interfaces.begin(),j->command_interfaces.end(),
           [key](const auto & f){return f.name==key;})) return CB::ERROR;
      for(auto *key:states)
        if(std::none_of(j->state_interfaces.begin(),j->state_interfaces.end(),
           [key](const auto & f){return f.name==key;})) return CB::ERROR;
    }
    if(const char *dir=std::getenv("PATH_DRY_CAPTURE_DIR")){
      if(!capture.start(dir,static_cast<int>(direction))) return CB::ERROR;
    }
    return CB::SUCCESS;
  }
  std::vector<hi::CommandInterface> export_command_interfaces() override {
    std::vector<hi::CommandInterface> result;
    for(int i=0;i<2;i++){
      result.emplace_back(names[i],commands[0],&input.raw[i]);
      result.emplace_back(names[i],commands[1],&sequence[i]);
    }
    return result;
  }
  std::vector<hi::StateInterface> export_state_interfaces() override {
    std::vector<hi::StateInterface> result;
    for(int i=0;i<2;i++){
      double* fields[]={&plant.pos[i],&plant.vel[i],&plant.applied[i],&plant.seq,
                        &phase,&direction,&plant.raw[i],&plant.elapsed};
      for(int f=0;f<8;f++) result.emplace_back(names[i],states[f],fields[f]);
    }
    return result;
  }
  CB on_activate(const Lifecycle &) override {
    if(activated || plant.phase!=waiting) return CB::ERROR;
    activated=true;
    return CB::SUCCESS;
  }
  CB on_deactivate(const Lifecycle &) override {
    plant.stop(); phase=plant.phase; return CB::SUCCESS;
  }
  hi::return_type read(const rclcpp::Time &stamp,const rclcpp::Duration & dt) override {
    plant.read(dt.seconds());
    phase=plant.phase;
    capture.record(plant,stamp.nanoseconds());
    return hi::return_type::OK;
  }
  hi::return_type write(const rclcpp::Time &,const rclcpp::Duration & dt) override {
    if(sequence[0]!=sequence[1]) plant.stop();
    input.seq=sequence[0];
    plant.write(input,dt.seconds());
    phase=plant.phase; // Remain readable after a latched simulated fault.
    return hi::return_type::OK;
  }
};

class DryController final : public ci::ControllerInterface {
  Loop loop;
  bool used=false;
  std::array<size_t,4> cmd{};
  std::array<size_t,12> obs{};
  static ci::InterfaceConfiguration config(bool command){
    ci::InterfaceConfiguration c;
    c.type=ci::interface_configuration_type::INDIVIDUAL;
    for(auto *name:names)
      for(int f=0;f<(command?2:6);f++)
        c.names.push_back(std::string(name)+"/"+(command?commands[f]:states[f]));
    return c;
  }
  template<typename T, size_t N>
  static bool map(const T & handles,const ci::InterfaceConfiguration & c,std::array<size_t,N>& indices){
    if(handles.size()!=N || c.names.size()!=N) return false;
    for(size_t i=0;i<N;i++){
      auto it=std::find_if(handles.begin(),handles.end(),
                 [&](const auto & handle){return handle.get_name()==c.names[i];});
      if(it==handles.end()) return false;
      indices[i]=static_cast<size_t>(it-handles.begin());
    }
    return true;
  }
  void send(const Request& req){
    for(int i=0;i<2;i++){
      command_interfaces_[cmd[2*i]].set_value(req.raw[i]);
      command_interfaces_[cmd[2*i+1]].set_value(req.seq);
    }
  }
public:
  ci::CallbackReturn on_init() override {return CB::SUCCESS;}
  ci::InterfaceConfiguration command_interface_configuration() const override {return config(true);}
  ci::InterfaceConfiguration state_interface_configuration() const override {return config(false);}
  ci::CallbackReturn on_activate(const Lifecycle &) override {
    if(used || !map(command_interfaces_,config(true),cmd) ||
       !map(state_interfaces_,config(false),obs)) return CB::ERROR;
    used=true; return CB::SUCCESS;
  }
  ci::CallbackReturn on_deactivate(const Lifecycle &) override {
    if(used && command_interfaces_.size()==4) send(loop.fail());
    return CB::SUCCESS;
  }
  ci::return_type update(const rclcpp::Time &,const rclcpp::Duration & dt) override {
    auto get=[this](int i){return state_interfaces_[obs[i]].get_value();};
    const double dir=get(5);
    if(get(3)!=get(9) || get(4)!=get(10) || dir!=get(11) ||
       !(dir==0 || dir==1 || dir==-1) || (loop.seq>0 && dir!=loop.route.direction)){
      send(loop.fail()); return ci::return_type::ERROR;
    }
    loop.route.direction=static_cast<int>(dir);
    const auto req=loop.update({get(0),get(6)},{get(2),get(8)},get(3),get(4),dt.seconds());
    send(req);
    return loop.failed?ci::return_type::ERROR:ci::return_type::OK;
  }
};
}
PLUGINLIB_EXPORT_CLASS(path_dry::DrySystem,hardware_interface::SystemInterface)
PLUGINLIB_EXPORT_CLASS(path_dry::DryController,controller_interface::ControllerInterface)
