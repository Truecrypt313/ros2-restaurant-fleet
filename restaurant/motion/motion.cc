#include <random>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/World.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Pose.hh>
#include <cmath>
#include <array>
#include <fstream>
#include <vector>
#include <string>
#include <algorithm>
namespace sim = gz::sim;
class RestaurantMotion final : public sim::System, public sim::ISystemConfigure,
                               public sim::ISystemPreUpdate {
  struct Walker {
    std::string name;
    double left,right,y,speed,phase;
    sim::Entity id=sim::kNullEntity;
    double initial=0;
    bool moved=false;
    double px=0,py=0,tx=0,ty=0,heading=0,blocked=0;
    double x(double t) const {return left+(right-left)*(1-std::abs(1-t));}
  };
  std::mt19937 rng{std::random_device{}()};
  std::vector<Walker> walkers;
  // Match table and chair clearances in room.py, keeping the kitchen lane clear.
  bool freePoint(double x,double y){
    if(std::abs(x)>9.95 || std::abs(y)>6.85)return false;
    for(double c:{-7.,0.,7.})for(double r:{-6.,-3.,0.,3.,6.}){
      double dx=std::abs(x-c-.98),dy=std::abs(y-r);
      if((dx<1.12 && dy<.91)||(dx<.66 && dy<1.42))return false;
    }
    return true;
  }
  void choose(Walker &w){
    std::uniform_real_distribution<double> delta(-5.,5.);
    for(int k=0;k<120;k++){
      double x=w.px+delta(rng),y=w.py+delta(rng);
      if(std::hypot(x-w.px,y-w.py)<.8)continue;
      bool ok=true;
      for(int j=1;j<=150 && ok;j++)
        ok=freePoint(w.px+(x-w.px)*j/150.,w.py+(y-w.py)*j/150.);
      if(!ok)continue;
      w.tx=x;w.ty=y;w.heading=std::atan2(y-w.py,x-w.px);
      w.speed=std::uniform_real_distribution<double>(.45,.95)(rng);
      return;
    }
    w.tx=w.px;w.ty=w.py;
  }
  std::array<sim::Entity,3> robots{};
  sim::Entity world{};
  std::string marker;
  double elapsed=0;
  bool ready=false;
 public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &,sim::EventManager &) override {
    world=entity;
    std::ifstream in(sdf->Get<std::string>("routes"));
    marker=sdf->Get<std::string>("marker");
    Walker w{};
    while(in>>w.name>>w.left>>w.right>>w.y>>w.speed>>w.phase){
      w.initial=w.x(w.phase);
      w.px=w.initial;w.py=w.y;
      w.tx=w.phase<1?w.right:w.left;w.ty=w.py;
      w.heading=w.phase<1?0:3.14159265359;
      walkers.push_back(w);
    }
  }
  void PreUpdate(const sim::UpdateInfo &info,sim::EntityComponentManager &ecm) override {
    if(info.paused || walkers.size()!=9) return;
    elapsed+=std::chrono::duration<double>(info.dt).count();
    if(elapsed<0.04)return;
    double dt=std::min(elapsed,.08);elapsed=0;
    sim::World scene(world);
    std::array<gz::math::Vector3d,3> bots;
    for(int i=0;i<3;i++){
      if(!robots[i]) robots[i]=scene.ModelByName(ecm,"robot"+std::to_string(i+1));
      auto pose=ecm.Component<sim::components::Pose>(robots[i]);
      if(!pose)return;
      bots[i]=pose->Data().Pos();
    }
    for(auto &w:walkers){
      if(!w.id)w.id=scene.ModelByName(ecm,w.name);
      auto pose=ecm.Component<sim::components::Pose>(w.id);
      if(!pose)continue;
      auto pos=pose->Data().Pos();
      if(std::hypot(pos.X()-w.initial,pos.Y()-w.y)>.025)w.moved=true;
      if(std::hypot(w.tx-w.px,w.ty-w.py)<.08 || w.blocked>.65){
        choose(w);w.blocked=0;
      }
      double step=std::min(dt*w.speed,std::hypot(w.tx-w.px,w.ty-w.py));
      double nx=w.px+step*std::cos(w.heading),ny=w.py+step*std::sin(w.heading);
      auto approaching=[&](double x,double y,double radius){
        double dist=std::hypot(nx-x,ny-y);
        return dist<radius && dist<std::hypot(w.px-x,w.py-y);
      };
      bool blocked=!freePoint(nx,ny);
      for(const auto &b:bots)blocked|=approaching(b.X(),b.Y(),1.02);
      for(const auto &other:walkers)
        if(&other!=&w)blocked|=approaching(other.px,other.py,.65);
      if(blocked)w.blocked+=dt;
      else{w.px=nx;w.py=ny;w.blocked=0;}
      sim::Model(w.id).SetWorldPoseCmd(ecm,gz::math::Pose3d(w.px,w.py,0,0,0,w.heading));
    }
    if(!ready && std::all_of(walkers.begin(),walkers.end(),[](auto &w){return w.moved;})){
      std::ofstream out(marker);
      out<<"9\n";ready=out.good();
    }
  }
};
GZ_ADD_PLUGIN(RestaurantMotion,sim::System,sim::ISystemConfigure,sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(RestaurantMotion,"restaurant::Motion")
