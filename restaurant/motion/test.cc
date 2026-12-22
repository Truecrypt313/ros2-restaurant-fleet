#include "motion.cc"
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/PoseCmd.hh>
#include <gz/sim/components/World.hh>
#include <cassert>
#include <iostream>
int main(int argc,char** argv){
  sim::EntityComponentManager e;
  sim::EventManager events;
  auto world=e.CreateEntity();
  e.CreateComponent(world,sim::components::World());
  auto add=[&](std::string name,double x,double y){
    auto id=e.CreateEntity();
    e.CreateComponent(id,sim::components::Model());
    e.CreateComponent(id,sim::components::ParentEntity(world));
    e.CreateComponent(id,sim::components::Name(name));
    e.CreateComponent(id,sim::components::Pose(gz::math::Pose3d(x,y,0,0,0,0)));
    return id;
  };
  auto robot=add("robot1",-9.05,-4.5);
  add("robot2",0,-9);add("robot3",7,-9);
  std::ifstream in(argv[1]);std::string name;double l,r,y,v,t;
  std::vector<sim::Entity> ids;
  while(in>>name>>l>>r>>y>>v>>t)ids.push_back(add(name,l+(r-l)*(1-std::abs(1-t)),y));
  assert(ids.size()==9);
  auto el=std::make_shared<sdf::Element>();
  el->AddElementDescription(std::make_shared<sdf::Element>());
  for(auto s:{"routes","marker"}){
    auto child=std::make_shared<sdf::Element>();child->SetName(s);
    child->AddValue("string","",true);el->AddElementDescription(child);
    el->AddElement(s)->Set(std::string(argv[s==std::string("routes")?1:2]));
  }
  RestaurantMotion sys;sys.Configure(world,el,e,events);
  sim::UpdateInfo info{};info.paused=false;info.dt=std::chrono::milliseconds(50);
  bool turned=false;
  for(int j=0;j<3600;j++){
    if(j==6)e.Component<sim::components::Pose>(robot)->Data().Pos().Y(-9);
    sys.PreUpdate(info,e);
    for(auto id:ids){
      auto c=e.Component<sim::components::WorldPoseCmd>(id);
      assert(c);
      e.Component<sim::components::Pose>(id)->Data()=c->Data();
      auto pos=c->Data().Pos();
      if(std::abs(std::remainder(pos.Y()-1.5,3.))>.1)turned=true;
      for(double x:{-7.,0.,7.})for(double y:{-6.,-3.,0.,3.,6.}){
        double dx=std::abs(pos.X()-x-.98),dy=std::abs(pos.Y()-y);
        assert(dx>=1.12 || dy>=.91);
        assert(dx>=.66 || dy>=1.42);
      }
      e.RemoveComponent<sim::components::WorldPoseCmd>(id);
    }
    for(auto a:ids)for(auto b:ids)if(a<b){
      auto pos=[&](auto id){return e.Component<sim::components::Pose>(id)->Data().Pos();};
      assert(pos(a).Distance(pos(b))>=.64999);
    }
    if(j==5)assert(std::abs(e.Component<sim::components::Pose>(ids[0])->Data().Pos().X()+9.85)<1e-5);
  }
  assert(turned);
  int n=0;std::ifstream(argv[2])>>n;assert(n==9);std::cout<<"9 poses + stop/resume OK\n";
}
