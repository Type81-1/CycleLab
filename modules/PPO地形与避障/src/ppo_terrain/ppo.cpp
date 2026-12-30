#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <algorithm>
#include <fstream>
#include <cmath>
#include <cstdlib>
#include "avoid.hpp"
namespace gazebo {
class TerrainDrive : public ModelPlugin {
  Path path; Avoid avoid; double grade;
  using Msg=std_msgs::msg::Float64MultiArray;
  physics::JointPtr fork,rear;
  physics::LinkPtr frame;
  gazebo_ros::Node::SharedPtr node;
  rclcpp::Publisher<Msg>::SharedPtr pub;
  std::ofstream log;
  double w[8],push,disable,goal,command=0,torque=0;
  int tick=0;
  event::ConnectionPtr update;
public:
  void Load(physics::ModelPtr model,sdf::ElementPtr sdf) override {
    fork=model->GetJoint("steer");rear=model->GetJoint("rear_axle");
    frame=model->GetLink("frame");
    node=gazebo_ros::Node::Get(sdf);
    pub=node->create_publisher<Msg>("/bike/feedback",10);
    auto file=getenv("PPO_CONFIG");
    if(!file)throw std::runtime_error("No PPO_CONFIG");
    std::ifstream cfg(file);
    cfg>>goal>>push>>disable;
    for(auto& x:w) if(!(cfg>>x)||!std::isfinite(x))throw std::runtime_error("Invalid PPO actor");
    for(auto& x:avoid.turn)cfg>>x;
    cfg>>grade;
    for(auto& x:avoid.policy)cfg>>x;
    if(!cfg)throw std::runtime_error("Missing terrain weights");
    avoid.start(model);
    log.open(std::string(file)+".csv");
    log<<"t,x,y,z,roll,rate,yaw,v,ref,steer,command,torque,force,wheel,steer_rate,pitch,range,seen,obstacle,offset,target,ey,contacts,ground,residual,epsi\n";
    update=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo&){
      avoid.monitor();
      const double t=tick*.001,force=(tick>=5000&&tick<5150)?push:0.;
      if(force)frame->AddForce({0,force,0});
      if(tick%10==0){
        const auto pose=frame->WorldPose();
        const auto p=pose.Pos();
        double r=pose.Rot().Roll(),dr=frame->RelativeAngularVel().X(),yaw=pose.Rot().Yaw();
        double v=frame->RelativeLinearVel().X(),d=fork->Position(0),dd=fork->GetVelocity(0);
        double ref=std::min(goal,2.3*t);
        avoid.control(path,tick,p.X(),p.Y(),p.Z(),yaw);
        if(tick%20==0){
          command=std::clamp(w[0]*r+w[1]*dr+w[2]*d+w[3]*dd+w[4]*path.epsi+w[5]*path.ey+path.ff,-.53,.53);
          torque=std::clamp(w[6]*std::tanh(2*(ref-v))+w[7]*v+grade*std::sin(pose.Rot().Pitch()),-12.,12.);
          if(t>=disable)command=0;
          if(std::abs(r)>1){command=0;torque=0;}
        }
        Msg s;s.data={t,p.X(),p.Y(),p.Z(),r,dr,yaw,v,ref,d,command,torque,force,.3*rear->GetVelocity(0),dd};
        auto info=avoid.values(path,pose.Rot().Pitch());
        s.data.insert(s.data.end(),info.begin(),info.end());s.data.push_back(path.ff);s.data.push_back(path.epsi);
        for(size_t i=0;i<s.data.size();i++)log<<(i?",":"")<<s.data[i];
        log<<'\n'; if(tick%100==0)log.flush();
        pub->publish(s);
      }
      ++tick;
      fork->SetForce(0,std::clamp(85*(command-fork->Position(0))-5*fork->GetVelocity(0),-16.,16.));
      rear->SetForce(0,torque);
    });
  }
  void Reset() override {path=Path{};avoid.reset();tick=0;command=torque=0;}
};
GZ_REGISTER_MODEL_PLUGIN(TerrainDrive)
}
