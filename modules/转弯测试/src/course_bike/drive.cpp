#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/common/Events.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/float64.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include "balance.hpp"
namespace gazebo {
class CourseDrive : public ModelPlugin {
  Balance controller;
  using Msg=std_msgs::msg::Float64;
  std::atomic<double> steer{0}, torque{0};
  physics::JointPtr fork,rear;
  gazebo_ros::Node::SharedPtr node;
  rclcpp::Subscription<Msg>::SharedPtr a,b;
  event::ConnectionPtr update;
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    fork=model->GetJoint("steer");
    rear=model->GetJoint("rear_axle");
    if (!fork || !rear) {gzerr<<"Missing bicycle joints"; return;}
    node=gazebo_ros::Node::Get(sdf);
    controller.start(model,node);
    a=node->create_subscription<Msg>("/bike/steer",1,[this](Msg::SharedPtr m){
      if(std::isfinite(m->data)) steer=std::clamp(m->data,-0.55,0.55);});
    b=node->create_subscription<Msg>("/bike/torque",1,[this](Msg::SharedPtr m){
      if(std::isfinite(m->data)) torque=std::clamp(m->data,-12.,12.);});
    update=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo&){
      controller.step(fork,rear,steer,torque);
      const double u=85*(steer.load()-fork->Position(0))-5*fork->GetVelocity(0);
      fork->SetForce(0,std::clamp(u,-16.,16.));
      rear->SetForce(0,torque.load());
    });
  }
  void Reset() override { steer=0; torque=0; controller.reset(); }
};
GZ_REGISTER_MODEL_PLUGIN(CourseDrive)
}
