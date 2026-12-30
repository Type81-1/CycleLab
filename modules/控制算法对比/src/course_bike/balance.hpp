#pragma once
#include "path.hpp"
#include <gazebo/physics/Link.hh>
#include <fstream>
#include <array>
#include <vector>
#include <cstdlib>
#include <std_msgs/msg/float64_multi_array.hpp>

// Simulation feedback sampled at 200 Hz. No pose or velocity overrides.
#include "avoid.hpp"
class Balance {
  Avoid avoid;
  Path path;
  using State=std_msgs::msg::Float64MultiArray;
  rclcpp::Publisher<State>::SharedPtr pub;
  gazebo::physics::LinkPtr frame;
  std::ofstream log;
  using Row=std::array<double,7>;
  std::vector<Row> gains;
  double integral=0,filtered=0,prev=0,cmd=0,drive=0;
  double goal,push,duration,kp,ki,kd;
  int enabled=0; // 2 disables steering feedback at the start of the push
  int ticks=0;
public:
  void start(gazebo::physics::ModelPtr m,gazebo_ros::Node::SharedPtr node){
    const char* config=getenv("BIKE_SETTINGS");
    if(!config) return;
    std::ifstream f(config);
    if(!(f>>goal>>push>>duration>>kp>>ki>>kd>>enabled)) throw std::runtime_error("Invalid settings");
    Row row;
    while(f>>row[0]>>row[1]>>row[2]>>row[3]>>row[4]>>row[5]>>row[6]) gains.push_back(row);
    if(gains.empty()) throw std::runtime_error("Missing gains");
    avoid.start(m);
    path.load();
    frame=m->GetLink("frame");
    pub=node->create_publisher<State>("/bike/feedback",10);
    log.open(std::string(config)+".csv");
    log<<"t,x,y,z,roll,rate,yaw,v,ref,steer,command,torque,force,wheel";
    if(path.active()) log<<",s,rx,ry,heading,kappa,ey,epsi,ff";
    if(avoid.on) log<<",pitch,range,seen,obstacle,offset,target,ey,contacts,ground";
    log<<"\n";
  }
  void reset(){avoid.reset();path.reset();ticks=0; integral=filtered=prev=cmd=drive=0;}
  void step(gazebo::physics::JointPtr fork,gazebo::physics::JointPtr rear,
      std::atomic<double>& steer,std::atomic<double>& torque){
    if(!frame) return;
    avoid.monitor();
    const double t=ticks*.001;
    const double force=(ticks>=5000 && ticks<5150)?push:0.;
    if(force) frame->AddForce({0,force,0});
    if(ticks++%5==0){
      const auto pose=frame->WorldPose();
      const auto xyz=pose.Pos();
      const double phi=pose.Rot().Roll(),omega=frame->RelativeAngularVel().X();
      const double v=frame->RelativeLinearVel().X(),psi=pose.Rot().Yaw();
      const double delta=fork->Position(0),rate=fork->GetVelocity(0);
      const double ref=std::min(goal,t*2.3);
      const double e=ref-v;
      filtered+=.12*((v-prev)/.005-filtered);
      prev=v;
      const double raw=(avoid.on?-39.44*std::sin(pose.Rot().Pitch()):0)+kp*e+ki*integral-kd*filtered;
      drive=std::clamp(raw,-12.,12.);
      if((raw-drive)*e<=0) integral=std::clamp(integral+.005*e,-2.,2.);
      const Row* best=&gains.front();
      for(const auto& r:gains) if(std::abs(r[0]-v)<std::abs((*best)[0]-v)) best=&r;
      const auto& k=*best;
      path.update(xyz.X(),xyz.Y(),psi);
      if(avoid.on) avoid.control(path,ticks-1,xyz.X(),xyz.Y(),xyz.Z(),psi);
      const double u=path.ff-(k[1]*phi+k[2]*omega+k[3]*delta+k[4]*rate+k[5]*path.epsi+k[6]*path.ey);
      cmd=(enabled==1 || (enabled==2 && t<5.))?std::clamp(u,-.53,.53):0;
      if(std::abs(phi)>1.0 || t>duration) {cmd=0; drive=0;}
      if((ticks-1)%10==0){
        State s;
        s.data={t,xyz.X(),xyz.Y(),xyz.Z(),phi,omega,psi,v,ref,delta,cmd,drive,force,.3*rear->GetVelocity(0)};
        if(path.active()) s.data.insert(s.data.end(),{path.s,path.x,path.y,path.heading,path.curve,path.ey,path.epsi,path.ff});
        if(avoid.on){auto more=avoid.values(path,pose.Rot().Pitch());s.data.insert(s.data.end(),more.begin(),more.end());}
        for(size_t i=0;i<s.data.size();i++) log<<(i?",":"")<<s.data[i];
        log<<'\n';
        if((ticks-1)%100==0) log.flush();
        pub->publish(s);
      }
    }
    steer=cmd; torque=drive;
  }
};
