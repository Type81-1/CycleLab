#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <array>
#include <fstream>
#include <algorithm>
#include <cmath>
namespace gazebo {
class Fleet : public ModelPlugin {
 using Msg=std_msgs::msg::Float64MultiArray;
 using Row=std::array<double,7>;
 std::vector<Row> gains;
 double w[8],cmd=0,tau=0,I=0,prev=0,acc=0,ref=0,base,force;
 int id,tick=0;
 bool ppo;
 physics::ModelPtr m;
 physics::LinkPtr frame,lead;
 physics::JointPtr fork,rear;
 gazebo_ros::Node::SharedPtr node;
 rclcpp::Publisher<Msg>::SharedPtr pub;
 std::ofstream log;
 event::ConnectionPtr connection;
 static double ramp(double t){double u=std::clamp(t,0.,1.);return u*u*u*(10+u*(-15+6*u));}
 static double spread(double t){return ramp((t-5)/6)-ramp((t-23)/6);}
 public:
 void Load(physics::ModelPtr model,sdf::ElementPtr sdf) override{
  m=model; id=sdf->Get<int>("index");
  frame=m->GetLink("frame");fork=m->GetJoint("steer");rear=m->GetJoint("rear_axle");
  node=gazebo_ros::Node::Get(sdf);
  pub=node->create_publisher<Msg>("/fleet/"+m->GetName()+"/state",10);
  std::string path=getenv("FLEET");
  std::ifstream cfg(path);
  cfg>>ppo>>base>>force;
  for(auto &a:w)cfg>>a;
  Row r;while(cfg>>r[0]>>r[1]>>r[2]>>r[3]>>r[4]>>r[5]>>r[6])gains.push_back(r);
  if(gains.empty())throw std::runtime_error("invalid fleet gains");
  log.open(path+std::to_string(id)+".csv");
  log<<"t,x,y,v,roll,yaw,ref,dx,dy,ex,ey,force,command,torque\n";
  connection=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo&){step();});
 }
 void step(){
  if(!lead)lead=m->GetWorld()->ModelByName("leader")->GetLink("frame");
  double t=tick*.001,F=(id==1&&tick>=14000&&tick<14150)?force:0;
  if(F)frame->AddForce({0,F,0});
  if(tick%5==0){
   auto pose=frame->WorldPose();auto p=pose.Pos(),l=lead->WorldPose().Pos();
   double r=pose.Rot().Roll(),dr=frame->RelativeAngularVel().X(),yaw=pose.Rot().Yaw();
   double v=frame->RelativeLinearVel().X(),d=fork->Position(0),dd=fork->GetVelocity(0);
   // Split sideways before closing the rear gap. Reverse the order on return.
   double shift=ramp((t-8)/5)-ramp((t-20)/5);
   double dx=id==2?-6+3*shift:-3*id,side=id==1?1.6:id==2?-1.6:0;
   double dy=side*spread(t);
   double ex=p.X()-l.X()-dx,ey=id?p.Y()-l.Y()-dy:p.Y();
   if(tick%(ppo?20:5)==0){
    ref=std::min(2.3*t,base+.6*(ramp((t-11)/2)-ramp((t-15)/2)));
    if(id&&t>2.3){
     double feed=id==2?3*(ramp((t+.01-8)/5)-ramp((t-.01-8)/5)-ramp((t+.01-20)/5)+ramp((t-.01-20)/5))/.02:0;
     ref=std::clamp(lead->WorldLinearVel().X()+feed-1.1*ex,2.1,6.);
    }
    double vy=side*(spread(t+.65+.01)-spread(t+.65-.01))/.02;
    double h=yaw-atan2(vy,std::max(2.,v)),e=ref-v;
    if(ppo){
     cmd=w[0]*r+w[1]*dr+w[2]*d+w[3]*dd+w[4]*h+w[5]*ey;
     tau=w[6]*tanh(2*e)+w[7]*v;
    }else{
     const Row* best=&gains.front();
     for(auto& a:gains)if(fabs(a[0]-v)<fabs((*best)[0]-v))best=&a;
     auto& k=*best;
     cmd=-(k[1]*r+k[2]*dr+k[3]*d+k[4]*dd+k[5]*h+k[6]*ey);
     acc+=.12*((v-prev)/.005-acc);prev=v;
     tau=32*e+1.2*I-.2*acc;
     if((tau-std::clamp(tau,-12.,12.))*e<=0)I=std::clamp(I+.005*e,-2.,2.);
    }
    cmd=std::clamp(cmd,-.53,.53);tau=std::clamp(tau,-12.,12.);
   }
   if(tick%10==0){
    Msg a;a.data={t,p.X(),p.Y(),v,r,yaw,ref,dx,dy,ex,ey,F,cmd,tau};
    for(size_t j=0;j<a.data.size();j++)log<<(j?",":"")<<a.data[j];
    log<<'\n';if(tick%100==0)log.flush();pub->publish(a);
   }
  }
  fork->SetForce(0,std::clamp(85*(cmd-fork->Position(0))-5*fork->GetVelocity(0),-16.,16.));
  rear->SetForce(0,tau);++tick;
 }
};
GZ_REGISTER_MODEL_PLUGIN(Fleet)
}
