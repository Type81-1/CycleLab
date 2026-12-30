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
#include "route.hpp"
namespace gazebo {
static Route route;
class Convoy : public ModelPlugin {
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
 int idx=200,front=200,hits=0,other=0,ground=0;
 physics::RayShapePtr ray;
 physics::ContactManager* contacts;
 public:
 void Load(physics::ModelPtr model,sdf::ElementPtr sdf) override{
  m=model; id=sdf->Get<int>("index");
  idx=200-60*id;
  auto phy=m->GetWorld()->Physics();
  contacts=phy->GetContactManager();contacts->SetNeverDropContacts(true);
  if(!id)ray=boost::dynamic_pointer_cast<physics::RayShape>(phy->CreateShape("ray",physics::CollisionPtr()));
  frame=m->GetLink("frame");fork=m->GetJoint("steer");rear=m->GetJoint("rear_axle");
  node=gazebo_ros::Node::Get(sdf);
  pub=node->create_publisher<Msg>("/convoy/"+m->GetName()+"/state",10);
  std::string path=getenv("CONVOY");
  std::ifstream cfg(path);
  cfg>>ppo>>base>>force;
  for(auto &a:w)cfg>>a;
  Row row; int count;cfg>>count; Row r;while(count-->0 && cfg>>r[0]>>r[1]>>r[2]>>r[3]>>r[4]>>r[5]>>r[6])gains.push_back(r);
  if(gains.empty())throw std::runtime_error("invalid fleet gains");
  route.load(cfg,ppo);log.precision(10);log.open(path+std::to_string(id)+".csv");
  log<<"t,x,y,v,roll,yaw,ref,s,leader_s,ex,ey,heading_error,command,torque,seen,offset,hits,other,ground,idx,rx,ry\n";
  connection=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo&){step();});
 }
 void step(){
  if(!lead)lead=m->GetWorld()->ModelByName("leader")->GetLink("frame");
  double t=tick*.001;
  for(unsigned j=0;j<contacts->GetContactCount();j++){
   auto c=contacts->GetContact(j);
   auto a=c->collision1->GetModel(),b=c->collision2->GetModel();
   if(a!=m&&b!=m)continue;
   auto n=(a==m?b:a)->GetName();
   if(n.find("block_")==0)hits++;
   else if(n=="ground_plane")ground++;
   else if(n!=m->GetName())other++;
  }
  if(tick%5==0){
   auto pose=frame->WorldPose();auto p=pose.Pos(),l=lead->WorldPose().Pos();
   double r=pose.Rot().Roll(),dr=frame->RelativeAngularVel().X(),yaw=pose.Rot().Yaw();
   double v=frame->RelativeLinearVel().X(),d=fork->Position(0),dd=fork->GetVelocity(0);
   if(!id&&tick%50==0)route.scan(ray,idx,p.X(),p.Y(),yaw);
   auto q=route.project(p.X(),p.Y(),idx),leader=route.project(l.X(),l.Y(),front);
   double ex=q.s-leader.s+3*id,ey=(p.Y()-q.y)*cos(q.h)-(p.X()-q.x)*sin(q.h);
   double h=remainder(yaw-q.h,2*M_PI);
   if(tick%(ppo?20:5)==0){
    ref=std::min(2.3*t,base);
    if(id&&t>2.2)ref=std::clamp(lead->WorldLinearVel().X()*cos(leader.h)+lead->WorldLinearVel().Y()*sin(leader.h)-1.1*ex,2.5,5.5);
    double e=ref-v;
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
    cmd=std::clamp(cmd+q.ff,-.53,.53);tau=std::clamp(tau,-12.,12.);
   }
   if(tick%10==0){
    Msg a;a.data={t,p.X(),p.Y(),v,r,yaw,ref,q.s,leader.s,ex,ey,h,cmd,tau,double(route.plans.size()),route.plans.empty()?0:route.plans.back().offset,double(hits),double(other),double(ground),double(idx),q.x,q.y};
    for(size_t j=0;j<a.data.size();j++)log<<(j?",":"")<<a.data[j];
    log<<'\n';if(tick%100==0)log.flush();pub->publish(a);
   }
  }
  fork->SetForce(0,std::clamp(85*(cmd-fork->Position(0))-5*fork->GetVelocity(0),-16.,16.));
  rear->SetForce(0,tau);++tick;
 }
};
GZ_REGISTER_MODEL_PLUGIN(Convoy)
}
