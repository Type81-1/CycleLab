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
struct Packet{int sent;double s,v;};
static std::vector<Packet> channel;
class Swarm : public ModelPlugin {
 using Msg=std_msgs::msg::Float64MultiArray;
 using Row=std::array<double,7>;
 std::vector<Row> gains;
 double w[8],cmd=0,tau=0,I=0,prev=0,acc=0,ref=0,base,compensate;
 int id,tick=0;
 bool ppo;
 std::vector<int> latest;
 std::array<double,7> theta{};
 double correction=0,accel=0;
 int previous=-1;
 double policy(double ex,double dv,double a,double lag,double vel){
  double sum=0;
  std::array<double,7> obs{ex*5,dv*2,a,lag*a,(vel-3.375)*a,lag*ex*5,(vel-3.375)};
  for(int j=0;j<7;j++)sum+=theta[j]*std::clamp(obs[j],-3.,3.);
  return .65*std::tanh(sum);
 }
 physics::ModelPtr m;
 physics::LinkPtr frame;
 physics::JointPtr fork,rear;
 gazebo_ros::Node::SharedPtr node;
 rclcpp::Publisher<Msg>::SharedPtr pub;
 std::ofstream log;
 event::ConnectionPtr connection;
 int idx=200,hits=0,other=0,ground=0;
 Route route;
 int delay=0,cursor=-1,age=-1,avoid=0,mask=0;
 double side=0,until=-1,goal=4,estimate=0,speed=0;
 physics::ModelPtr obstacle[2];
 double ox[2]={},oy[2]={},lastX[2]={},lastY[2]={};
 // Perception: two successive positions inside sensor range. No crossing schedule in planner.
 void observe(double t,double x,double y,double station){
  for(int j=0;j<2;j++){
   if(!obstacle[j])obstacle[j]=m->GetWorld()->ModelByName("block_"+std::to_string(j));
   if(!obstacle[j])continue;
   auto p=obstacle[j]->WorldPose().Pos();
   ox[j]=p.X();oy[j]=p.Y();
   if(tick%50)continue;
   double vx=(p.X()-lastX[j])*20,vy=(p.Y()-lastY[j])*20;
   double old=hypot(lastX[j]-x,lastY[j]-y);
   lastX[j]=p.X();lastY[j]=p.Y();
   if(tick<50||old>27||hypot(p.X()-x,p.Y()-y)>27||mask&(1<<j))continue;
   double best=1000,cross=0,dist=0;
   for(int k=idx;k<std::min(idx+560,(int)route.p.size());k+=2){
    auto a=route.p[k];double dx=a.x-p.X(),dy=a.y-p.Y();
    double dt=(dx*vx+dy*vy)/std::max(.001,vx*vx+vy*vy);
    double miss=hypot(dx-vx*dt,dy-vy*dt);
    if(miss<best){best=miss;cross=dt;dist=a.s-station;}
   }
   if(best<.2 && cross>0 && cross<10 && cross>dist/base-1.9 && cross<(dist+3)/base+1.9){
    mask|=1<<j;until=std::max(until,t+cross+2.0);
   }
  }
  avoid=t<until;
 }
 physics::ContactManager* contacts;
 public:
 void Load(physics::ModelPtr model,sdf::ElementPtr sdf) override{
  m=model; id=sdf->Get<int>("index");
  idx=id?140:200;side=id==1?1.6:id==2?-1.6:0;
  auto phy=m->GetWorld()->Physics();
  contacts=phy->GetContactManager();contacts->SetNeverDropContacts(true);
  frame=m->GetLink("frame");fork=m->GetJoint("steer");rear=m->GetJoint("rear_axle");
  node=gazebo_ros::Node::Get(sdf);
  pub=node->create_publisher<Msg>("/swarm/"+m->GetName()+"/state",10);
  std::string path=getenv("SWARM");
  std::ifstream cfg(path);
  cfg>>ppo>>base>>delay>>compensate;
  for(auto &a:w)cfg>>a;
  if(id){
   std::ifstream net(path+std::to_string(id)+".net");
   int k;while(net>>k)latest.push_back(k);
   if(latest.size()!=7201)throw std::runtime_error("invalid network trace");
   if(compensate==2){
    std::ifstream actor(path+"actor");
    for(auto& val:theta)if(!(actor>>val))throw std::runtime_error("actor");
   }
  }
  Row row; int count;cfg>>count; Row r;while(count-->0 && cfg>>r[0]>>r[1]>>r[2]>>r[3]>>r[4]>>r[5]>>r[6])gains.push_back(r);
  if(gains.empty())throw std::runtime_error("invalid fleet gains");
  route.load(cfg,ppo);
  for(auto& a:route.base){a.x-=side*sin(a.h);a.y+=side*cos(a.h);}
  route.rebuild();log.precision(10);log.open(path+std::to_string(id)+".csv");
  log<<"t,x,y,v,roll,yaw,ref,s,estimate,ex,ey,heading_error,command,torque,age_ms,mask,hits,other,ground,idx,rx,ry,avoid,x0,y0,x1,y1,speed_msg,action,seq,accel,ratio\n";
  connection=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo&){step();});
 }
 void step(){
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
  if(!id && tick%20==1){
   auto pose=frame->WorldPose().Pos();auto q=route.project(pose.X(),pose.Y(),idx);
   auto v=frame->WorldLinearVel();
   channel.push_back({tick,q.s,v.X()*cos(q.h)+v.Y()*sin(q.h)});
  }
  if(tick%5==0){
   auto pose=frame->WorldPose();auto p=pose.Pos();
   double r=pose.Rot().Roll(),dr=frame->RelativeAngularVel().X(),yaw=pose.Rot().Yaw();
   double v=frame->RelativeLinearVel().X(),d=fork->Position(0),dd=fork->GetVelocity(0);
   auto q=route.project(p.X(),p.Y(),idx);
   double ratio=(route.p[idx+1].s-route.p[idx-1].s)/.1;
   double station=.05*idx+(q.s-route.p[idx].s)/ratio;
   if(!id){
    observe(t,p.X(),p.Y(),station);
    goal+=std::clamp((avoid?2.75:base)-goal,-.006,.006);
    estimate=station;
   }else{
    // Delivery schedule contains only the freshest arrived sequence number.
    int n=std::min(tick/5,7200);
    cursor=latest[n];previous=latest[std::max(0,n-20)];
    if(cursor>=int(channel.size()))throw std::runtime_error("noncausal message");
    if(cursor>=0){
     auto msg=channel[cursor];age=tick-msg.sent;speed=msg.v;
     double lag=age*.001;
     double acceleration=previous>=0&&previous<cursor?
      std::clamp((speed-channel[previous].v)/(0.02*(cursor-previous)),-1.2,1.2):0;
     accel=acceleration;
     // Limit extrapolation during outages. Coast on the last reliable velocity.
     double horizon=std::min(lag,.45);
     estimate=msg.s+(compensate?speed*lag+.5*horizon*horizon*acceleration:0);
     if(compensate)speed=std::clamp(speed+horizon*acceleration,0.,4.05);
    }
   }
   double ex=station-estimate+(id?3:0),ey=(p.Y()-q.y)*cos(q.h)-(p.X()-q.x)*sin(q.h);
   double h=remainder(yaw-q.h,2*M_PI);
   if(tick%(ppo?20:5)==0){
    ref=std::min(2.3*t,goal);
    if(id&&cursor>=0&&t>2.4){
     if(compensate==2)correction=policy(ex,v/ratio-speed,accel,age*.001,speed);
     ref=std::clamp(ratio*(speed-1.4*ex+correction),2.25,5.5);
    }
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
    cmd=std::clamp(cmd+q.ff*std::clamp(v*v/16.,.28,1.45),-.53,.53);tau=std::clamp(tau,-12.,12.);
   }
   if(tick%10==0){
    Msg a;a.data={t,p.X(),p.Y(),v,r,yaw,ref,station,estimate,ex,ey,h,cmd,tau,double(age),double(mask),double(hits),double(other),double(ground),double(idx),q.x,q.y,double(avoid),ox[0],oy[0],ox[1],oy[1],speed,correction,double(cursor),accel,ratio};
    for(size_t j=0;j<a.data.size();j++)log<<(j?",":"")<<a.data[j];
    log<<'\n';if(tick%100==0)log.flush();pub->publish(a);
   }
  }
  fork->SetForce(0,std::clamp(85*(cmd-fork->Position(0))-5*fork->GetVelocity(0),-16.,16.));
  rear->SetForce(0,tau);++tick;
 }
};
GZ_REGISTER_MODEL_PLUGIN(Swarm)
}