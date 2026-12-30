#pragma once
#include <gazebo/physics/World.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/RayShape.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Contact.hh>
#include <limits>
#include "path.hpp"

// Stabilized simulated range fan. The road points along world +X.
class Avoid {
  gazebo::physics::RayShapePtr ray;
  gazebo::physics::ContactManager* contacts=nullptr;
  struct Detour { double x,offset; };
  std::vector<Detour> plans;
  double span=12,margin=1.55;
  double line(double x)const{
    double y=0;
    for(auto p:plans){
      double t=std::abs(x-p.x)/span;
      if(t<1) y+=p.offset*(1-t*t*t*(10+t*(-15+6*t)));
    }
    return y;
  }
  double curvature(double x)const{
    double a=line(x-.1),b=line(x),c=line(x+.1);
    return (a-2*b+c)/(.01*std::pow(1+std::pow((c-a)/.2,2),1.5));
  }
  void scan(double x,double y,double z){
    double near=100,left=-100,right=100;
    const double start=x+.85;
    for(int i=-65;i<=65;++i){
      const double slope=i*.005;
      ray->SetPoints({start,y,z+.65},{start+16,y+16*slope,z+.65});
      double distance=0;
      std::string hit;
      ray->GetIntersection(distance,hit);
      if(hit.empty())continue;
      const double dx=distance/std::hypot(1.,slope);
      if(dx<.05 || dx>15.95)continue;
      if(dx<near-.2){near=dx;left=-100;right=100;}
      if(std::abs(dx-near)<.2){
        left=std::max(left,y+dx*slope);
        right=std::min(right,y+dx*slope);
      }
    }
    range=near==100?-1:near;
    if(near>15.9 || left<-.6 || right>.6 || left-right<.25)return;
    double center=start+near+.6;
    if(!plans.empty() && center<plans.back().x+4)return;
    double side=(left+right>=0)?-1:1;
    plans.push_back({center,side*std::max(margin,.95+(side>0?left:-right))});
  }
public:
  bool on=false,steerAround=true;
  double range=-1,hits=0,road=0;
  void start(gazebo::physics::ModelPtr m){
    if(!std::getenv("BIKE_TERRAIN"))return;
    auto physics=m->GetWorld()->Physics();
    ray=boost::dynamic_pointer_cast<gazebo::physics::RayShape>(physics->CreateShape("ray",gazebo::physics::CollisionPtr()));
    if(!ray)throw std::runtime_error("Ray sensor not available");
    contacts=physics->GetContactManager();
    contacts->SetNeverDropContacts(true);
    steerAround=!std::getenv("BIKE_NO_AVOID");
    on=true;
  }
  void reset(){plans.clear();range=-1;road=hits=0;}
  void monitor(){
    if(!on)return;
    for(unsigned i=0;i<contacts->GetContactCount();++i){
      auto c=contacts->GetContact(i);
      auto a=c->collision1->GetScopedName(),b=c->collision2->GetScopedName();
      if(a.find("bicycle")==std::string::npos && b.find("bicycle")==std::string::npos)continue;
      if(a.find("block_")!=std::string::npos || b.find("block_")!=std::string::npos)hits++;
      if(a.find("road")!=std::string::npos || b.find("road")!=std::string::npos)road++;
    }
  }
  void control(Path& p,int tick,double x,double y,double z,double yaw){
    if(tick%50==0)scan(x,y,z);
    if(!steerAround)return;
    p.x=x;p.y=line(x);p.heading=std::atan((line(x+.02)-line(x-.02))/.04);
    p.ey=(y-p.y)*std::cos(p.heading);p.epsi=std::remainder(yaw-p.heading,2*M_PI);
    p.curve=curvature(x);
    double k=0,w=0;
    for(int j=-12;j<=12;j++){
      double weight=std::exp(-.5*std::pow(j*.25/.9,2));
      k+=weight*curvature(x+.6+j*.25);w+=weight;
    }
    k/=w;p.ff=-(13.22-10*k*k)*k;
  }
  std::vector<double> values(Path& p,double pitch){
    return {pitch,range,double(plans.size()),plans.empty()?0:plans.back().x,plans.empty()?0:plans.back().offset,p.y,p.ey,hits,road};
  }
};
