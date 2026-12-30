#pragma once
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/RayShape.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Contact.hh>
#include <cmath>
#include <fstream>
#include <algorithm>
#include <vector>
#include <set>
struct Point{double x,y,h=0,s=0,k=0,ff=0;};
struct Plan{int index;double offset;};
struct Route{
 std::vector<Point> base,p;
 std::vector<Plan> plans;
 std::set<std::string> seen;
 double w[4];
 bool ppo;
 int near(double x,double y,int i,int width,const std::vector<Point>& pts){
  int best=i;double d=1e10;
  for(int j=std::max(0,i-width);j<=std::min(int(pts.size())-2,i+width);j++){
   double a=pts[j].x-x,b=pts[j].y-y;
   if(a*a+b*b<d){d=a*a+b*b;best=j;}
  }return best;
 }
 Point project(double x,double y,int& i){
  i=near(x,y,i,12,p);auto a=p[i];
  double ds=(x-a.x)*cos(a.h)+(y-a.y)*sin(a.h);
  a.x+=ds*cos(a.h);a.y+=ds*sin(a.h);a.h+=a.k*ds;a.s+=ds;return a;
 }
 void rebuild(){
  p=base;int n=p.size();
  for(auto q:plans)for(int j=std::max(0,q.index-250);j<std::min(n,q.index+251);j++){
   double u=std::abs(j-q.index)/250.,z=q.offset*(1-u*u*u*(10+u*(-15+6*u)));
   p[j].x-=z*sin(base[j].h);p[j].y+=z*cos(base[j].h);
  }
  for(int j=1;j<n;j++){
   auto &a=p[j];a.s=p[j-1].s+hypot(a.x-p[j-1].x,a.y-p[j-1].y);
   if(j<n-1)a.h=atan2(p[j+1].y-p[j-1].y,p[j+1].x-p[j-1].x);
  }
  for(int j=1;j<n-1;j++)p[j].k=remainder(p[j+1].h-p[j-1].h,2*M_PI)/(p[j+1].s-p[j-1].s);
  std::vector<double> z(n);
  for(int j=0;j<n;j++){
   double sum=0;
   for(int k=std::max(0,j-60);k<std::min(n,j+61);k+=3){
    double v=(p[k].s-p[j].s)/(ppo?.85:.9),a=exp(-.5*v*v);
    z[j]+=p[k].k*a;sum+=a;
   }z[j]/=sum;
  }
  for(int j=0;j<n;j++){
   double a=z[j],b=z[std::min(j+12,n-1)],c=z[std::min(j+24,n-1)];
   p[j].ff=ppo?5*w[0]*b+12*w[1]*(c-a)+25*w[2]*(c+a-2*b)+50*w[3]*b*b*b:-(13.22-10*b*b)*b;
  }
 }
 void load(std::ifstream& cfg,bool policy){
  if(!base.empty())return;
  ppo=policy;for(auto& a:w)cfg>>a;
  Point a;while(cfg>>a.x>>a.y>>a.h)base.push_back(a);
  if(base.size()<3000)throw std::runtime_error("route missing");
  rebuild();
 }
 void scan(gazebo::physics::RayShapePtr ray,int index,double x,double y,double h){
  double best=20,angle=0;std::string name;
  for(int j=-90;j<=90;j++){
   double u=h+j*.01,a=cos(u),b=sin(u);
   ray->SetPoints({x+.9*a,y+.9*b,.7},{x+20*a,y+20*b,.7});
   double d=0;std::string object;ray->GetIntersection(d,object);
   if(object.find("block_")==std::string::npos||seen.count(object)||d+.9>=best)continue;
   best=d+.9;angle=u;name=object;
  }
  if(name.empty())return;
  double cx=x+(best+.55)*cos(angle),cy=y+(best+.55)*sin(angle);
  int j=near(cx,cy,index,520,base);auto a=base[j];
  double off=(cy-a.y)*cos(a.h)-(cx-a.x)*sin(a.h);
  if(j-index<270||std::abs(off)>1.25)return;
  seen.insert(name);plans.push_back({j,off>=0?-1.85:1.85});rebuild();
 }
};
