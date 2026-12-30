#pragma once
#include <cmath>
#include <vector>
#include <fstream>
#include <algorithm>
#include <cstdlib>

// Ordered samples at 2 cm spacing. Search locally to preserve the branch at crossings.
class Path {
  struct Point {double x,y,heading,curve,preview;};
  std::vector<Point> points;
  int index=0;
public:
  double s=0,x=0,y=0,heading=0,ey=0,epsi=0,curve=0,ff=0;
  void load(){
    auto name=std::getenv("BIKE_PATH");
    if(!name) return;
    std::ifstream file(name);
    Point p;
    while(file>>p.x>>p.y>>p.heading>>p.curve>>p.preview) points.push_back(p);
    if(points.size()<2) throw std::runtime_error("Missing route samples");
  }
  bool active()const{return !points.empty();}
  void reset(){index=0;}
  void update(double px,double py,double yaw){
    if(!active()){ey=py;epsi=yaw;return;}
    double best=1e100;
    int last=std::min(index+12,int(points.size())-2);
    for(int i=std::max(0,index-3);i<=last;i++){
      auto& a=points[i];auto& b=points[i+1];
      double dx=b.x-a.x,dy=b.y-a.y;
      double f=std::clamp(((px-a.x)*dx+(py-a.y)*dy)/(dx*dx+dy*dy),0.,1.);
      double rx=a.x+f*dx,ry=a.y+f*dy;
      double d=(px-rx)*(px-rx)+(py-ry)*(py-ry);
      if(d>=best) continue;
      best=d;index=i;s=.02*(i+f);x=rx;y=ry;
      heading=a.heading+f*(b.heading-a.heading);
      curve=a.curve+f*(b.curve-a.curve);
      ff=a.preview+f*(b.preview-a.preview);
    }
    ey=(py-y)*std::cos(heading)-(px-x)*std::sin(heading);
    epsi=std::remainder(yaw-heading,2*M_PI);
  }
};
