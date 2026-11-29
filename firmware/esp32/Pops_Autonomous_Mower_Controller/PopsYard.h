#pragma once
#include <math.h>
#include <stddef.h>
namespace PopsMission {
struct Point { double x,y; };
inline double distance(Point a,Point b){return hypot(a.x-b.x,a.y-b.y);}
inline double edgeDistance(Point p,Point a,Point b){
 double x=b.x-a.x,y=b.y-a.y,d=x*x+y*y;
 double t=d>0?fmax(0.,fmin(1.,((p.x-a.x)*x+(p.y-a.y)*y)/d)):0;
 return distance(p,{a.x+t*x,a.y+t*y});
}
struct Yard {
 Point vertices[128]; size_t count=0; double margin=0;
 bool contains(Point p) const {
  if(count<3||!isfinite(p.x)||!isfinite(p.y)||!isfinite(margin)||margin<=0)return false;
  bool inside=false;
  for(size_t i=0,j=count-1;i<count;j=i++){
   Point a=vertices[j],b=vertices[i];
   if(edgeDistance(p,a,b)<=margin)return false;
   if((a.y>p.y)!=(b.y>p.y)&&p.x<(b.x-a.x)*(p.y-a.y)/(b.y-a.y)+a.x)inside=!inside;
  }
  return inside;
 }
 bool corridor(Point a,Point b) const {
  double d=distance(a,b);if(!isfinite(d)||d>1000)return false;
  // Conservative sampling: extra half-step margin covers between samples.
  Yard expanded=*this;expanded.margin+=.025;
  size_t n=size_t(ceil(d/.05));if(!n)n=1;
  for(size_t i=0;i<=n;i++){double t=double(i)/n;if(!expanded.contains({a.x+t*(b.x-a.x),a.y+t*(b.y-a.y)}))return false;}
  return true;
 }
};
}
