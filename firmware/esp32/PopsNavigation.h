#pragma once
#include <math.h>
#include <stdint.h>
namespace PopsNav {
struct Pose { double x,y,heading,speed; uint32_t stamp; bool valid; };
struct Segment { double ax,ay,bx,by,speed; };
struct Output { double throttle,steering,crossTrack,remaining; bool valid,complete; };
inline double clamp(double v,double lo,double hi){return v<lo?lo:v>hi?hi:v;}
inline Output track(const Pose& p,const Segment& s,uint32_t now) {
 Output o={0,0,0,0,false,false};
 if(!p.valid || uint32_t(now-p.stamp)>500 ||
 !isfinite(p.x)||!isfinite(p.y)||!isfinite(p.heading)||!isfinite(p.speed)||
 !isfinite(s.ax)||!isfinite(s.ay)||!isfinite(s.bx)||!isfinite(s.by)||!isfinite(s.speed)||s.speed<=0)return o;
 double dx=s.bx-s.ax,dy=s.by-s.ay,L=hypot(dx,dy);
 if(L<0.01)return o;
 double ux=dx/L,uy=dy/L;
 double along=(p.x-s.ax)*ux+(p.y-s.ay)*uy;
 o.crossTrack=-(p.x-s.ax)*uy+(p.y-s.ay)*ux;
 o.remaining=hypot(s.bx-p.x,s.by-p.y);
 if(fabs(o.crossTrack)>0.40)return o;
 o.valid=true;
 if(o.remaining<=0.10){o.complete=true;return o;}
 double target=clamp(along+0.5,0,L);
 double desired=atan2(s.ay+target*uy-p.y,s.ax+target*ux-p.x);
 double error=remainder(desired-p.heading,6.283185307179586);
 // Heading is CCW from +X; positive cart steering turns right.
 o.steering=clamp(-error,-1,1);
 double speed=fmin(s.speed,o.remaining);
 if(fabs(o.crossTrack)>0.15)speed*=0.5;
 if(fabs(error)>0.5)speed=0;
 o.throttle=clamp(speed+0.8*(speed-p.speed),0,0.5);
 if(speed==0)o.throttle=0;
 return o;
}
}
