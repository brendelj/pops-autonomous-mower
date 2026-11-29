// Host-only portable behavior checks: compile with g++ -std=c++17 -Itests/stubs
#include <cassert>
#include <iostream>
#include "../firmware/esp32/PopsNavigation.h"
#include "../firmware/esp32/PopsNavigationSafety.h"
#include "../firmware/esp32/PopsUwbPositioning.h"
int main(){
 using namespace PopsNav;using namespace PopsUWB;
 Pose p{0,0,0,0.1,100,true};Segment s{0,0,3,0,0.2};
 auto r=track(p,s,100);assert(r.valid&&!r.complete&&r.throttle>0);
 p.x=2.99;r=track(p,s,110);assert(r.valid&&r.complete);
 p.x=0;p.y=.5;r=track(p,s,110);assert(!r.valid);
 SafetySupervisor sup;SafetyInput i{100,100,true,true,false,false,false,false,false,0,0};
 assert(sup.update(i)==SafetyState::Tracking);i.now=700;
 assert(sup.update(i)==SafetyState::AllStop);assert(sup.reason==StopReason::FeedbackLost);
 Anchor a[N]={};Range ranges[N]={};a[0].x=0;a[0].y=0;a[1].x=10;a[1].y=0;a[2].x=0;a[2].y=10;a[3].x=10;a[3].y=10;
 for(int j=0;j<4;j++){ranges[j].valid=true;ranges[j].timeMs=100;ranges[j].meters=hypot(4-a[j].x,3-a[j].y);}
 auto fix=solve(a,ranges,0,100,250);assert(fix.valid&&fix.used==4&&fabs(fix.x-4)<.01&&fabs(fix.y-3)<.01);
 std::cout<<"navigation/safety/UWB host checks passed\n";
}
