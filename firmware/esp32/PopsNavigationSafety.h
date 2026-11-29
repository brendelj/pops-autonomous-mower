#pragma once
#include <stdint.h>
#include <math.h>
namespace PopsNav {
enum class SafetyState { Inhibited, Tracking, ObstacleHold, Slip, AllStop };
enum class StopReason { None, FeedbackLost, Runaway, RecoveryTimeout, UnsafeDeviation };
struct SafetyInput {
 uint32_t now, stamp;
 bool valid, armed, obstacle, unsafeDeviation;
 // Derived from fresh independent pose observations and previous applied command.
 bool contradictsCommand, correctionRequired, meaningfulProgress;
 double groundSpeed, yawRate;
};
struct SafetySupervisor {
 SafetyState state=SafetyState::Inhibited;
 StopReason reason=StopReason::None;
 uint32_t recoveryStart=0,lastProgress=0,attemptStart=0,contradictionStart=0;
 unsigned attempts=0;
 bool correcting=false, contradicting=false, stopped=false;
 void latch(StopReason r){state=SafetyState::AllStop;reason=r;stopped=false;}
 bool reset(bool operatorReset,bool disarmed){
   if(!operatorReset||!disarmed||!stopped||state!=SafetyState::AllStop)return false;
   *this=SafetySupervisor();return true;
 }
 SafetyState update(const SafetyInput& i){
   bool fresh=i.valid && uint32_t(i.now-i.stamp)<=500 &&
      isfinite(i.groundSpeed)&&isfinite(i.yawRate);
   if(state==SafetyState::AllStop){
     stopped=fresh && fabs(i.groundSpeed)<0.02 && fabs(i.yawRate)<0.05;
     return state;
   }
   if(!i.armed){state=SafetyState::Inhibited;correcting=contradicting=false;return state;}
   if(!fresh){latch(StopReason::FeedbackLost);return state;}
   if(i.unsafeDeviation){latch(StopReason::UnsafeDeviation);return state;}
   // Obstacle holds do not suppress contradictory-motion detection.
   if(i.contradictsCommand){
     if(!contradicting){contradicting=true;contradictionStart=i.now;}
     if(uint32_t(i.now-contradictionStart)>=250){latch(StopReason::Runaway);return state;}
   }else contradicting=false;
   if(i.obstacle){state=SafetyState::ObstacleHold;correcting=false;return state;}
   if(!i.correctionRequired){state=SafetyState::Tracking;correcting=false;attempts=0;return state;}
   if(!correcting){correcting=true;recoveryStart=lastProgress=attemptStart=i.now;attempts=0;}
   if(i.meaningfulProgress)lastProgress=i.now;
   if(uint32_t(i.now-attemptStart)>=2000){++attempts;attemptStart=i.now;}
   if(attempts>=3||uint32_t(i.now-recoveryStart)>=6000||uint32_t(i.now-lastProgress)>=3000){
     latch(StopReason::RecoveryTimeout);return state;
   }
   state=uint32_t(i.now-lastProgress)>=1000?SafetyState::Slip:SafetyState::Tracking;
   return state;
 }
};
}
