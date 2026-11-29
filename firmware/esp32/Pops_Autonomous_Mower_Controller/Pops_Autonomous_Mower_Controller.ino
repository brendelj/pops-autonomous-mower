/*
==========================================================================================
 POPS' AUTONOMOUS MOWER - ESP32-S3 AUTONOMOUS NAVIGATION CONTROLLER
==========================================================================================
 BOARD / HARDWARE
 -----------------------------------------------------------------------------------------
 ESP32-S3 development board; exact physical header order not verified.
 Functional wiring below is NOT a physical header layout. Do not infer pin positions.
 All GPIO numbers match the current sketch. Proposed assignments require board verification.

                         .------------------------.
 FRONT JSN TRIG     <----| GPIO4                  |
 FRONT JSN ECHO     ---->| GPIO5                  |
 REAR JSN TRIG      <----| GPIO6                  |
 REAR JSN ECHO      ---->| GPIO7      ESP32-S3    |
 BU04 PA2 TX        ---->| GPIO16 RX1             |
 BU04 optional RX   <----| GPIO17 TX1             |
 CART GPIO17 TX     ---->| GPIO18 RX2             |
 CART GPIO16 RX     <----| GPIO21 TX2             |
 COMMON GROUND      -----| GND                    |
                         | Native USB / CDC       |
                         '------------------------'

 GPIO ASSIGNMENTS - CURRENT SOURCE
 -----------------------------------------------------------------------------------------
 GPIO4   OUTPUT   FRONT JSN TRIG
 GPIO5   INPUT    FRONT JSN ECHO (5V -> 3.3V level conversion)
 GPIO6   OUTPUT   REAR JSN TRIG
 GPIO7   INPUT    REAR JSN ECHO (5V -> 3.3V level conversion)
 GPIO16  INPUT    BU04 UART RX1 <- PA2 TX
 GPIO17  OUTPUT   BU04 UART TX1 -> optional BU04 RX
 GPIO18  INPUT    CART UART RX2 <- cart GPIO17 TX
 GPIO21  OUTPUT   CART UART TX2 -> cart GPIO16 RX
 GND              COMMON SIGNAL GROUND
 USB              NATIVE USB CDC CONSOLE

 Both UARTs: 115200 baud, 8N1, compatible 3.3V logic.
 Both JSN sensors: regulated +5V supply, common ground.
 Compass, accelerometer and SD card: NOT ASSIGNED in this sketch.
 Other physical header pins: not documented until exact board is verified.
==========================================================================================
*/
// BU04 UART integration candidate. Autonomous propulsion remains disarmed
// until surveyed anchors, fresh heading, fresh position, cart telemetry, and
// a valid segment are present. Not approved for powered testing.
#include <Arduino.h>
#include <string.h>
#include <stdio.h>
#include "../PopsUwbPositioning.h"
#include "../PopsNavigation.h"
#include "../PopsNavigationSafety.h"
using namespace PopsUWB;
using namespace PopsNav;
HardwareSerial uwb(1),cart(2);
Anchor anchors[N]; Range ranges[N]; bool configured[N]={};
uint8_t frame[37]; size_t len=0; uint32_t lastByte=0, generation=0, solved=0;
Pose pose={}; Segment segment={}; SafetySupervisor safety;
float tagZ=0; bool armed=false, planned=false, headingValid=false;
uint32_t headingAt=0, statusAt=0; double heading=0,yaw=0,vx=0,vy=0;
int mode=0,front=1,rear=1,fault=1,latched=0; float appliedT=0,appliedS=0;
// Independent navigation sonars. Provisional ESP32-S3 pin assignments.
constexpr uint8_t FRONT_TRIG=4, FRONT_ECHO=5, REAR_TRIG=6, REAR_ECHO=7;
struct NavSonar {
 uint8_t trig,echo;
 bool blocked,valid;
 uint32_t stamp;
 float meters;
};
NavSonar navFront={FRONT_TRIG,FRONT_ECHO,true,false,0,NAN};
NavSonar navRear={REAR_TRIG,REAR_ECHO,true,false,0,NAN};
bool navSonarClear(const NavSonar& s,uint32_t now){
 return s.valid && !s.blocked && uint32_t(now-s.stamp)<=500;
}
bool navSonarsClear(uint32_t now){
 return navSonarClear(navFront,now)&&navSonarClear(navRear,now);
}
void sampleNavSonar(NavSonar& s,const char* name){
 s.valid=false;s.meters=NAN;
 if(digitalRead(s.echo)==LOW){
  digitalWrite(s.trig,LOW);delayMicroseconds(3);
  digitalWrite(s.trig,HIGH);delayMicroseconds(12);digitalWrite(s.trig,LOW);
  unsigned long us=pulseIn(s.echo,HIGH,30000);
  if(us){
   s.meters=us*0.0001715f;
   s.valid=isfinite(s.meters)&&s.meters>0&&s.meters<=5.0f;
  }
 }
 s.stamp=millis();
 // Conservative: no echo or stuck echo is unknown, not clear.
 s.blocked=!s.valid || s.meters<(s.blocked?0.50f:0.40f);
 Serial.printf("NAV_SONAR,%s,%d,%d,%.3f\n",name,s.valid,s.blocked,s.meters);
 // Range observation only; do not infer a global obstacle without calibrated
 // sensor mounting offset, beam geometry and time-aligned heading/pose.
}
void updateNavSonars(){
 static uint32_t last=0;static bool nextFront=true;
 if(uint32_t(millis()-last)<75)return;
 last=millis();
 if(nextFront)sampleNavSonar(navFront,"FRONT");
 else sampleNavSonar(navRear,"REAR");
 nextFront=!nextFront;
}
// Warning speed multiplier; invalid samples remain unknown.
double sonarSpeedFactor(const NavSonar& s,uint32_t now){
 if(!s.valid||uint32_t(now-s.stamp)>500||s.blocked)return 0;
 return fmax(0.0,fmin(1.0,(s.meters-0.40)/1.60));
}
bool discoveryPending=false;
float cartFrontRange=NAN,cartRearRange=NAN;uint32_t cartRangeAt=0;
void ingest(uint8_t b){
 uint32_t now=millis();if(len&&now-lastByte>100)len=0;lastByte=now;
 frame[len++]=b;
 while(len){
  bool bad=frame[0]!=0xaa||(len>=2&&frame[1]!=0x25)||(len>=3&&frame[2]!=1);
  if(!bad&&len<37)return;
  if(!bad){uint8_t sum=0;for(int i=0;i<35;i++)sum+=frame[i];
   if(sum==frame[35]&&frame[36]==0x55){bool changed=false;
    for(int i=0;i<N;i++){int j=3+4*i;uint32_t mm=uint32_t(frame[j])|(uint32_t(frame[j+1])<<8)|(uint32_t(frame[j+2])<<16)|(uint32_t(frame[j+3])<<24);
     if(mm>=100&&mm<=200000){ranges[i].meters=mm/1000.0f;ranges[i].timeMs=now;ranges[i].valid=true;changed=true;}}
    if(changed)++generation;len=0;return;}}
  memmove(frame,frame+1,--len);
 }
}
void updatePose(uint32_t now){
 if(generation==solved)return;solved=generation;
 Range selected[N];int detected=0;
 for(int i=0;i<N;i++)if(configured[i]&&ranges[i].valid&&now-ranges[i].timeMs<=250)detected++;
 for(int i=0;i<N;i++){selected[i]=ranges[i];if(!configured[i]||(i==0&&detected>4))selected[i].valid=false;}
 Fix f=solve(anchors,selected,tagZ,now,250);
 if(!f.valid||f.used<4){pose.valid=false;return;}
 double dt=(now-pose.stamp)/1000.0;bool velocity=pose.valid&&dt>=0.02&&dt<=0.5;
 if(velocity){vx=(f.x-pose.x)/dt;vy=(f.y-pose.y)/dt;}else {vx=vy=0;}
 pose={f.x,f.y,heading,hypot(vx,vy),now,true};
}
void sendDrive(double t,double s){
 char body[48];snprintf(body,sizeof(body),"DRV,%d,%d",int(t*1000),int(s*1000));
 uint8_t c=0;for(char* p=body;*p;p++)c^=*p;
 cart.printf("%s*%02X\n",body,c);
}
void stopLatch(){armed=false;safety.latch(StopReason::UnsafeDeviation);cart.println("ALL_STOP");}
void command(const String& line){
 int id;float x,y,z,bias,scale;double h,r;Segment next;char extra;
 if(line=="ALL_STOP"){stopLatch();return;}
 if(line=="CLEAR_DISCOVERY"&&!armed){discoveryPending=false;planned=false;return;}
 if(line=="STOP"){armed=false;sendDrive(0,0);return;}
 // HEADING must come from a separate live, independently verified sensor;
 // this USB command is only a temporary adapter. Stale data inhibits motion.
 if(sscanf(line.c_str(),"HEADING %lf %lf %c",&h,&r,&extra)==2&&isfinite(h)&&isfinite(r)){
  heading=h;yaw=r;headingAt=millis();headingValid=true;return;
 }
 if(armed)return;
 if(sscanf(line.c_str(),"ANCHOR %d %f %f %f %f %f %c",&id,&x,&y,&z,&bias,&scale,&extra)==6&&id>=0&&id<N&&isfinite(x)&&isfinite(y)&&isfinite(z)&&isfinite(bias)&&isfinite(scale)&&scale>0){
  anchors[id].x=x;anchors[id].y=y;anchors[id].z=z;anchors[id].bias=bias;anchors[id].scale=scale;configured[id]=true;pose.valid=false;return;
 }
 if(sscanf(line.c_str(),"SEG %lf %lf %lf %lf %lf %c",&next.ax,&next.ay,&next.bx,&next.by,&next.speed,&extra)==5&&isfinite(next.ax)&&isfinite(next.ay)&&isfinite(next.bx)&&isfinite(next.by)&&isfinite(next.speed)&&next.speed>0&&next.speed<=0.5){
  segment=next;planned=true;return;
 }
 if(line=="ARM"&&!discoveryPending&&planned&&pose.valid&&headingValid&&millis()-headingAt<=250&&millis()-pose.stamp<=250&&statusAt&&millis()-statusAt<=300&&mode&&!fault&&!latched&&!front&&!rear&&navSonarsClear(millis())&&safety.state!=SafetyState::AllStop)armed=true;
}
void readLine(Stream& port,bool feedback){
 static String a,b;static bool da=false,db=false;
 String& line=feedback?a:b;bool& discard=feedback?da:db;
 for(int i=0;i<256&&port.available();i++){
  char c=port.read();
  if(c=='\n'){
   if(!discard){line.trim();
    if(feedback){int m,f,r,e,l;float t,s;char extra;
     if(sscanf(line.c_str(),"RANGE,%d,%f,%d,%f%c",&f,&t,&r,&s,&extra)==4){cartFrontRange=f&&t>=0?t:NAN;cartRearRange=r&&s>=0?s:NAN;cartRangeAt=millis();}
     if(sscanf(line.c_str(),"STATUS,%d,%d,%d,%d,%d,%f,%f%c",&m,&f,&r,&e,&l,&t,&s,&extra)==7&&isfinite(t)&&isfinite(s)){
      mode=m;front=f;rear=r;fault=e;latched=l;appliedT=t;appliedS=s;statusAt=millis();
     }
    }else command(line);
   }
   line="";discard=false;
  }else if(c!='\r'&&!discard){if(line.length()<160)line+=c;else discard=true;}
 }
}
void setup(){
 Serial.begin(115200);
 uwb.begin(115200,SERIAL_8N1,16,17);
 cart.begin(115200,SERIAL_8N1,18,21);
 pinMode(FRONT_TRIG,OUTPUT);digitalWrite(FRONT_TRIG,LOW);pinMode(FRONT_ECHO,INPUT);
 pinMode(REAR_TRIG,OUTPUT);digitalWrite(REAR_TRIG,LOW);pinMode(REAR_ECHO,INPUT);
 Serial.println("Navigation UART integration candidate; independent front/rear sonar; disarmed");
}
void loop(){
 for(int i=0;i<1024&&uwb.available();i++)ingest(uwb.read());
 readLine(cart,true);updateNavSonars();readLine(Serial,false);
 
 uint32_t now=millis();updatePose(now);
 static uint32_t tick=0;if(now-tick<100)return;tick=now;
 pose.heading=heading;
 bool fresh=pose.valid&&now-pose.stamp<=250&&headingValid&&now-headingAt<=250&&statusAt&&now-statusAt<=300;
 if(!mode)armed=false;
 Output o=track(pose,segment,now);
 double factor=sonarSpeedFactor(o.throttle<0?navRear:navFront,now);
 if(fabs(o.steering)>.2)factor=fmin(factor,sonarSpeedFactor(navRear,now));
 if(cartRangeAt&&now-cartRangeAt<=300){float d=o.throttle<0?cartRearRange:cartFrontRange;if(isfinite(d))factor=fmin(factor,fmax(0.0,fmin(1.0,(d-.4)/1.6)));}
 bool obstacle=front||rear||factor<=0;
 if(armed&&obstacle&&!discoveryPending){
  discoveryPending=true;
  Serial.printf("DISCOVERY_PENDING,%.3f,%.3f,%.3f,%.3f,%.3f\n",pose.x,pose.y,heading,segment.bx,segment.by);
 }
 // Physical probing is inhibited until a surveyed footprint validator,
 // synchronized observations and a persistent mission store are integrated.
 if(discoveryPending)obstacle=true;
 double forward=vx*cos(heading)+vy*sin(heading);
 bool contradiction=(appliedT>0.1&&forward<-.12)||(appliedT<-.1&&forward>.12)||(fabs(appliedT)<.01&&fabs(appliedS)<.01&&pose.speed>.20);
 bool correction=(!o.complete&&((o.throttle>.08&&forward<.03)||(fabs(o.steering)>.2&&fabs(yaw)<.05)||fabs(o.crossTrack)>.15));
 bool progress=(o.throttle>.08&&forward>.05)||(fabs(o.steering)>.2&&yaw*o.steering<-.05);
 SafetyInput in={now,pose.stamp,fresh,armed,obstacle,!o.valid||fault||latched,contradiction,correction,progress,pose.speed,yaw};
 auto state=safety.update(in);
 if(state==SafetyState::AllStop){armed=false;cart.println("ALL_STOP");}
 else if(!armed||obstacle||o.complete){sendDrive(0,0);if(o.complete)armed=false;}
 else {double t=o.throttle*factor,s=o.steering*factor;if(state==SafetyState::Slip)t=fmin(t,.15);sendDrive(t,s);}
 Serial.printf("POSE,%.3f,%.3f,%d,%d,%d\n",pose.x,pose.y,fresh,armed,int(state));
}
