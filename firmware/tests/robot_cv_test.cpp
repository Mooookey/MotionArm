#include "RobotController.h"
#include <cassert>
#include <iostream>
struct Rig {
  robot::Controller c;motionarm::Frame f{};uint32_t now=0,sample=0;
  Rig(){assert(c.selectGripperSource(true,0));f.boot=9;f.who=0x68;f.calibrationSamples=250;f.ageMs=0;
    f.flags=motionarm::imuValid|motionarm::buttonsPrimed;f.q[0]=1;f.normG=f.accelG[2]=1;
    for(unsigned i=0;i<16;++i)advance(40);assert(c.initialize(now));assert(c.enableCv(1,now));}
  void advance(uint32_t duration){for(unsigned n=0;n<duration;n+=20){now+=20;if(now%40==0){f.uptime=now;++f.seq;c.receive(f,now,now);}c.tick(now);}}
  bool cv(unsigned state,unsigned gesture,unsigned age=0){return c.receiveCv(1,++sample,state,gesture,age,now);}
};
int main(){Rig r;assert(!r.c.cvReady);assert(r.cv(1,2));assert(r.c.openReq==1);
  assert(r.cv(2,1));assert(r.c.cvReady);assert(r.cv(3,2));assert(r.c.openReq==0);
  const uint32_t start=r.c.gripStarted,cycle=r.c.gripCycle;
  r.f.flags|=motionarm::buttonB;++r.f.bc;++r.f.ac;r.advance(40);assert(r.c.armed&&r.c.openReq==0);
  r.f.flags&=~motionarm::buttonB;r.advance(40);assert(r.c.openReq==0);
  assert(!r.c.receiveCv(1,r.sample,3,2,0,r.now));assert(!r.c.receiveCv(0,1000,3,2,0,r.now));
  assert(!r.c.receiveCv(1,1000,2,1,0,r.now));assert(!r.c.receiveCv(1,1000,3,2,251,r.now));
  assert(!r.c.receiveCv(1,1000,3,1,0,r.now));
  for(unsigned i=0;i<310;++i){r.advance(100);assert(r.cv(3,2));}
  assert(r.c.gripStarted==start&&r.c.gripCycle==cycle&&r.c.openReq==1&&!r.c.cvReady);
  assert(r.c.cvEnabled);assert(r.cv(4,1));assert(r.c.cvReady);assert(r.cv(5,2));assert(r.c.gripCycle==cycle+1&&r.c.openReq==0);
  r.advance(1000);assert(!r.c.cvEnabled&&r.c.openReq==1);assert(!r.cv(6,2));r.advance(1000);r.c.stop("SOFTWARE_STOP",r.now);
  assert(!r.c.enableCv(1,r.now));assert(r.c.selectGripperSource(false,r.now));assert(!r.c.gripCanClose());
  r.advance(600);assert(r.c.initialize(r.now));r.f.flags|=motionarm::buttonB;++r.f.bc;r.advance(40);assert(r.c.openReq==0);
  r.f.flags&=~motionarm::buttonB;r.advance(40);assert(r.c.openReq==1);
  std::cout<<"CV freshness, state deduplication, deadlines, release gates and B/A compatibility passed\n";
}
