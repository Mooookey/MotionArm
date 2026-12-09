#pragma once
#include "PoweredOutput.h"
#include "ReplayHash.h"
#include <MotionArmLink.h>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <algorithm>

namespace robot {
constexpr size_t replayMaxBytes=16384,replayChunkBytes=96;
constexpr unsigned replayMaxKnots=512,replayMaxEvents=128;
constexpr double replayPositionTolerance=1e-5,replaySpeedTolerance=1e-4,replayAccelerationTolerance=1e-3;
struct ReplayKnot {uint32_t ms;float q[3],v[3];};
struct ReplayEvent {uint32_t ms,cycle;uint8_t kind;};
struct ReplayCurve {
  double a,b,c,d,h;
  ReplayCurve(const ReplayKnot &x,const ReplayKnot &y,unsigned axis) {
    h=double(y.ms-x.ms)/1000;d=x.q[axis];c=h*x.v[axis];
    b=3*(double(y.q[axis])-x.q[axis])-h*(2*double(x.v[axis])+y.v[axis]);
    a=2*(double(x.q[axis])-y.q[axis])+h*(double(x.v[axis])+y.v[axis]);
  }
  double q(double u)const{return ((a*u+b)*u+c)*u+d;}
  double v(double u)const{return ((3*a*u+2*b)*u+c)/h;}
  double acceleration(double u)const{return (6*a*u+2*b)/(h*h);}
  bool within(const TrialProfile &p,unsigned axis)const {
    auto position=[&](double u){return u<=0||u>=1||
      (q(u)>=p.low[axis]-replayPositionTolerance&&q(u)<=p.high[axis]+replayPositionTolerance);};
    const double A=3*a,B=2*b,C=c;
    if(std::fabs(A)<1e-12){if(std::fabs(B)>1e-12&&!position(-C/B))return false;}
    else {const double disc=B*B-4*A*C;if(disc>=0){const double root=std::sqrt(disc);
      if(!position((-B-root)/(2*A))||!position((-B+root)/(2*A)))return false;}}
    if(std::fabs(v(0))>p.speed+replaySpeedTolerance||std::fabs(v(1))>p.speed+replaySpeedTolerance)return false;
    if(std::fabs(a)>1e-12){const double u=-b/(3*a);if(u>0&&u<1&&std::fabs(v(u))>p.speed+replaySpeedTolerance)return false;}
    return std::fabs(acceleration(0))<=p.acceleration+replayAccelerationTolerance &&
      std::fabs(acceleration(1))<=p.acceleration+replayAccelerationTolerance;
  }
};
class ReplayPackage {
 public:
  const uint8_t *data=nullptr;size_t bytes=0;uint16_t knots=0,events=0;uint32_t duration=0,entry=0;
  ReplayKnot knot(unsigned i)const {
    ReplayKnot k{};const uint8_t *p=data+96+28*i;k.ms=motionarm::get(p,4);
    for(unsigned j=0;j<3;++j){uint32_t raw=motionarm::get(p+4+4*j,4);std::memcpy(k.q+j,&raw,4);
      raw=motionarm::get(p+16+4*j,4);std::memcpy(k.v+j,&raw,4);}return k;
  }
  ReplayEvent event(unsigned i)const{const uint8_t *p=data+96+28*knots+12*i;return {motionarm::get(p,4),motionarm::get(p+4,4),p[8]};}
  const char *validate(const uint8_t *raw,size_t length,const TrialProfile &profile) {
    data=nullptr;bytes=0;knots=events=0;duration=entry=0;
    if(!raw||length<96||length>replayMaxBytes)return "REPLAY_LENGTH";
    if(std::memcmp(raw,"MAR1",4)||motionarm::get(raw+4,2)!=1||motionarm::get(raw+6,2)!=96||motionarm::get(raw+88,2)!=1)return "REPLAY_FORMAT";
    for(unsigned i=90;i<96;++i)if(raw[i])return "REPLAY_RESERVED";
    uint8_t expected[32];if(!profile.hash||std::strncmp(profile.hash,"sha256:",7)||!decodeHex(profile.hash+7,expected,32)||std::memcmp(raw+24,expected,32))return "REPLAY_PROFILE";
    knots=uint16_t(motionarm::get(raw+8,2));events=uint16_t(motionarm::get(raw+10,2));
    duration=motionarm::get(raw+12,4);entry=motionarm::get(raw+20,4);
    if(knots<2||knots>replayMaxKnots||events<1||events>replayMaxEvents||length!=96+28*size_t(knots)+12*size_t(events)||
       motionarm::get(raw+16,4)!=uint32_t(knots-1)||!duration||duration>=0x80000000UL||!entry||entry>duration)return "REPLAY_COUNTS";
    data=raw;bytes=length;
    for(unsigned i=0;i<knots;++i){const auto k=knot(i);
      if((i==0&&k.ms!=0)||(i&&k.ms<=knot(i-1).ms)||k.ms>duration)return "REPLAY_KNOT_TIME";
      for(unsigned a=0;a<3;++a) {
        if(!std::isfinite(k.q[a])||!std::isfinite(k.v[a]))return "REPLAY_NONFINITE";
        if(k.q[a]<profile.low[a]-replayPositionTolerance||k.q[a]>profile.high[a]+replayPositionTolerance)return "REPLAY_RANGE";
        if(std::fabs(k.v[a])>profile.speed+replaySpeedTolerance)return "REPLAY_SPEED";
        if((i==0||i==unsigned(knots-1))&&k.v[a]!=0)return "REPLAY_ENDPOINT_VELOCITY";
        if(i && !ReplayCurve(knot(i-1),k,a).within(profile,a))return "REPLAY_CURVE_LIMIT";
      }
    }
    if(knot(1).ms!=entry||knot(knots-1).ms!=duration)return "REPLAY_DURATION";
    uint32_t cycle=0;bool closed=false;
    for(unsigned i=0;i<events;++i){const auto e=event(i);const uint8_t *p=data+96+28*knots+12*i;
      if(p[9]||p[10]||p[11]||(e.kind!=1&&e.kind!=2)||e.ms>duration||(i&&e.ms<event(i-1).ms))return "REPLAY_EVENT";
      if(i==unsigned(events-1)){if(e.kind!=2||e.cycle!=0||e.ms!=duration)return "REPLAY_FINAL_OPEN";continue;}
      if(!e.cycle)return "REPLAY_EVENT_CYCLE";
      if(e.kind==1){if(closed||e.cycle!=cycle+1)return "REPLAY_EVENT_CYCLE";cycle=e.cycle;closed=true;}
      else {if(e.cycle!=cycle)return "REPLAY_EVENT_CYCLE";closed=false;}
    }
    return nullptr;
  }
  void sample(unsigned segment,uint32_t ms,float *q,float *v)const {
    const auto x=knot(segment),y=knot(segment+1);
    const double u=std::fmax(0.,std::fmin(1.,double(ms-x.ms)/double(y.ms-x.ms)));
    for(unsigned a=0;a<3;++a){const ReplayCurve curve(x,y,a);q[a]=float(curve.q(u));v[a]=float(curve.v(u));}
  }
};
class ReplayUpload {
 public:
  uint8_t data[replayMaxBytes]{};size_t total=0,received=0;uint32_t nextChunk=0;char id[33]{};
  uint8_t expectedHash[32]{};bool uploading=false,ready=false;ReplayPackage package;
  void revoke(){uploading=ready=false;}
  const char *begin(const char *trajectory,size_t length,const char *hash) {
    uint8_t parsedHash[32];
    if(!hexId(trajectory)||length<96||length>replayMaxBytes||!decodeHex(hash,parsedHash,32))return "REPLAY_BEGIN_INVALID";
    std::memcpy(expectedHash,parsedHash,sizeof(expectedHash));
    std::strcpy(id,trajectory);total=length;received=nextChunk=0;uploading=true;ready=false;return nullptr;
  }
  const char *chunk(const char *trajectory,uint32_t index,const uint8_t *raw,size_t length,uint16_t crc) {
    if(!uploading||!trajectory||std::strcmp(id,trajectory))return "REPLAY_UPLOAD_REQUIRED";
    if(!raw||!length||length>replayChunkBytes||motionarm::crc(raw,length)!=crc)return "REPLAY_CHUNK_CRC";
    const uint64_t offset=uint64_t(index)*replayChunkBytes;
    if(index>nextChunk||offset>=total||length!=std::fmin(size_t(replayChunkBytes),total-size_t(offset)))return "REPLAY_CHUNK_ORDER";
    if(index<nextChunk)return std::memcmp(data+size_t(offset),raw,length)?"REPLAY_CHUNK_CONFLICT":nullptr;
    std::memcpy(data+received,raw,length);received+=length;++nextChunk;return nullptr;
  }
  const char *commit(const char *trajectory,const TrialProfile &profile) {
    if(!trajectory||std::strcmp(id,trajectory)||!uploading||received!=total)return "REPLAY_UPLOAD_INCOMPLETE";
    uint8_t digest[32];sha256(data,total,digest);if(std::memcmp(digest,expectedHash,32))return "REPLAY_SHA256";
    const char *error=package.validate(data,total,profile);if(error)return error;
    uploading=false;ready=true;return nullptr;
  }
};
}
