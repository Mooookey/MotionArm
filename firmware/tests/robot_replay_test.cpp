#include "../robot/RobotReplay.h"
#include "../robot/PoweredTrialProfile.h"
#include <cassert>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <limits>
std::string fixtureField(const std::string &json,const char *field) {
  const auto key=json.find(std::string("\"")+field+"\"");assert(key!=std::string::npos);
  const auto first=json.find('"',json.find(':',key)+1);const auto end=json.find('"',first+1);
  return json.substr(first+1,end-first-1);
}
std::vector<uint8_t> fixture() {
  std::ifstream file("firmware/tests/replay_golden.json");assert(file.good());std::stringstream text;text<<file.rdbuf();
  const auto hex=fixtureField(text.str(),"payload_hex");std::vector<uint8_t> raw(hex.size()/2);
  assert(robot::decodeHex(hex.c_str(),raw.data(),raw.size()));return raw;
}
void putFloat(uint8_t *out,float f){uint32_t bits;std::memcpy(&bits,&f,4);motionarm::put(out,bits,4);}
struct ReplayBus final:robot::OutputTransport {
  unsigned writes=0;bool ok=true;
  bool writeTicks(const uint16_t*)override{++writes;return ok;}
  bool fullOff()override{return ok;}
};
bool sameError(const char *actual,const char *expected){
  if(!actual||std::strcmp(actual,expected)){std::cerr<<"expected "<<expected<<", got "<<(actual?actual:"null")<<"\n";return false;}return true;
}
int main() {
  uint8_t hash[32],expected[32];robot::sha256(reinterpret_cast<const uint8_t*>("abc"),3,hash);
  assert(robot::decodeHex("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",expected,32));assert(!std::memcmp(hash,expected,32));
  auto raw=fixture();robot::sha256(raw.data(),raw.size(),hash);
  assert(robot::decodeHex("9d92edf0536d3b122b0f68e20fdb85a770a1d3fce9c02cb276fffad62f3ae69d",expected,32));assert(!std::memcmp(hash,expected,32));
  robot::ReplayPackage p;assert(!p.validate(raw.data(),raw.size(),kPoweredTrialProfile));assert(p.knots==3&&p.events==3&&p.entry==1000&&p.duration==3000);
  float q[3],v[3];p.sample(1,2000,q,v);assert(q[0]==2.5f&&q[1]==42.5f&&q[2]==42.5f);assert(v[0]==3.75f&&v[1]==-3.75f&&v[2]==-3.75f);
  for(unsigned variant=0;variant<8;++variant){auto bad=raw;
    if(variant==0)bad[0]='X';if(variant==1)bad[90]=1;if(variant==2)bad[24]^=1;
    if(variant==3)motionarm::put(bad.data()+12,0x80000000UL,4);
    if(variant==4)putFloat(bad.data()+96+4,std::numeric_limits<float>::quiet_NaN());
    if(variant==5)bad.back()=1;if(variant==6)motionarm::put(bad.data()+96+28,0,4);
    if(variant==7)putFloat(bad.data()+96+16,1e-7f); // endpoints require exact zero in both languages
    assert(p.validate(bad.data(),bad.size(),kPoweredTrialProfile));
  }
  // Interior overshoot and acceleration violate limits even when nodes lie inside.
  robot::ReplayKnot a{0,{44,45,45},{15,0,0}},b{1000,{44,45,45},{-15,0,0}};
  assert(!robot::ReplayCurve(a,b,0).within(kPoweredTrialProfile,0));
  a={0,{0,45,45},{0,0,0}};b={10,{1,45,45},{0,0,0}};assert(!robot::ReplayCurve(a,b,0).within(kPoweredTrialProfile,0));
  robot::ReplayUpload upload;const char *id="0123456789abcdef0123456789abcdef";
  assert(!upload.begin(id,raw.size(),"9d92edf0536d3b122b0f68e20fdb85a770a1d3fce9c02cb276fffad62f3ae69d"));
  assert(upload.chunk(id,1,raw.data()+96,96,motionarm::crc(raw.data()+96,96)));
  for(size_t offset=0;offset<raw.size();offset+=96){const size_t n=std::min(size_t(96),raw.size()-offset);
    assert(!upload.chunk(id,offset/96,raw.data()+offset,n,motionarm::crc(raw.data()+offset,n)));
    const auto next=upload.nextChunk;assert(!upload.chunk(id,offset/96,raw.data()+offset,n,motionarm::crc(raw.data()+offset,n)));assert(upload.nextChunk==next);
  }
  auto conflict=raw;conflict[0]^=1;assert(upload.chunk(id,0,conflict.data(),96,motionarm::crc(conflict.data(),96)));
  assert(!upload.commit(id,kPoweredTrialProfile));assert(upload.ready&&!upload.uploading);
  robot::Controller c;c.configureTrial(kPoweredTrialProfile);
  motionarm::Frame frame;frame.boot=9;frame.ageMs=0;frame.flags=motionarm::imuValid|motionarm::buttonsPrimed;
  frame.who=0x68;frame.calibrationSamples=250;frame.normG=frame.accelG[2]=1;
  uint32_t now=1000;auto receive=[&](){frame.uptime=++frame.seq;c.receive(frame,now,now);};receive();
  ReplayBus bus;robot::PoweredOutput output(kPoweredTrialProfile);output.prepared=true;
  assert(output.enable(bus,true,true,true,now));c.seedStartupOutput();
  robot::RobotReplay replay;
  auto ready=[&](){assert(!replay.begin(id,raw.size(),"9d92edf0536d3b122b0f68e20fdb85a770a1d3fce9c02cb276fffad62f3ae69d"));
    for(size_t at=0;at<raw.size();at+=96){size_t n=std::min(size_t(96),raw.size()-at);assert(!replay.upload.chunk(id,at/96,raw.data()+at,n,motionarm::crc(raw.data()+at,n)));}
    assert(!replay.commit(id,kPoweredTrialProfile));};
  ready();assert(!replay.active());const unsigned writesBefore=bus.writes;
  assert(!replay.start(id,"11111111111111111111111111111111",c,output,now));assert(bus.writes==writesBefore);
  ++frame.bc;receive();assert(sameError(replay.safety(c,output,now,true),"REPLAY_BUTTON_STOP"));
  replay.cancel("REPLAY_BUTTON_STOP",now);c.stop("SOFTWARE_STOP",now);
  replay.cancel("SOFTWARE_STOP",++now);assert(!std::strcmp(replay.reason,"REPLAY_BUTTON_STOP"));
  ready();replay.cancel("MANAGER_SESSION_CHANGED",now);assert(replay.terminal()&&!std::strcmp(replay.reason,"REPLAY_BUTTON_STOP"));
  // The same run ID is an idempotent acknowledgement, never a second execution.
  assert(!replay.start(id,"11111111111111111111111111111111",c,output,now));assert(!replay.active());
  ready();assert(!replay.start(id,"22222222222222222222222222222222",c,output,now));
  assert(sameError(replay.safety(c,output,now,false),"MANAGER_TIMEOUT"));
  assert(sameError(replay.safety(c,output,now+250,true),"INPUT_TIMEOUT"));
  replay.cancel("MANAGER_TIMEOUT",now);ready();
  assert(!replay.start(id,"33333333333333333333333333333333",c,output,now));
  now+=101;receive();assert(sameError(replay.safety(c,output,now,true),"REPLAY_OVERRUN"));replay.cancel("REPLAY_OVERRUN",now);
  ready();assert(!replay.start(id,"44444444444444444444444444444444",c,output,now));
  unsigned visited=0;
  for(unsigned iterations=0;replay.active()&&iterations<5000;++iterations){
    ++now;receive();c.tick(now);assert(!replay.safety(c,output,now,true));replay.events(now,c);
    assert(!replay.plan(now,kPoweredTrialProfile));bool candidate=replay.hasCandidate();
    if(candidate)for(unsigned a=0;a<3;++a){c.qReq[a]=c.qOut[a]=replay.candidateQ[a];c.velocity[a]=replay.candidateV[a];}
    assert(output.submit(bus,c.qOut,c.openOut,now,candidate));
    if(candidate){now+=1+bus.writes%2;assert(!replay.accepted(now,c,kPoweredTrialProfile));if(replay.node>visited){assert(replay.node==visited+1);visited=replay.node;}}
    replay.released(now,c,output,true,true);
  }
  assert(replay.phase==robot::RobotReplay::Phase::Completed&&visited==2&&output.opening==1);
  replay.cancel("SOFTWARE_STOP",now);assert(!std::strcmp(replay.reason,"REPLAY_COMPLETE"));
  // The same local deadline path applies to replay events without any host.
  now+=20;receive();c.tick(now);assert(c.replayClose(now));const uint32_t closedAt=now;
  assert(!c.replayClose(now+100));assert(c.gripStarted==closedAt);
  now=closedAt+29999;c.tick(now);assert(c.openReq==0);
  now=closedAt+30000;c.tick(now);assert(c.openReq==1&&sameError(c.gripReason,"GRIPPER_TIMEOUT"));
  assert(!c.replayClose(now));
  std::cout<<"local run gates, counter/manager/input/overrun stop, terminal retention and alternating latency completed\n";
  std::cout<<"MAR1 golden, SHA/CRC, explicit layout, full Hermite bounds and upload idempotency passed\n";
}
