// Offline integration driver: actual controller/replay/output, fake I2C only.
// Usage: robot_replay_run package.mar1 [write_delay_ms: 3=alternating1/2]
//        [start_millis] [loop_jitter: 1=periodic1ms, 2=periodic1/2ms, 3=5ms/200ms]
#include "../robot/RobotReplay.h"
#include "../robot/PoweredTrialProfile.h"
#include <fstream>
#include <iostream>
#include <iterator>
#include <vector>
#include <cstdlib>

struct Bus final : robot::OutputTransport {
  unsigned writes=0;
  bool writeTicks(const uint16_t*) override { ++writes; return true; }
  bool fullOff() override { return true; }
};

int main(int argc,char **argv) {
  if(argc<2||argc>5)return 2;
  std::ifstream source(argv[1],std::ios::binary);
  std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(source)),{});
  const unsigned delay=argc>2?unsigned(std::strtoul(argv[2],nullptr,10)):0;
  uint32_t now=argc>3?uint32_t(std::strtoull(argv[3],nullptr,10)):1000;
  const unsigned jitter=argc>4?unsigned(std::strtoul(argv[4],nullptr,10)):0;
  const uint32_t begin=now;
  robot::Controller c;c.configureTrial(kPoweredTrialProfile);
  motionarm::Frame f;f.boot=9;f.ageMs=0;f.flags=motionarm::imuValid|motionarm::buttonsPrimed;
  f.who=0x68;f.calibrationSamples=250;f.normG=f.accelG[2]=1;
  auto receive=[&](){f.seq++;f.uptime=now;c.receive(f,now,now);};receive();
  robot::PoweredOutput out(kPoweredTrialProfile);Bus bus;out.prepared=true;
  if(!out.enable(bus,true,true,true,now))return 3;
  c.seedStartupOutput();
  robot::RobotReplay r;
  uint8_t digest[32];robot::sha256(bytes.data(),bytes.size(),digest);
  char hash[65];for(unsigned i=0;i<32;++i)std::snprintf(hash+i*2,3,"%02x",digest[i]);
  const char *id="0123456789abcdef0123456789abcdef";
  const char *error=r.begin(id,bytes.size(),hash);
  for(size_t at=0;!error&&at<bytes.size();at+=96){const size_t n=std::min(size_t(96),bytes.size()-at);
    error=r.upload.chunk(id,at/96,bytes.data()+at,n,motionarm::crc(bytes.data()+at,n));}
  if(!error)error=r.commit(id,kPoweredTrialProfile);
  if(!error)error=r.start(id,"11111111111111111111111111111111",c,out,now);
  if(error){std::cout<<"{\"ok\":false,\"error\":\""<<error<<"\"}\n";return 1;}
  unsigned accepted=0,visited=0;uint32_t lastRadio=now,lastBackground=now;
  for(unsigned iterations=0;r.active()&&iterations<3000000;++iterations) {
    ++now;
    if(jitter==3&&uint32_t(now-lastBackground)>=200){now+=5;lastBackground=now;}
    else if(jitter&&jitter<3&&iterations%17==0)now+=jitter==1?1:1+(iterations/17)%2;
    if(uint32_t(now-lastRadio)>=40){receive();lastRadio=now;}
    c.tick(now);
    error=r.safety(c,out,now,true);
    if(!error)error=r.plan(now,kPoweredTrialProfile);
    if(error)break;
    r.events(now,c);
    const bool candidate=r.hasCandidate();
    if(candidate)for(unsigned a=0;a<3;++a){c.qReq[a]=r.candidateQ[a];c.qOut[a]=r.candidateQ[a];c.velocity[a]=r.candidateV[a];}
    const unsigned writes=bus.writes;
    if(!out.submit(bus,c.qOut,c.openOut,now,candidate)){error="SUBMIT_FAILED";break;}
    if(bus.writes!=writes)now+=delay==3?1+bus.writes%2:delay;
    if(candidate){error=r.accepted(now,c,kPoweredTrialProfile);if(error)break;++accepted;if(r.node>visited){if(r.node!=visited+1){error="SKIPPED_NODE";break;}visited=r.node;}}
    r.released(now,c,out,true,true);
  }
  std::cout<<"{\"ok\":"<<(!error&&r.phase==robot::RobotReplay::Phase::Completed?"true":"false")
    <<",\"error\":\""<<(error?error:"")<<"\",\"phase\":\""<<r.phaseName()<<"\",\"elapsed_ms\":"<<r.elapsed
    <<",\"wall_ms\":"<<uint32_t(now-begin)<<",\"visited\":"<<visited<<",\"source_knots\":"<<r.upload.package.knots-1
    <<",\"accepted\":"<<accepted<<",\"i2c_writes\":"<<bus.writes<<",\"opening\":"<<out.opening<<"}\n";
  return !error&&r.phase==robot::RobotReplay::Phase::Completed?0:1;
}
