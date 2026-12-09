#define MOTIONARM_HOST_TEST 1
#define MOTIONARM_POWERED_TRIAL 1
#include "../robot/robot.ino"
#include <cassert>
#include <fstream>
#include <sstream>
#include <iostream>
struct Command {
  cJSON root;
  Command(const char *kind){number("v",4);number("seq",++sequence);text("type",kind);}
  static inline unsigned sequence=0;
  cJSON *add(const char *key,cJSON::Kind kind){auto *p=new cJSON;p->type=kind;p->string=hostCopy(key);
    auto **at=&root.child;while(*at)at=&(*at)->next;*at=p;return p;}
  Command &text(const char *key,const char *v){add(key,cJSON::String)->valuestring=hostCopy(v);return *this;}
  Command &number(const char *key,double v){add(key,cJSON::Number)->valuedouble=v;return *this;}
  Command &yes(const char *key){add(key,cJSON::True);return *this;}
  Command &session(){return text("session_id",sessionId);}
  Command &bound(const char *id){return session().text("boot_id",bootId).text("profile_hash",kPoweredTrialProfile.hash).text("request_id",id);}
  std::string send(){Serial.output.clear();dispatch(&root,hostNow);flushManagementResponses();return Serial.output;}
  ~Command(){for(auto *p=root.child;p;){auto *next=p->next;cJSON_Delete(p);p=next;}root.child=nullptr;}
};
int main(){
  setup();assert(Wire.effectiveWrites==0&&output.locked());
  motionarm::Frame frame;frame.boot=9;frame.ageMs=0;frame.flags=motionarm::imuValid|motionarm::buttonsPrimed;
  frame.who=0x68;frame.calibrationSamples=250;frame.normG=frame.accelG[2]=1;
  auto receive=[&](){frame.uptime=++frame.seq;controller.receive(frame,hostNow,hostNow);};
  hostNow=1000;receive();
  Command hello("hello");hello.text("role","pc");auto response=hello.send();assert(response.size()<=512);
  assert(response.find("\"v\":4")!=std::string::npos&&response.find("\"max_replay_bytes\":16384")!=std::string::npos);
  Command prep("prepare");prep.bound("prepare");assert(prep.send().find("\"ok\":true")!=std::string::npos);
  std::ifstream file("firmware/tests/replay_golden.json");std::stringstream json;json<<file.rdbuf();
  auto key=json.str().find("\"payload_hex\"");auto first=json.str().find('"',json.str().find(':',key)+1);
  auto last=json.str().find('"',first+1);std::string hex=json.str().substr(first+1,last-first-1);
  const char *trajectory="0123456789abcdef0123456789abcdef";
  Command begin("replay_begin");begin.bound("begin").text("trajectory_id",trajectory).number("bytes",hex.size()/2)
    .text("sha256","9d92edf0536d3b122b0f68e20fdb85a770a1d3fce9c02cb276fffad62f3ae69d");
  assert(begin.send().find("\"ok\":true")!=std::string::npos);assert(Wire.effectiveWrites==0);
  for(size_t offset=0;offset<hex.size();offset+=192){auto chunk=hex.substr(offset,192);uint8_t bytes[96];
    assert(robot::decodeHex(chunk.c_str(),bytes,chunk.size()/2));
    Command message("replay_chunk");message.session().text("trajectory_id",trajectory).number("index",offset/192)
      .text("data",chunk.c_str()).number("crc16",motionarm::crc(bytes,chunk.size()/2));
    assert(message.send().find("\"ok\":true")!=std::string::npos);
  }
  // CV management must not steal an uploaded replay reservation.
  Command sourceSwitch("gripper_source");sourceSwitch.bound("source-during-upload").text("source","B");
  assert(sourceSwitch.send().find("REPLAY_BUSY")!=std::string::npos&&controller.cvSource);
  Command commit("replay_commit");commit.bound("commit").text("trajectory_id",trajectory);
  assert(commit.send().find("\"ok\":true")!=std::string::npos&&replay.phase==robot::RobotReplay::Phase::Ready);
  Command lockedStart("replay_start");lockedStart.bound("start-locked").text("trajectory_id",trajectory)
    .text("run_id","11111111111111111111111111111111");
  assert(lockedStart.send().find("REPLAY_START_NOT_SAFE")!=std::string::npos&&Wire.effectiveWrites==0);
  Command enable("enable_output");enable.bound("enable").yes("supported").yes("power_confirmed").yes("startup_aligned");
  assert(enable.send().find("\"ok\":true")!=std::string::npos&&Wire.effectiveWrites==1);
  Command start("replay_start");start.bound("start").text("trajectory_id",trajectory).text("run_id","22222222222222222222222222222222");
  assert(start.send().find("\"ok\":true")!=std::string::npos&&replay.active()&&Wire.effectiveWrites==1);
  Command cvEnable("cv_enable");cvEnable.bound("cv-during-run").number("generation",10);
  assert(cvEnable.send().find("REPLAY_BUSY")!=std::string::npos&&!controller.cvEnabled&&replay.active());
  hostNow+=40;receive();managerAt=hostNow;loop();assert(replay.haveSample&&replay.calculationMs<=replay.commitMs);
  // A real counter event aborts locally, independently of browser control.
  ++frame.ac;++hostNow;receive();managerAt=hostNow;loop();
  assert(replay.phase==robot::RobotReplay::Phase::Aborted&&replay.reason&&!std::strcmp(replay.reason,"REPLAY_BUTTON_STOP"));
  const auto terminalHeartbeat=replay.heartbeatMs,terminalCalc=replay.calculationMs,terminalCommit=replay.commitMs;
  Command stopCommand("stop");stopCommand.session();stopCommand.send();
  Command nextHello("hello");nextHello.text("role","pc");nextHello.send();
  assert(!std::strcmp(replay.reason,"REPLAY_BUTTON_STOP")&&replay.heartbeatMs==terminalHeartbeat&&
    replay.calculationMs==terminalCalc&&replay.commitMs==terminalCommit&&!output.prepared&&output.enabled());
  std::cout<<"actual v4 upload/start binding, locked start refusal, local button stop and HELLO terminal retention passed\n";
}
