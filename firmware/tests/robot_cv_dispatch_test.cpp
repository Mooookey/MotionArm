#define main legacyManagementMain
#include "robot_management_test.cpp"
#undef main
int main(){
 setup();assert(controller.cvSource);motionarm::Frame f;f.boot=9;f.who=0x68;f.calibrationSamples=250;
 f.ageMs=0;f.flags=motionarm::imuValid|motionarm::buttonsPrimed;f.q[0]=1;
 auto input=[&](unsigned ms){hostNow=ms;++f.seq;f.uptime=ms;controller.receive(f,ms,ms);controller.tick(ms);};
 for(unsigned ms=40;ms<=640;ms+=40)input(ms);
 Message hello("hello",1);hello.text("role","pc");auto h=hello.send();assert(h.find("cv_gripper_v1")!=std::string::npos);assert(h.size()<=512);
 for(unsigned ms=680;ms<=1280;ms+=40)input(ms);
 unsigned seq=1;
#if MOTIONARM_POWERED_TRIAL
 Message prepare("prepare",++seq);prepare.bound("prepare");assert(prepare.send().find("\"ok\":true")!=std::string::npos);
 Message outputEnable("enable_output",++seq);outputEnable.bound("output").yes("supported").yes("power_confirmed").yes("startup_aligned");assert(outputEnable.send().find("\"ok\":true")!=std::string::npos);
 input(1320);managerAt=hostNow;
 Message init("init",++seq);init.bound("init");
#else
 Message init("init",++seq);init.session().text("request_id","init");
#endif
 assert(init.send().find("\"ok\":true")!=std::string::npos);
 Message enable("cv_enable",++seq);
#if MOTIONARM_POWERED_TRIAL
 enable.bound("cv-enable");
#else
 enable.session();
#endif
 enable.number("generation",1);assert(enable.send().find("\"ok\":true")!=std::string::npos);
 const auto cacheCount=
#if MOTIONARM_POWERED_TRIAL
 requestIndex;
#else
 0;
#endif
 auto state=[&](unsigned id,const char*gesture,unsigned sample){Message stream("cv_state",++seq);stream.session().number("generation",1).number("sample_seq",sample).number("state_id",id).number("age_ms",0).text("gesture",gesture);assert(stream.send().empty());};
 state(1,"closed",1);assert(controller.openReq==1);state(2,"open",2);assert(controller.cvReady);
 state(3,"closed",3);assert(controller.openReq==0&&controller.gripCycle==1);
 state(3,"closed",4);assert(controller.gripCycle==1);
#if MOTIONARM_POWERED_TRIAL
 assert(cacheCount==requestIndex);
#endif
 Message stopMessage("stop",++seq);stopMessage.session();stopMessage.send();assert(!controller.cvEnabled&&controller.openReq==1);
 state(4,"closed",5);assert(controller.openReq==1&&!controller.cvEnabled);
 Message helloAgain("hello",++seq);helloAgain.text("role","pc");helloAgain.send();assert(controller.cvGeneration==0);
 std::cout<<"Actual USB CV dispatch capability, independent stream, STOP and session replay barriers passed\n";
}
