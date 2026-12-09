#pragma once
#include "ReplayPackage.h"
#include "RobotController.h"
#include <cstdio>

namespace robot {
class RobotReplay {
 public:
  enum class Phase {Idle,Uploading,Ready,Aligning,Running,Releasing,Completed,Aborted,Fault};
  ReplayUpload upload;
  Phase phase=Phase::Idle;
  char trajectory[33]{},run[33]{};
  const char *reason=nullptr;
  uint32_t elapsed=0,duration=0,node=0,stopMs=0;
  uint32_t heartbeatMs=0,calculationMs=0,commitMs=0;
  bool haveStop=false,haveSample=false;
  float candidateQ[3]{},candidateV[3]{};
  bool active()const{return phase==Phase::Aligning||phase==Phase::Running||phase==Phase::Releasing;}
  bool moving()const{return phase==Phase::Aligning||phase==Phase::Running;}
  bool terminal()const{return phase==Phase::Completed||phase==Phase::Aborted||phase==Phase::Fault;}
  const char *phaseName()const {
    switch(phase){case Phase::Uploading:return "uploading";case Phase::Ready:return "ready";
      case Phase::Aligning:return "aligning";case Phase::Running:return "running";
      case Phase::Releasing:return "releasing";case Phase::Completed:return "completed";
      case Phase::Aborted:return "aborted";case Phase::Fault:return "fault";default:return "idle";}
  }
  const char *begin(const char *id,size_t bytes,const char *hash) {
    if(active())return "REPLAY_BUSY";
    const char *error=upload.begin(id,bytes,hash);if(error)return error;
    phase=Phase::Uploading;std::strcpy(trajectory,id);run[0]=0;reason=nullptr;elapsed=duration=node=0;
    haveStop=haveSample=false;heartbeatMs=calculationMs=commitMs=0;return nullptr;
  }
  const char *commit(const char *id,const TrialProfile &profile) {
    if(active())return "REPLAY_BUSY";
    const char *error=upload.commit(id,profile);if(error)return error;
    phase=Phase::Ready;duration=upload.package.duration;return nullptr;
  }
  const char *start(const char *id,const char *runId,Controller &c,const PoweredOutput &output,uint32_t now,uint32_t managerHeartbeat=UINT32_MAX) {
    if(!hexId(runId)||!hexId(id))return "REPLAY_ID";
    for(unsigned i=0;i<usedCount_;++i)if(!std::strcmp(used_[i].run,runId))
      return !std::strcmp(used_[i].trajectory,id)?nullptr:"REPLAY_RUN_ID_REUSED";
    if(usedCount_==runCapacity)return "REPLAY_RUN_CACHE_FULL";
    if(active()||!upload.ready||std::strcmp(upload.id,id))return "REPLAY_NOT_READY";
    if(!output.enabled()||!output.committed||c.fault||c.enabled||c.armed||c.diagnosticActive||!c.valid(now)||
       (c.input.flags&(motionarm::buttonA|motionarm::buttonB))||c.openReq<1||output.opening<1)return "REPLAY_START_NOT_SAFE";
    const auto first=upload.package.knot(0);
    for(unsigned i=0;i<3;++i)if(std::fabs(double(output.target[i])-first.q[i])>replayPositionTolerance)return "START_TARGET_CHANGED";
    auto &used=used_[usedCount_++];std::strcpy(used.run,runId);std::strcpy(used.trajectory,id);
    c.stop("REPLAY_STARTED",now);std::strcpy(trajectory,id);std::strcpy(run,runId);
    phase=Phase::Aligning;reason=nullptr;elapsed=node=0;duration=upload.package.duration;haveStop=false;
    heartbeatMs=managerHeartbeat==UINT32_MAX?now:managerHeartbeat;haveSample=false;calculationMs=commitMs=0;
    started_=lastWrite_=lastEvaluation_=lastLoop_=now;lastLatency_=0;bias_=0;eventIndex_=0;consumedCycle_=0;
    ac_=c.input.ac;bc_=c.input.bc;boot_=c.input.boot;candidate_=false;haveFiniteV_=false;lastDt_=20;
    for(unsigned i=0;i<3;++i){lastQ_[i]=output.target[i];finiteV_[i]=0;}
    haveTerminal_=false;c.managementEvent("REPLAY_STARTED",now);return nullptr;
  }
  void heartbeat(uint32_t at){if(active())heartbeatMs=at;}
  void cancel(const char *why,uint32_t now,bool fault=false) {
    upload.revoke();candidate_=false;
    if(active()) {
      phase=fault?Phase::Fault:Phase::Aborted;reason=why;stopMs=now;haveStop=true;saveTerminal();
    } else if(phase==Phase::Uploading||phase==Phase::Ready)restoreTerminal();
    // Ordinary STOP/HELLO never rewrites an already terminated run's reason.
  }
  const char *safety(const Controller &c,const PoweredOutput &output,uint32_t now,bool manager) {
    if(!active())return nullptr;
    if(!manager)return "MANAGER_TIMEOUT";
    if(!output.enabled()||c.fault)return "PCA_OUTPUT_UNKNOWN";
    if(!c.valid(now))return "INPUT_TIMEOUT";
    if(c.input.boot!=boot_)return "WEARABLE_RESTART";
    if(c.input.ac!=ac_||c.input.bc!=bc_||(c.input.flags&(motionarm::buttonA|motionarm::buttonB)))return "REPLAY_BUTTON_STOP";
    if(uint32_t(now-lastLoop_)>100)return "REPLAY_OVERRUN";
    lastLoop_=now;return nullptr;
  }
  uint32_t nextDelay(uint32_t now)const {
    if(!moving())return UINT32_MAX;
    const uint32_t nextNode=upload.package.knot(node+1).ms;
    const uint32_t wall=uint32_t(now-started_)-bias_;
    const uint32_t untilNode=wall>=nextNode?0:nextNode-wall;
    const uint32_t since=uint32_t(now-lastEvaluation_);
    // Avoid a tiny regular interval immediately before a saved node. Every
    // saved node still gets its own successful submission, in order.
    if(untilNode<2*samplePeriodMs && since+untilNode<2*samplePeriodMs)return untilNode;
    return std::min(untilNode,since>=samplePeriodMs?0:samplePeriodMs-since);
  }
  const char *plan(uint32_t now,const TrialProfile &profile) {
    candidate_=false;if(!moving()||nextDelay(now)>0)return nullptr;
    const uint32_t dt=uint32_t(now+lastLatency_-lastWrite_);if(!dt)return nullptr;
    if(dt>100)return "REPLAY_OVERRUN";
    const uint32_t wall=uint32_t(now-started_)-bias_;
    const uint32_t boundary=upload.package.knot(node+1).ms;
    planned_=std::min(wall,boundary);
    if(planned_<=elapsed)return nullptr;
    upload.package.sample(node,planned_,candidateQ,candidateV);
    const double seconds=double(dt)/1000;
    for(unsigned i=0;i<3;++i) {
      nextFiniteV_[i]=(double(candidateQ[i])-lastQ_[i])/seconds;
      if(std::fabs(nextFiniteV_[i])>profile.speed+replaySpeedTolerance)return "REPLAY_DISCRETE_SPEED";
      // Secant velocities live at interval midpoints, so use midpoint spacing.
      const double midpointSeconds=(double(dt)+lastDt_)/2000;
      if(haveFiniteV_&&std::fabs(nextFiniteV_[i]-finiteV_[i])/midpointSeconds>profile.acceleration+replayAccelerationTolerance)return "REPLAY_DISCRETE_ACCELERATION";
    }
    plannedEvaluation_=now;candidate_=true;return nullptr;
  }
  bool hasCandidate()const{return candidate_;}
  const char *accepted(uint32_t now,Controller &c,const TrialProfile &profile) {
    if(!candidate_)return nullptr;
    const uint32_t actualDt=uint32_t(now-lastWrite_);
    const char *timingError=nullptr;
    for(unsigned i=0;i<3;++i) {
      const double v=(double(candidateQ[i])-lastQ_[i])/(double(actualDt)/1000);
      if(std::fabs(v)>profile.speed+replaySpeedTolerance)timingError="REPLAY_COMMIT_SPEED";
      if(haveFiniteV_&&std::fabs(v-finiteV_[i])/((double(actualDt)+lastDt_)/2000)>profile.acceleration+replayAccelerationTolerance)
        timingError="REPLAY_COMMIT_ACCELERATION";
      nextFiniteV_[i]=v;
    }
    candidate_=false;elapsed=planned_;lastWrite_=now;lastEvaluation_=plannedEvaluation_;
    haveSample=true;calculationMs=plannedEvaluation_;commitMs=now;
    lastLatency_=uint32_t(now-plannedEvaluation_);
    if(elapsed==upload.package.knot(node+1).ms)bias_=uint32_t(plannedEvaluation_-started_)-elapsed;
    lastDt_=actualDt;haveFiniteV_=true;
    for(unsigned i=0;i<3;++i){lastQ_[i]=candidateQ[i];finiteV_[i]=nextFiniteV_[i];}
    if(elapsed==upload.package.knot(node+1).ms)++node;
    if(elapsed>=duration){phase=Phase::Releasing;c.replayOpen("REPLAY_COMPLETE",now);c.reason="REPLAY_RELEASING";}
    else phase=elapsed<upload.package.entry?Phase::Aligning:Phase::Running;
    return timingError;
  }
  void events(uint32_t now,Controller &c) {
    if(!active())return;
    const uint32_t wall=std::min(uint32_t(now-started_)-bias_,duration);
    while(eventIndex_<upload.package.events && upload.package.event(eventIndex_).ms<=wall) {
      const auto e=upload.package.event(eventIndex_++);
      if(e.kind==2){c.replayOpen(e.cycle?"REPLAY_OPEN":"REPLAY_COMPLETE",now);}
      else if(e.cycle>consumedCycle_) {consumedCycle_=e.cycle;c.replayClose(now);}
    }
  }
  void released(uint32_t now,Controller &c,const PoweredOutput &output,bool pca,bool committedThisLoop) {
    if(phase!=Phase::Releasing||!committedThisLoop||!pca||!output.enabled()||c.openReq<1||output.opening<1)return;
    phase=Phase::Completed;reason="REPLAY_COMPLETE";stopMs=now;haveStop=true;upload.revoke();saveTerminal();
    c.reason="REPLAY_COMPLETE";c.managementEvent("REPLAY_COMPLETED",now);
  }
 private:
  static constexpr uint32_t samplePeriodMs=40;
  static constexpr unsigned runCapacity=32;
  struct Used {char run[33]{},trajectory[33]{};}used_[runCapacity];unsigned usedCount_=0;
  struct Terminal {Phase phase=Phase::Idle;char trajectory[33]{},run[33]{};const char *reason=nullptr;
    uint32_t elapsed=0,duration=0,node=0,stop=0,heartbeat=0,calculation=0,commit=0;bool sampled=false;}terminal_;
  bool haveTerminal_=false,candidate_=false,haveFiniteV_=false;
  uint32_t started_=0,lastWrite_=0,lastEvaluation_=0,lastLatency_=0,lastLoop_=0,bias_=0,eventIndex_=0,consumedCycle_=0,ac_=0,bc_=0,boot_=0;
  uint32_t planned_=0,plannedEvaluation_=0,lastDt_=20;
  double lastQ_[3]{},finiteV_[3]{},nextFiniteV_[3]{};
  void saveTerminal(){haveTerminal_=true;terminal_.phase=phase;std::strcpy(terminal_.trajectory,trajectory);std::strcpy(terminal_.run,run);
    terminal_.reason=reason;terminal_.elapsed=elapsed;terminal_.duration=duration;terminal_.node=node;terminal_.stop=stopMs;
    terminal_.heartbeat=heartbeatMs;terminal_.calculation=calculationMs;terminal_.commit=commitMs;terminal_.sampled=haveSample;}
  void restoreTerminal(){if(!haveTerminal_){phase=Phase::Idle;trajectory[0]=run[0]=0;reason=nullptr;elapsed=duration=node=0;haveStop=false;return;}
    phase=terminal_.phase;std::strcpy(trajectory,terminal_.trajectory);std::strcpy(run,terminal_.run);reason=terminal_.reason;
    elapsed=terminal_.elapsed;duration=terminal_.duration;node=terminal_.node;stopMs=terminal_.stop;haveStop=true;
    heartbeatMs=terminal_.heartbeat;calculationMs=terminal_.calculation;commitMs=terminal_.commit;haveSample=terminal_.sampled;}
};
}
