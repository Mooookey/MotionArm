#pragma once
#include <MotionArmLink.h>
#include <cmath>
#include <cstring>
#include <cstdint>
#include "PoweredOutput.h"

// No Arduino or PWM dependency. All positions are software targets, not feedback.
namespace robot {
constexpr uint32_t gripLimitMs = 30000;
enum class GripState { OpenReady, Closing, Closed, Opening };
struct Event { uint32_t seq, timeMs; const char *code; };
class Controller {
 public:
  motionarm::Frame input{};
  bool haveInput = false, enabled = false, armed = false, hasReference = false, ambiguous = false;
  float qReq[3] = {0,45,45}, qOut[3] = {0,45,45}, velocity[3] = {};
  float reference[4] = {1,0,0,0}, rotation[3] = {}, openReq = 1, openOut = 1;
  const char *reason = "INITIALIZATION_REQUIRED", *fault = nullptr, *gripReason = nullptr;
  GripState gripState = GripState::OpenReady;
  uint32_t gripCycle = 0, gripStarted = 0, eventSeq = 0, dropped = 0, duplicates = 0, restarts = 0;
  uint32_t eventDrops = 0, outOfOrder = 0;
  bool trial = false, initializing = false, diagnosticActive = false;
  // Host controller defaults to B for legacy fixtures; robot setup selects CV.
  bool cvSource=false, cvEnabled=false, cvReady=false;
  uint32_t cvGeneration=0, cvStateId=0;
  const char *cvReason="DISABLED";
  const char *gripperSource() const { return cvSource ? "CV" : "B"; }
  bool selectGripperSource(bool cv,uint32_t now) {
    if(enabled||armed||diagnosticActive||openReq<1||openOut<1)return false;
    revokeCv("SOURCE_CHANGED",now);cvSource=cv;gripReady_=false;return true;
  }
  void revokeCv(const char *why,uint32_t now) {
    cvEnabled=cvReady=cvOpenConfirmed_=false;cvReason=why;
    if(cvSource)requestOpen(why,now);
  }
  bool enableCv(uint32_t generation,uint32_t now) {
    if(!cvSource||!enabled||initializing||diagnosticActive||fault||!valid(now)||
        openReq<1||openOut<1||!generation||!motionarm::newer(generation,cvGeneration))return false;
    cvGeneration=generation;cvStateId=0;cvSample_=0;cvHaveSample_=false;
    cvEnabled=true;cvReady=cvOpenConfirmed_=false;cvAt_=now;cvGesture_=0;cvReason="WAIT_OPEN";return true;
  }
  bool receiveCv(uint32_t generation,uint32_t sample,uint32_t state,unsigned gesture,uint32_t age,uint32_t now) {
    serviceDeadline(now);
    if(!cvSource||!cvEnabled||generation!=cvGeneration||!enabled||!valid(now)||fault||
        gesture>2||age>250||(cvHaveSample_&&!motionarm::newer(sample,cvSample_)))return false;
    if(state!=cvStateId && !motionarm::newer(state,cvStateId))return false;
    if(state==cvStateId && gesture!=cvGesture_)return false;
    const bool changed=state!=cvStateId;
    cvHaveSample_=true;cvSample_=sample;cvAt_=now-age;
    cvStateId=state;cvGesture_=gesture;
    if(gesture==1) {
      requestOpen("CV_OPEN",now);
      if(changed)cvOpenConfirmed_=true;
      if(cvOpenConfirmed_&&gripState==GripState::OpenReady&&openOut>=1) {
        cvReady=true;gripReady_=true;cvReason="READY";
      }
    } else if(gesture==2&&changed) {
      if(cvReady&&gripState==GripState::OpenReady&&openOut>=1) {
        gripReady_=true;closeGrip(now);cvReady=cvOpenConfirmed_=false;cvReason="CLOSED";
      } else cvReason="WAIT_OPEN";
    }
    return true;
  }
  float low[3] = {-45,0,0}, high[3] = {45,60,60}, speeds[3] = {20,15,15};
  float acceleration = 60, gripRate = 5, deadzone=5;
  float startup[3]={0,45,45};
  int8_t jointSigns[2]={1,-1}; // Preserve virtual/no-power v3 defaults.
  void configureTrial(const TrialProfile &profile) {
    trial=true;trialProfile_=&profile;
    for(unsigned i=0;i<3;++i){low[i]=profile.low[i];high[i]=profile.high[i];speeds[i]=profile.speed;startup[i]=profile.startup[i];}
    acceleration=profile.acceleration;gripRate=profile.gripRate;deadzone=profile.deadzone;
    for(unsigned i=0;i<2;++i)jointSigns[i]=profile.jointSigns[i];
  }
  void managementEvent(const char *code,uint32_t now) { event(code,now); }
  bool replayClose(uint32_t now) {
    serviceDeadline(now);
    if(!gripCanClose()){event("GRIPPER_CLOSE_BLOCKED",now);return false;}
    closeGrip(now);gripDeadlineMs_=5000;return true;
  }
  void replayOpen(const char *why,uint32_t now) { requestOpen(why,now); }
  void seedStartupOutput() {
    for(unsigned i=0;i<3;++i)qReq[i]=qOut[i]=startup[i];
    for(float &v:velocity)v=0;
    openReq=openOut=1;gripState=GripState::OpenReady;gripReady_=false;
  }
  bool testJoint(unsigned axis,float offset,uint32_t now) {
    if (!trial || !trialProfile_ || !trialProfile_->permitsDiagnostic(axis,offset) ||
        enabled || armed || diagnosticActive || fault || !valid(now) || openOut<1) return false;
    const float target=startup[axis]+offset;
    if(target<low[axis] || target>high[axis])return false;
    stop("DIAGNOSTIC",now);
    qReq[axis]=target;diagnosticActive=true;reason="DIAGNOSTIC";
    lastTick_=now;haveTick_=true;event("JOINT_TEST",now);return true;
  }

  uint32_t ageMs(uint32_t now) const {
    if (!haveInput) return UINT32_MAX;
    // Unsigned elapsed supports the real millis wrap. The sketch refreshes now
    // after reading its mailbox; never interpret an arbitrarily old arrival as
    // a future timestamp with zero age.
    const uint32_t elapsed=uint32_t(now-arrived_);
    const uint64_t age = uint64_t(input.ageMs) + elapsed;
    return age > UINT32_MAX ? UINT32_MAX : uint32_t(age);
  }
  bool valid(uint32_t now) const {
    return haveInput && !inputTimedOut_ && (input.flags & (motionarm::imuValid | motionarm::buttonsPrimed)) ==
      (motionarm::imuValid | motionarm::buttonsPrimed) && input.who == 0x68 &&
      input.calibrationSamples == 250 && input.rejection == 0 && ageMs(now) < motionarm::timeoutMs && quaternionValid_;
  }
  bool canEnable(uint32_t now) const {
    return !fault && canEnableInput(now);
  }
  // Allows the management UI to offer an explicit retry after the outer PCA
  // health check succeeds. initialize itself still rejects a latched fault.
  bool canEnableInput(uint32_t now) const {
    if (armed || !valid(now) || (input.flags & (motionarm::buttonA | motionarm::buttonB)) ||
        gripState != GripState::OpenReady || !gripReady_ || stableCount_ < 2) return false;
    const uint8_t start = recentStart(now);
    if (start >= stableCount_ || uint32_t(stable_[stableCount_-1].ms - stable_[start].ms) < 480) return false;
    for (uint8_t i = start; i < stableCount_; ++i) {
      if (i > start && uint32_t(stable_[i].ms - stable_[i-1].ms) > 100) return false;
      for (uint8_t j = i + 1; j < stableCount_; ++j)
        if (distance(stable_[i].q, stable_[j].q) > 3.0001f) return false;
    }
    return true;
  }
  bool initialize(uint32_t now) {
    serviceDeadline(now);
    if (!canEnable(now)) return false;
    float sum[4] = {};
    const uint8_t start = recentStart(now);
    for (uint8_t i = start; i < stableCount_; ++i) {
      const float sign = dot(stable_[start].q, stable_[i].q) < 0 ? -1 : 1;
      for (uint8_t a = 0; a < 4; ++a) sum[a] += sign * stable_[i].q[a];
    }
    normalize(sum); std::memcpy(reference, sum, sizeof(reference));
    hasReference = enabled = true; armed = ambiguous = false;
    for(unsigned i=0;i<3;++i)qReq[i]=startup[i];
    if(!trial)for(unsigned i=0;i<3;++i)qOut[i]=startup[i];
    initializing=trial && (std::fabs(qOut[0]-startup[0])>.001f || std::fabs(qOut[1]-startup[1])>.001f || std::fabs(qOut[2]-startup[2])>.001f);
    diagnosticActive=false;
    for (float &v : velocity) v = 0;
    openReq = 1;if(!trial)openOut=1;gripState = GripState::OpenReady; gripReady_ = true;
    baselineA_ = input.ac; baselineB_ = input.bc;
    lastTick_ = now; haveTick_ = true; reason = initializing ? "INITIALIZING" : "INITIALIZED_PAUSED";
    updateRotation(); event("INITIALIZE", now); return true;
  }
  void stop(const char *why, uint32_t now) {
    const bool changed = enabled || armed || hasReference || std::strcmp(reason, why) != 0;
    freeze(); enabled = false; hasReference = false; ambiguous = false;initializing=diagnosticActive=false;
    reason = why;
    revokeCv(why,now);
    if (changed) stableCount_ = 0;
    requestOpen(why, now);
    if (changed) event(why, now);
  }
  void setFault(const char *why, uint32_t now) { fault = why; stop(why, now); }
  void clearFault(uint32_t now) {
    if (!fault) return;
    fault = nullptr; reason = "FAULT_CLEARED_REINITIALIZE"; event(reason, now);
  }
  bool receive(const motionarm::Frame &frame, uint32_t arrived, uint32_t now) {
    serviceDeadline(now);
    const bool restart = !haveInput || input.boot != frame.boot;
    if (haveInput && !restart) {
      if (frame.seq == input.seq) { ++duplicates; return false; }
      if (!motionarm::newer(frame.seq, input.seq) || !motionarm::newer(frame.uptime, input.uptime)) {
        ++outOfOrder; return false;
      }
    }
    if (haveInput && restart && retired(frame.boot)) { ++outOfOrder; return false; }
    const bool lost = haveInput && !valid(now);
    const motionarm::Frame old = input;
    const uint32_t oldArrival = arrived_;
    if (restart) {
      if (haveInput) { rememberBoot(input.boot); ++restarts; }
      stop("WEARABLE_RESTART", now);
    } else dropped += uint32_t(frame.seq - input.seq) - 1;
    input = frame; haveInput = true; arrived_ = arrived;
    quaternionValid_ = normalizeInput();
    inputTimedOut_ = false; // Only an accepted new sequence may clear timeout.
    if (lost || !valid(now)) stop("INPUT_INVALID", now);
    const bool still = valid(now) && !(input.flags & (motionarm::buttonA | motionarm::buttonB)) &&
      std::sqrt(input.gyroDps[0]*input.gyroDps[0]+input.gyroDps[1]*input.gyroDps[1]+input.gyroDps[2]*input.gyroDps[2]) < 5;
    if (!still || restart || lost || (!restart && uint32_t(arrived - oldArrival) > 100)) stableCount_ = 0;
    if (still) addStable(arrived);
    const uint32_t da = input.ac - baselineA_, db = input.bc - baselineB_;
    baselineA_ = input.ac; baselineB_ = input.bc;
    // Counters are part of the session even while paused/uninitialized. Never
    // let a diagnostic/prepared lease survive a backward counter in one boot.
    if(!restart && (da>=0x80000000UL || db>=0x80000000UL)) {
      input.flags &= ~motionarm::imuValid;stop("BUTTON_COUNTER_INVALID",now);return true;
    }
    // Release rearming is allowed after STOP as well: it never reenables follow.
    if (valid(now) && gripState == GripState::OpenReady && !gripReady_ &&
        !(input.flags & motionarm::buttonB) && db == 0) gripReady_ = true;
    if (!enabled || restart || lost || !valid(now)) return true;
    trackWrist(old.q, now);
    if (!cvSource) {
    if (db > 1) { requestOpen("BUTTON_EVENTS_COALESCED", now); event("BUTTON_EVENTS_COALESCED", now); }
    else if (!(input.flags & motionarm::buttonB)) requestOpen("B_RELEASE", now);
    else if (db == 1 && !(old.flags & motionarm::buttonB)) closeGrip(now);
    }
    if ((da & 1) && !initializing) {
      if (armed) { freeze(); reason = "A_PAUSED"; event("PAUSE", now); }
      else { armed = true; reason = "FOLLOWING"; event("RUN", now); }
    }
    if (armed && !ambiguous) mapRequests();
    return true;
  }
  void tick(uint32_t now, bool advanceOutputs=true) {
    serviceDeadline(now);
    if(haveInput && ageMs(now)>=motionarm::timeoutMs)inputTimedOut_=true;
    const uint32_t elapsed = haveTick_ ? uint32_t(now - lastTick_) : 0;
    if ((enabled || diagnosticActive) && !valid(now)) stop("INPUT_TIMEOUT", now);
    if (!haveTick_) { lastTick_ = now; haveTick_ = true; return; }
    if (elapsed < 20) return;
    lastTick_ = now;
    if(!advanceOutputs)return;
    if ((enabled || diagnosticActive) && elapsed > 100) {
      freeze(); initializing=diagnosticActive=false;reason = "CONTROL_OVERRUN"; requestOpen(reason, now); event(reason, now);
    }
    const float dt = float(elapsed > 50 ? 50 : elapsed) / 1000;
    if (((enabled && (armed || initializing) && !ambiguous) || diagnosticActive) && !fault) {
      for(unsigned i=0;i<3;++i) slew(qOut[i],qReq[i],velocity[i],low[i],high[i],speeds[i],acceleration,dt);
      if(initializing || diagnosticActive) {
        bool reached=true;for(unsigned i=0;i<3;++i)if(std::fabs(qOut[i]-qReq[i])>.001f)reached=false;
        if(reached){for(float &v:velocity)v=0;initializing=diagnosticActive=false;
          reason=enabled?"INITIALIZED_PAUSED":"DIAGNOSTIC_COMPLETE";event(reason,now);}
      }
    }
    // Release advances regardless of following, control ownership or faults.
    openOut += clamp(openReq-openOut, -dt*gripRate, dt*gripRate);
    if (openOut >= 1-1e-6f) {
      openOut = 1;
      if (gripState == GripState::Opening) {
        gripState = GripState::OpenReady; gripReady_ = false; event("GRIPPER_OPEN_TARGET", now);
      }
    } else if (openOut <= 1e-6f) {
      openOut = 0; if (gripState == GripState::Closing) gripState = GripState::Closed;
    }
  }
  uint32_t gripElapsedMs(uint32_t now) const {
    if (!haveGripCycle_) return 0;
    const uint32_t elapsed = uint32_t(now - gripStarted);
    return elapsed > gripLimitMs ? gripLimitMs : elapsed;
  }
  uint32_t gripRemainingMs(uint32_t now) const {
    return gripState == GripState::Closing || gripState == GripState::Closed ? gripLimitMs - gripElapsedMs(now) : 0;
  }
  bool gripCanClose() const { return gripState == GripState::OpenReady && gripReady_; }
  const char *gripStateName() const {
    switch (gripState) { case GripState::Closing:return "CLOSING"; case GripState::Closed:return "CLOSED";
      case GripState::Opening:return "OPENING"; default:return "OPEN_READY"; }
  }
  bool takeEvent(Event &out) {
    if (!eventCount_) return false;
    out = events_[eventRead_]; eventRead_ = (eventRead_+1)%eventCapacity; --eventCount_; return true;
  }
 private:
  const TrialProfile *trialProfile_=nullptr;
  static constexpr uint8_t stableCapacity = 24, eventCapacity = 16;
  struct Sample { uint32_t ms; float q[4]; };
  Sample stable_[stableCapacity]{};
  Event events_[eventCapacity]{};
  uint8_t stableCount_ = 0, eventRead_ = 0, eventCount_ = 0;
  uint32_t arrived_ = 0, lastTick_ = 0, baselineA_ = 0, baselineB_ = 0;
  uint32_t gripDeadlineMs_=gripLimitMs;
  uint32_t cvSample_=0, cvAt_=0;
  bool cvHaveSample_=false, cvOpenConfirmed_=false;
  unsigned cvGesture_=0;
  bool inputTimedOut_ = false;
  uint32_t retiredBoots_[8]{};
  uint8_t retiredIndex_ = 0;
  bool quaternionValid_ = false, haveTick_ = false, gripReady_ = true, haveGripCycle_ = false;
  static float clamp(float v,float a,float b) { return std::fmin(b,std::fmax(a,v)); }
  static float dot(const float *a,const float *b) { float v=0;for(int i=0;i<4;++i)v+=a[i]*b[i];return v; }
  static bool normalize(float *q) {
    const float norm=std::sqrt(dot(q,q)); if (!std::isfinite(norm)||norm<1e-8f)return false;
    for(int i=0;i<4;++i)q[i]/=norm;
    return true;
  }
  bool normalizeInput() {
    const float norm=std::sqrt(dot(input.q,input.q));
    for (float v : input.gyroDps) if (!motionarm::scalar(v,-2031,2031)) return false;
    for (float v : input.accelG) if (!motionarm::scalar(v,-4,4)) return false;
    return std::isfinite(norm) && std::fabs(norm-1)<=.010001f && normalize(input.q);
  }
  static void multiply(const float *a,const float *b,float *q) {
    q[0]=a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3];
    q[1]=a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2];
    q[2]=a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1];
    q[3]=a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0];
  }
  static void relative(const float *a,const float *b,float *q) {
    const float inverse[4]={a[0],-a[1],-a[2],-a[3]}; multiply(inverse,b,q);normalize(q);
  }
  static float distance(const float *a,const float *b) {
    float q[4];relative(a,b,q);return 114.591559f*std::atan2(std::sqrt(q[1]*q[1]+q[2]*q[2]+q[3]*q[3]),std::fabs(q[0]));
  }
  uint8_t recentStart(uint32_t now) const {
    uint8_t i=0;while(i<stableCount_&&uint32_t(now-stable_[i].ms)>650)++i;return i;
  }
  void addStable(uint32_t ms) {
    uint8_t first=recentStart(ms);
    if(first){for(uint8_t i=first;i<stableCount_;++i)stable_[i-first]=stable_[i];stableCount_-=first;}
    if(stableCount_==stableCapacity){for(uint8_t i=1;i<stableCount_;++i)stable_[i-1]=stable_[i];--stableCount_;}
    stable_[stableCount_].ms=ms;std::memcpy(stable_[stableCount_++].q,input.q,sizeof(input.q));
  }
  void event(const char *code,uint32_t now) {
    if(eventCount_==eventCapacity){eventRead_=(eventRead_+1)%eventCapacity;--eventCount_;++eventDrops;}
    events_[(eventRead_+eventCount_)%eventCapacity]={++eventSeq,now,code};++eventCount_;
  }
  void freeze() { for(int i=0;i<3;++i){qReq[i]=qOut[i];velocity[i]=0;}armed=false; }
  bool retired(uint32_t boot) const { for(uint32_t v:retiredBoots_)if(v==boot)return true;return false; }
  void rememberBoot(uint32_t boot) { retiredBoots_[retiredIndex_++%8]=boot; }
  void requestOpen(const char *why,uint32_t now) {
    const bool closing=gripState==GripState::Closing||gripState==GripState::Closed;
    const bool change=openReq!=1||openOut<1;
    openReq=1;
    if(change){gripState=GripState::Opening;gripReady_=false;}
    if(closing){gripReason=why;event("GRIPPER_AUTO_OPEN",now);}
  }
  void serviceDeadline(uint32_t now) {
    if(cvEnabled&&uint32_t(now-cvAt_)>=1000)revokeCv("CV_STALE",now);
    if((gripState==GripState::Closing||gripState==GripState::Closed)&&uint32_t(now-gripStarted)>=gripDeadlineMs_)
    { requestOpen("GRIPPER_TIMEOUT",now);
      cvReady=cvOpenConfirmed_=false;if(cvSource)cvReason="GRIPPER_TIMEOUT";
    }
  }
  void closeGrip(uint32_t now) {
    if(gripState!=GripState::OpenReady||!gripReady_){event("GRIPPER_CLOSE_BLOCKED",now);return;}
    gripDeadlineMs_=gripLimitMs;openReq=0;gripStarted=now;++gripCycle;haveGripCycle_=true;
    gripState=GripState::Closing;gripReady_=false;gripReason=nullptr;event("GRIPPER_CLOSE",now);
  }
  void updateRotation() {
    if(!hasReference)return;
    float q[4];relative(reference,input.q,q);
    const float wrist[3]={-q[2],q[1],q[3]};
    const float sign=q[0]<0?-1:1;
    const float length=std::sqrt(wrist[0]*wrist[0]+wrist[1]*wrist[1]+wrist[2]*wrist[2]);
    const float scale=length>1e-8f?114.591559f*std::atan2(length,std::fabs(q[0]))/length:114.591559f;
    for(int i=0;i<3;++i)rotation[i]=wrist[i]*sign*scale;
  }
  void trackWrist(const float *old,uint32_t now) {
    float previous[4],current[4];relative(reference,old,previous);relative(reference,input.q,current);
    if(dot(previous,current)<0)for(float &v:current)v=-v;
    const float angle=distance(reference,input.q);
    const bool crossed=previous[0]*current[0]<0;
    if((angle>=174.9999f||crossed)&&!ambiguous){
      const bool wasArmed=armed;freeze();armed=wasArmed;ambiguous=true;reason="ANGLE_AMBIGUOUS";event(reason,now);
    } else if(ambiguous&&angle<=90.0001f){ambiguous=false;reason=armed?"FOLLOWING":"INITIALIZED_PAUSED";event("ANGLE_RECOVERED",now);}
    updateRotation();
  }
  void mapRequests() {
    const float roll=jointSigns[0]*std::copysign(std::fmax(0.0f,std::fabs(rotation[0])-deadzone),rotation[0]);
    const float pitch=jointSigns[1]*std::copysign(std::fmax(0.0f,std::fabs(rotation[1])-deadzone),rotation[1]);
    qReq[0]=clamp(startup[0]+roll,low[0],high[0]);qReq[1]=clamp(startup[1]+pitch,low[1],high[1]);qReq[2]=clamp(startup[2]+pitch,low[2],high[2]);
  }
  static void slew(float &current,float requested,float &v,float low,float high,float speed,float accel,float dt) {
    const float error=requested-current;
    const float desired=std::copysign(std::fmin(speed,std::sqrt(2*accel*std::fabs(error))),error);
    v+=clamp(desired-v,-accel*dt,accel*dt);
    const float movement=v*dt;
    current=error*movement>=0&&std::fabs(movement)>=std::fabs(error)?requested:clamp(current+movement,low,high);
    if((current<=low&&v<0)||(current>=high&&v>0))v=0;
  }
};
}  // namespace robot
