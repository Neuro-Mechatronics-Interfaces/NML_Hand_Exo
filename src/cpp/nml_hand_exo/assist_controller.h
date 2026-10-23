#ifndef NML_ASSIST_CONTROLLER_H
#define NML_ASSIST_CONTROLLER_H
#include <math.h>
#include <stdint.h>

enum AssistReason : uint8_t {
  ASSIST_REASON_NONE = 0,
  ASSIST_REASON_OFF = 1,
  ASSIST_REASON_STOPPED = 2,
  ASSIST_REASON_FEEDBACK_INVALID = 3,
  ASSIST_REASON_FEEDBACK_STALE = 4,
  ASSIST_REASON_SPEED_LIMIT = 5,
  ASSIST_REASON_TRACKING_ERROR = 6,
  ASSIST_REASON_CURRENT_LIMIT = 7,
  ASSIST_REASON_CALIBRATION_MOVING = 8,
  ASSIST_REASON_INSUFFICIENT_CURRENT_HEADROOM = 9,
  ASSIST_REASON_CALIBRATION_BUSY = 10,
  ASSIST_REASON_REQUIRES_CURRENT_POSITION = 11,
  ASSIST_REASON_INVALID_TARGETS = 12,
  ASSIST_REASON_UNKNOWN_MOTOR = 13,
  ASSIST_REASON_DUPLICATE_MOTOR = 14,
  ASSIST_REASON_NOT_CONFIGURED = 15,
  ASSIST_REASON_POSITION_HOLD_ACTIVE = 16,
  ASSIST_REASON_MOTOR_CURRENT_LIMIT = 17,
  ASSIST_REASON_UNSELECTED_MOTOR_ENABLED = 18,
  ASSIST_REASON_CURRENT_BUDGET = 19,
  ASSIST_REASON_FEEDBACK_OR_TORQUE_READ = 20,
  ASSIST_REASON_NOT_SETTLED = 21,
  ASSIST_REASON_STORED_LIMIT = 22,
  ASSIST_REASON_OPERATING_MODE_READ = 23,
  ASSIST_REASON_MOTOR_REQUIRES_CURRENT_POSITION = 24,
  ASSIST_REASON_UNSUPPORTED_DRIVE_MODE = 25,
  ASSIST_REASON_UNSELECTED_TORQUE_READ = 26,
  ASSIST_REASON_CALIBRATING = 27,
  ASSIST_REASON_START_TORQUE_OFF_FAILED = 28,
  ASSIST_REASON_START_POSE_CHANGED = 29,
  ASSIST_REASON_START_WRITE_FAILED = 30,
  ASSIST_REASON_HEARTBEAT_TIMEOUT = 31,
  ASSIST_REASON_START_TORQUE_ON_FAILED = 32,
  ASSIST_REASON_ACTIVE = 33,
  ASSIST_REASON_TORQUE_OFF_UNCONFIRMED = 34,
  ASSIST_REASON_STOP_RETRIED = 35,
  ASSIST_REASON_MODE_CHANGED = 36,
  ASSIST_REASON_CALIBRATION_TIMEOUT = 37,
  ASSIST_REASON_DISABLED = 38,
  ASSIST_REASON_NO_TARGETS = 39,
  ASSIST_REASON_FEEDBACK_READ = 40,
  ASSIST_REASON_GOAL_WRITE_OR_LIMIT = 41,
  ASSIST_REASON_READY = 42,
  ASSIST_REASON_UNKNOWN = 43,
  ASSIST_REASON_EXTERNAL_STOP = 44,
};

// Keep these values stable: they are part of the ASCII/protobuf status
// contract and must continue to match exo_usb.proto::AssistState.
enum AssistState : uint8_t {
  ASSIST_STATE_OFF = 0,
  ASSIST_STATE_CALIBRATING = 1,
  ASSIST_STATE_READY = 2,
  ASSIST_STATE_ACTIVE = 3,
  ASSIST_STATE_STOP_FAULT = 4,
};

inline const char* assistReasonName(AssistReason reason) {
  switch (reason) {
    case ASSIST_REASON_NONE: return "none";
    case ASSIST_REASON_OFF: return "off";
    case ASSIST_REASON_STOPPED: return "stopped";
    case ASSIST_REASON_FEEDBACK_INVALID: return "feedback_invalid";
    case ASSIST_REASON_FEEDBACK_STALE: return "feedback_stale";
    case ASSIST_REASON_SPEED_LIMIT: return "speed_limit";
    case ASSIST_REASON_TRACKING_ERROR: return "tracking_error";
    case ASSIST_REASON_CURRENT_LIMIT: return "current_limit";
    case ASSIST_REASON_CALIBRATION_MOVING: return "calibration_moving";
    case ASSIST_REASON_INSUFFICIENT_CURRENT_HEADROOM: return "insufficient_current_headroom";
    case ASSIST_REASON_CALIBRATION_BUSY: return "calibration_busy";
    case ASSIST_REASON_REQUIRES_CURRENT_POSITION: return "requires_current_position";
    case ASSIST_REASON_INVALID_TARGETS: return "invalid_targets";
    case ASSIST_REASON_UNKNOWN_MOTOR: return "unknown_motor";
    case ASSIST_REASON_DUPLICATE_MOTOR: return "duplicate_motor";
    case ASSIST_REASON_NOT_CONFIGURED: return "not_configured";
    case ASSIST_REASON_POSITION_HOLD_ACTIVE: return "position_hold_active";
    case ASSIST_REASON_MOTOR_CURRENT_LIMIT: return "motor_current_limit";
    case ASSIST_REASON_UNSELECTED_MOTOR_ENABLED: return "unselected_motor_enabled";
    case ASSIST_REASON_CURRENT_BUDGET: return "current_budget";
    case ASSIST_REASON_FEEDBACK_OR_TORQUE_READ: return "feedback_or_torque_read";
    case ASSIST_REASON_NOT_SETTLED: return "not_settled";
    case ASSIST_REASON_STORED_LIMIT: return "stored_limit";
    case ASSIST_REASON_OPERATING_MODE_READ: return "operating_mode_read";
    case ASSIST_REASON_MOTOR_REQUIRES_CURRENT_POSITION: return "motor_requires_current_position";
    case ASSIST_REASON_UNSUPPORTED_DRIVE_MODE: return "unsupported_drive_mode";
    case ASSIST_REASON_UNSELECTED_TORQUE_READ: return "unselected_torque_read";
    case ASSIST_REASON_CALIBRATING: return "calibrating";
    case ASSIST_REASON_START_TORQUE_OFF_FAILED: return "start_torque_off_failed";
    case ASSIST_REASON_START_POSE_CHANGED: return "start_pose_changed";
    case ASSIST_REASON_START_WRITE_FAILED: return "start_write_failed";
    case ASSIST_REASON_HEARTBEAT_TIMEOUT: return "heartbeat_timeout";
    case ASSIST_REASON_START_TORQUE_ON_FAILED: return "start_torque_on_failed";
    case ASSIST_REASON_ACTIVE: return "active";
    case ASSIST_REASON_TORQUE_OFF_UNCONFIRMED: return "torque_off_unconfirmed";
    case ASSIST_REASON_STOP_RETRIED: return "stop_retried";
    case ASSIST_REASON_MODE_CHANGED: return "mode_changed";
    case ASSIST_REASON_CALIBRATION_TIMEOUT: return "calibration_timeout";
    case ASSIST_REASON_DISABLED: return "disabled";
    case ASSIST_REASON_NO_TARGETS: return "no_targets";
    case ASSIST_REASON_FEEDBACK_READ: return "feedback_read";
    case ASSIST_REASON_GOAL_WRITE_OR_LIMIT: return "goal_write_or_limit";
    case ASSIST_REASON_READY: return "ready";
    case ASSIST_REASON_UNKNOWN: return "unknown";
    case ASSIST_REASON_EXTERNAL_STOP: return "external_stop";
  }
  return "unknown";
}

// Transport-independent numeric snapshot; serializing it never touches the bus.
struct AssistJointStatus {
  uint8_t id = 0;
  uint16_t samples = 0, steps = 0;
  float bias_mA = 0, noise_mA = 0, deadzone_mA = 0, effort_mA = 0;
  float deflection_deg = 0, angle = 0, goal = 0;
  bool moving = false;
  float secondary_goal = 0, intent_deg_s = 0, lead_deg = 0;
  bool rearm_blocked = false;
  uint32_t age_ms = 0;
  float current_cap_mA = 0;
  uint16_t position_p = 0, position_d = 0;
};
struct AssistStatusSnapshot {
  AssistState state = ASSIST_STATE_OFF;
  uint8_t count = 0;
  AssistReason reason = ASSIST_REASON_OFF;
  int reject_id = -1;
  float reject_angle_deg = NAN, reject_velocity_deg_s = NAN;
  uint16_t total_current_budget_mA = 0;
  float settle_velocity_limit_deg_s = 1.0f;
  float settle_pose_drift_deg = .3f;
  float intent_detect_delay_s = .03f;
  AssistJointStatus joints[18];
};

// Largest contiguous block used by assist: profiles + goal (108..119).
struct AssistRegisterBlock { uint8_t bytes[12] = {}; };
struct AssistFeedback { float angle = 0, velocity = 0, current = 0; };

// Raw multi-turn encoder degrees and measured mA. Secondary-goal defaults
// mirror the simulator; physical observer terms require hardware identification.
struct AssistJoint {
  static constexpr float kTorqueConstant = .00115f;
  static constexpr unsigned kSamples = 50;
  // Assist uses a deliberately compliant position loop.  Keep this lower
  // than the normal position-control tuning so the moving secondary goal
  // does not feel unnecessarily stiff.
  static constexpr uint16_t kAssistPositionP = 220;
  static constexpr uint16_t kAssistPositionI = 0;
  static constexpr uint16_t kAssistPositionD = 600;
  static constexpr uint16_t kAssistPositionPMin = 1;
  static constexpr uint16_t kAssistPositionPMax = 16383;
  static constexpr uint16_t kAssistPositionDMin = 0;
  static constexpr uint16_t kAssistPositionDMax = 16383;
  // Keep a useful positional error for the Dynamixel position loop, while
  // smoothing the emitted goal's velocity and acceleration. The lead is an
  // intentional compliant push; the trajectory limits prevent it from being
  // presented as a sequence of abrupt 20 ms target jumps.
  static constexpr float kAssistLeadMaxDeg = 12.0f;
  static constexpr float kAssistTargetSlewDegS = 8.0f;
  static constexpr float kAssistTargetAccelDegS2 = 32.0f;
  // Shared activation/re-arm dwell. Keep the stall dwell separate below so
  // a slow joint is not declared stalled merely because intent is brief.
  static constexpr float kAssistIntentDetectDelayS = .03f;
  static constexpr uint32_t kAssistServicePeriodMs = 10;
  // On release, preserve a small fraction of the achieved lead instead of
  // driving the stale emitted goal back through the captured pose.
  static constexpr float kAssistReleaseLeadScale = .25f;
  // Store the configured threshold in mA because the controller and noise
  // deadzone are electrical quantities; 0.0025 N m is about 2.17 mA at the
  // nominal torque constant. The effort signal is detrended first, then
  // passed through a One-Euro filter before it reaches the intent gate.
  static constexpr float kEffortFilterMinCutoffHz = 12.0f;
  static constexpr float kEffortFilterDerivativeCutoffHz = 12.0f;
  static constexpr float kEffortFilterBeta = .02f;
  static constexpr float kMinimumDeadzoneMa = 1.0f;
  float threshold = .0025f/kTorqueConstant, gain = 100*kTorqueConstant, currentCap = 300;
  float inertia = 0, viscous = 0, coulomb = 0;
  // This observer runs for telemetry even when Torque Assist is off.  Its
  // bias is learned only during quiet, powered operation; disabled motors
  // ignore the present-current register and contribute motion-inferred torque
  // only.
  static constexpr float kTelemetryBiasTau = 5.0f;
  static constexpr uint32_t kTelemetryFreshMs = 2000;
  float telemetryBias = 0, telemetryEffort = 0, telemetryPreviousVelocity = 0;
  float telemetryFilterDerivative = 0, telemetryFilterInput = 0;
  bool telemetryFilterValid = false;
  bool telemetryValid = false;
  uint32_t telemetryLastSample = 0;
  float intentCap = .25f/kTorqueConstant;
  float leadMax = kAssistLeadMaxDeg, leadRate = 24,
        detectDelay = kAssistIntentDetectDelayS;
  float stallVelocity = 1, stallDelay = .50f;
  float speedLimit = 71, trackingLimit = 64;
  float targetSlewDegS = kAssistTargetSlewDegS;
  uint16_t positionP = kAssistPositionP;
  uint16_t positionI = kAssistPositionI;
  uint16_t positionD = kAssistPositionD;
  float hardMin = 0, hardMax = 0;
  bool configured = false, selected = false, calibrated = false, moving = false;
  bool rearmBlocked = false;
  float bias = 0, m2 = 0, noise = 0, biasAngle = 0, biasError = 0;
  float effortFilterDerivative = 0, effortFilterInput = 0;
  bool effortFilterValid = false;
  float goal = 0, secondaryGoal = 0, intentVelocity = 0, lead = 0, capture = 0;
  float releaseLead = 0;
  bool goalReanchorPending = false;
  float targetVelocityDegS = 0;
  float angle = 0, effort = 0, deflection = 0, estimate = 0;
  float intentTimer = 0, releaseTimer = 0, stallTimer = 0;
  int8_t direction = 0;
  bool measuredValid = false;
  float measuredCurrent = 0, measuredVelocity = 0;
  uint64_t measuredUtc = 0;
  uint16_t samples = 0, steps = 0; // steps counts activation episodes in v2
  uint32_t lastSample = 0, phaseStart = 0;
  uint16_t collectionSettleMs = 500;

  static float bound(float x, float lo, float hi) { return fminf(hi, fmaxf(lo, x)); }
  static int8_t sign(float x) { return x > 0 ? 1 : x < 0 ? -1 : 0; }
  void begin(float position, uint32_t now) {
    selected = true; calibrated = moving = measuredValid = rearmBlocked = false;
    bias = m2 = noise = biasError = effort = deflection = estimate = 0;
    effortFilterDerivative = effortFilterInput = 0; effortFilterValid = false;
    intentVelocity = lead = intentTimer = releaseTimer = stallTimer = releaseLead = 0;
    goalReanchorPending = false; direction = 0;
    targetVelocityDegS = 0;
    measuredVelocity = 0;
    samples = steps = 0; goal = secondaryGoal = capture = angle = biasAngle = position;
    phaseStart = lastSample = now;
  }
  float deadzone() const {
    return fmaxf(threshold, fmaxf(kMinimumDeadzoneMa, 3*noise));
  }

  static float oneEuroAlpha(float cutoffHz, float dt) {
    const float cutoff = fmaxf(.001f, cutoffHz);
    const float tau = 1.0f/(2.0f*3.14159265359f*cutoff);
    return dt/(tau+dt);
  }

  static float oneEuroFilter(float input, float dt, float& filtered,
                             float& derivative, float& previousInput,
                             bool& valid) {
    if (!valid || dt <= 0) {
      filtered = previousInput = input;
      derivative = 0;
      valid = true;
      return filtered;
    }
    const float rawDerivative = (input-previousInput)/dt;
    const float derivativeAlpha = oneEuroAlpha(kEffortFilterDerivativeCutoffHz, dt);
    derivative += derivativeAlpha*(rawDerivative-derivative);
    const float cutoff = kEffortFilterMinCutoffHz +
                         kEffortFilterBeta*fabsf(derivative);
    filtered += oneEuroAlpha(cutoff, dt)*(input-filtered);
    previousInput = input;
    return filtered;
  }
  void releaseAt(float q) {
    moving = false; rearmBlocked = true; capture = q;
    intentVelocity = intentTimer = releaseTimer = stallTimer = 0;
    targetVelocityDegS = 0;
    // Re-anchor to the captured pose plus a small amount of the achieved lead.
    // This avoids sending the previous emitted goal backward through the pose
    // when effort releases or the joint stalls.
    releaseLead = direction * fminf(leadMax, fabsf(lead)*kAssistReleaseLeadScale);
    secondaryGoal = bound(q+releaseLead-direction*lead, hardMin, hardMax);
    goalReanchorPending = true;
  }
  void updateIntent(float q, float velocity, float dt) {
    const float intent = bound(effort, -intentCap, intentCap);
    const float magnitude = fabsf(intent), thresholdMa = deadzone();
    // The deadzone is an activation gate and a true zero-assist region. Once
    // active, only effort above the effective (noise-aware) deadzone drives
    // the requested velocity, so assistance ramps continuously from zero.
    const float suprathreshold = fmaxf(0, magnitude-thresholdMa);
    const float effectiveIntent = sign(intent)*suprathreshold;
    const float requestedVelocity = gain*effectiveIntent;
    const int8_t requestedDirection = sign(requestedVelocity);
    const bool aboveThreshold = magnitude > thresholdMa;
    if (rearmBlocked) {
      const bool oppositeIntent = aboveThreshold && requestedDirection &&
                                  direction && requestedDirection != direction;
      if (!oppositeIntent) {
        releaseTimer = magnitude <= thresholdMa*.5f ? releaseTimer+dt : 0;
        moving = false; intentVelocity = stallTimer = 0;
        lead = fmaxf(0, lead-leadRate*dt);
        secondaryGoal = bound(capture+releaseLead-direction*lead, hardMin, hardMax);
        if (releaseTimer + .0001f >= detectDelay) {
          rearmBlocked = false; releaseTimer = 0; lead = 0;
          secondaryGoal = bound(capture+releaseLead, hardMin, hardMax);
        }
        return;
      }
      // A clear effort reversal is an intentional new command. Do not force
      // the user to relax fully after a stall/release; re-anchor at the
      // measured pose and apply the normal short activation dwell below.
      rearmBlocked = false; releaseTimer = 0; intentTimer = 0;
      moving = false; intentVelocity = stallTimer = 0;
      releaseLead = lead = 0;
      secondaryGoal = bound(q, hardMin, hardMax);
      direction = requestedDirection;
      goalReanchorPending = true;
    }
    if (aboveThreshold) { intentTimer += dt; releaseTimer = 0; }
    else { intentTimer = 0; releaseTimer = moving ? releaseTimer+dt : 0; }
    if (!moving && requestedDirection && releaseLead != 0) {
      // A new intent supersedes the old release anchor.  Re-anchor from the
      // current measured pose before the dwell completes so a user who moved
      // during re-arm never gets pulled toward the older captured pose.
      releaseLead = 0;
      secondaryGoal = bound(q, hardMin, hardMax);
      direction = requestedDirection;
      goalReanchorPending = true;
    }
    if (!moving && intentTimer + .0001f >= detectDelay) { moving = true; ++steps; }
    if (moving && releaseTimer + .0001f >= detectDelay) { releaseAt(q); return; }
    if (moving) {
      intentVelocity = requestedVelocity;
      const int8_t nextDirection = sign(intentVelocity);
      bool directionChanged = false;
      if (nextDirection) {
        if (direction != 0 && nextDirection != direction) {
          // Never flip the sign of an accumulated lead in place. That would
          // move the reference by up to twice the lead in one feedback pass.
          // Re-anchor the reversal at the measured pose and let the next pass
          // begin the new trajectory from there.
          releaseLead = 0;
          lead = 0;
          secondaryGoal = bound(q, hardMin, hardMax);
          goalReanchorPending = true;
          directionChanged = true;
        }
        direction = nextDirection;
        stallTimer = direction*velocity < stallVelocity ? stallTimer+dt : 0;
        if (!directionChanged) {
          secondaryGoal = bound(secondaryGoal+intentVelocity*dt, hardMin, hardMax);
          lead = fminf(leadMax, lead+leadRate*dt);
        }
        if (stallTimer >= stallDelay) releaseAt(q);
      }
    } else {
      intentVelocity = stallTimer = 0;
      lead = fmaxf(0, lead-leadRate*dt);
    }
  }
  float reference() const {
    if (rearmBlocked) return bound(capture+releaseLead, hardMin, hardMax);
    return bound(secondaryGoal+direction*lead, hardMin, hardMax);
  }
  void resetTelemetryObserver() {
    telemetryBias = telemetryEffort = telemetryPreviousVelocity = 0;
    telemetryFilterDerivative = telemetryFilterInput = 0;
    telemetryFilterValid = false;
    telemetryValid = false; telemetryLastSample = 0;
  }
  bool observeTelemetry(float q, float velocity, float current,
                        bool currentMeasured, bool currentApplied,
                        bool adaptBias, uint32_t now) {
    if (!isfinite(q) || !isfinite(velocity) || !isfinite(current)) return false;
    if (!telemetryValid || now <= telemetryLastSample ||
        now-telemetryLastSample > kTelemetryFreshMs) {
      telemetryPreviousVelocity = velocity; telemetryLastSample = now;
      telemetryEffort = 0; telemetryValid = true;
      telemetryFilterDerivative = telemetryFilterInput = 0;
      telemetryFilterValid = false;
      return true;
    }
    const float dt = (now-telemetryLastSample)*.001f;
    const float acceleration = (velocity-telemetryPreviousVelocity)/dt;
    const float modelMa = (inertia*acceleration + viscous*velocity +
                           coulomb*sign(velocity))/kTorqueConstant;
    const float actuatorCurrent = currentApplied && currentMeasured ? current : 0;
    const float raw = modelMa-actuatorCurrent;
    // A disabled motor has no commanded electrical torque.  In that case its
    // measured-current register is not part of the observer; acceleration,
    // viscous drag, and Coulomb drag can still produce an inferred effort.
    if (adaptBias && currentApplied && currentMeasured &&
        fabsf(velocity) <= 2.0f && fabsf(acceleration) <= 20.0f) {
      const float alpha = dt/(kTelemetryBiasTau+dt);
      telemetryBias += alpha*(actuatorCurrent-modelMa-telemetryBias);
    }
    telemetryEffort = oneEuroFilter(raw+telemetryBias, dt, telemetryEffort,
                                    telemetryFilterDerivative,
                                    telemetryFilterInput,
                                    telemetryFilterValid);
    telemetryPreviousVelocity = velocity; telemetryLastSample = now;
    return isfinite(telemetryEffort);
  }
  AssistReason sample(float q, float velocity, float current, uint32_t now,
                     bool calibrating, bool active, bool& writeGoal,
                     float calibrationVelocityLimitDegS = 1.0f,
                     float calibrationPoseDriftDeg = .3f) {
    writeGoal = false;
    if (!isfinite(q) || !isfinite(velocity) || !isfinite(current)) return ASSIST_REASON_FEEDBACK_INVALID;
    const uint32_t elapsed = now-lastSample;
    if (elapsed > 500) return ASSIST_REASON_FEEDBACK_STALE;
    const float dt = elapsed*.001f;
    const float previousVelocity = measuredVelocity;
    const bool hadMeasurement = measuredValid;
    lastSample = now; angle = q;
    measuredCurrent = current; measuredVelocity = velocity; measuredValid = true;
    if (fabsf(velocity) > speedLimit) return ASSIST_REASON_SPEED_LIMIT;
    if (fabsf(q-goal) > trackingLimit) return ASSIST_REASON_TRACKING_ERROR;
    if (fabsf(current) > currentCap+5) return ASSIST_REASON_CURRENT_LIMIT;
    if (calibrating && !calibrated) {
      if (now-phaseStart < collectionSettleMs) return ASSIST_REASON_NONE;
      if (fabsf(velocity) > calibrationVelocityLimitDegS ||
          fabsf(q-biasAngle) > calibrationPoseDriftDeg) {
        return ASSIST_REASON_CALIBRATION_MOVING;
      }
      ++samples;
      const float d = current-bias;
      bias += d/samples; m2 += d*(current-bias);
      biasError += ((q-goal)-biasError)/samples;
      if (samples == kSamples) {
        noise = sqrtf(fmaxf(0, m2/(samples-1)));
        if (fabsf(bias)+deadzone() >= .9f*currentCap) return ASSIST_REASON_INSUFFICIENT_CURRENT_HEADROOM;
        // Carry the explicit quiet-pose calibration into the continuous
        // telemetry observer so enabling Assist does not reintroduce the
        // holding-current bias in the Monitor signal.
        telemetryBias = bias;
        telemetryEffort = 0;
        effortFilterDerivative = effortFilterInput = 0;
        effortFilterValid = false;
        calibrated = true;
      }
      return ASSIST_REASON_NONE;
    }
    if (!calibrated || dt <= 0) return ASSIST_REASON_NONE;
    // External contacts belong to the environment. This observer models only
    // motor/load dynamics; never consume predicted telemetry as effort.
    const float acceleration = hadMeasurement ? (velocity-previousVelocity)/dt : 0;
    const float raw = (inertia*acceleration+viscous*velocity+coulomb*sign(velocity))/kTorqueConstant-current;
    estimate = oneEuroFilter(raw+bias, dt, estimate,
                             effortFilterDerivative, effortFilterInput,
                             effortFilterValid);
    effort = estimate;
    deflection = q-goal-biasError;
    if (!active) return ASSIST_REASON_NONE;
    updateIntent(q, velocity, dt);
    const float next = reference();
    const float delta = next-goal;
    const float maxSpeed = fmaxf(0, targetSlewDegS);
    if (goalReanchorPending) {
      // The new target is deliberately close to the measured pose and lies
      // in the prior direction of travel. Write it immediately so the motor
      // never receives the stale pre-release goal for another bus cycle.
      goal = next; targetVelocityDegS = 0; goalReanchorPending = false;
      writeGoal = true;
    } else if (maxSpeed > 0 &&
        (fabsf(delta) >= .05f || fabsf(targetVelocityDegS) > .001f)) {
      // Move the actual emitted goal with both velocity and acceleration
      // limits. A velocity-only limiter starts and stops abruptly at the
      // 20 ms service cadence, which is felt as a choppy push on the hand.
      const float desiredVelocity = bound(delta/fmaxf(dt, .001f), -maxSpeed, maxSpeed);
      const float maxVelocityStep = fmaxf(0, kAssistTargetAccelDegS2)*dt;
      targetVelocityDegS += bound(desiredVelocity-targetVelocityDegS,
                                  -maxVelocityStep, maxVelocityStep);
      const float step = targetVelocityDegS*dt;
      if (fabsf(delta) <= fabsf(step) || (delta > 0) != (step > 0)) {
        goal = next; targetVelocityDegS = 0;
      } else {
        goal += step;
      }
      goal = bound(goal, hardMin, hardMax);
      writeGoal = true;
    } else if (maxSpeed <= 0) {
      targetVelocityDegS = 0;
    }
    return ASSIST_REASON_NONE;
  }
};
#endif
