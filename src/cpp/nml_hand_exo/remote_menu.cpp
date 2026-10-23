#include "remote_menu.h"

#include "config.h"
#include "nml_hand_exo.h"
#include "oled.h"

void remoteMenuReply(const String& message) {
  String frame = message;
  if (!frame.endsWith(COMMAND_DELIMITER)) frame += COMMAND_DELIMITER;
#if defined(COMMAND_SERIAL)
  // Remote replies are deliberately kept on the Bluetooth UART. In
  // particular, heartbeat acknowledgements must not wait behind USB CDC or
  // protobuf event handling.
  COMMAND_SERIAL.println(frame);
  COMMAND_SERIAL.flush();
#endif
}

#if EXO_REMOTE_ENABLED

namespace {
enum RemoteMenuPhase : uint8_t {
  REMOTE_HIDDEN = 0,
  REMOTE_NAVIGATE,
  REMOTE_CONFIRM,
  REMOTE_FEEDBACK,
  REMOTE_FOCUS
};

constexpr uint8_t REMOTE_MENU_COUNT = 6;
constexpr uint8_t REMOTE_FOCUS_COUNT = 6;
constexpr uint32_t REMOTE_FEEDBACK_MS = 1800;
constexpr uint32_t REMOTE_CONFIRM_MS = 10000;
constexpr uint32_t REMOTE_ASSIST_OLED_PERIOD_MS = 100;
RemoteMenuPhase gPhase = REMOTE_HIDDEN;
uint8_t gSelected = 0;
uint32_t gFeedbackUntil = 0;
uint32_t gConfirmUntil = 0;
bool gCloseAfterFeedback = false;
String gFeedback;
int gAssistFocusId = -1;
uint8_t gFocusSelected = 0;
bool gAssistDebugVisible = false;
uint32_t gNextAssistOledMs = 0;
bool gRemoteConnectionActive = false;
bool gHeartbeatAlive = false;
uint32_t gLastHeartbeatAck = 0;
uint32_t gNextHeartbeat = 0;
bool gHeartbeatAwaitingAck = false;
uint8_t gHeartbeatMisses = 0;

void sendHeartbeat() {
#if defined(COMMAND_SERIAL)
  // This is an unsolicited Bluetooth request, so do not use commandPrint():
  // commandPrint also mirrors replies to USB CDC and would make the heartbeat
  // look like a response to a host command.
  COMMAND_SERIAL.println(F("remote:heartbeat;"));
  COMMAND_SERIAL.flush();
  gHeartbeatAwaitingAck = true;
#endif
}

String focusOptionLabel(uint8_t option) {
  switch (option) {
    case 0: return F("CLEAR");
    case 1: return F("WRIST");
    case 2: return F("THUMBADD");
    case 3: return F("INDEX");
    case 4: return F("MIDDLE");
    case 5: return F("RING");
    case 6: return F("PINKY");
    default: return F("UNKNOWN");
  }
}

int focusMotorId(NMLHandExo& exo, uint8_t option) {
  if (option == 0 || option > REMOTE_FOCUS_COUNT) return -1;
  const String wanted = focusOptionLabel(option);
  int fallback = -1;
  for (int i = 0; i < exo.getMotorCount(); ++i) {
    const uint8_t id = exo.getMotorIDByIndex(i);
    if (!exo.getMotorNameByID(id).equalsIgnoreCase(wanted)) continue;
    if (fallback < 0) fallback = id;
    if (exo.isMotorReachable(id)) return id;
  }
  return fallback;
}

String focusNameForId(NMLHandExo& exo, int id) {
  for (uint8_t option = 1; option <= REMOTE_FOCUS_COUNT; ++option) {
    if (focusMotorId(exo, option) == id) return focusOptionLabel(option);
  }
  return F("UNKNOWN");
}

String remoteStateReply(NMLHandExo& exo, const String& prefix) {
  String phase;
  uint8_t selected = 0;
  if (!gRemoteConnectionActive || gPhase == REMOTE_HIDDEN) {
    phase = F("hidden");
  } else if (gAssistDebugVisible) {
    phase = F("focus");
    selected = gFocusSelected;
  } else {
    switch (gPhase) {
      case REMOTE_NAVIGATE: phase = F("navigate"); selected = gSelected; break;
      case REMOTE_CONFIRM:  phase = F("confirm");  selected = gSelected; break;
      case REMOTE_FEEDBACK: phase = F("feedback"); selected = gSelected; break;
      case REMOTE_FOCUS:    phase = F("focus");    selected = gFocusSelected; break;
      default:              phase = F("hidden");   break;
    }
  }

  String focus = gAssistFocusId >= 0 ? focusNameForId(exo, gAssistFocusId)
                                     : String(F("CLEAR"));
  String reply = prefix + F(" phase=") + phase + F(" selected=") + String(selected) +
                 F(" focus_selected=") + String(gFocusSelected) + F(" focus=") + focus;
  if (gPhase == REMOTE_FEEDBACK) {
    String message = gFeedback;
    message.replace(';', ',');
    message.replace('\n', ' ');
    message.replace('\r', ' ');
    reply += F(" message=");
    reply += message;
  }
  return reply;
}

String menuLabel(NMLHandExo& exo, uint8_t index) {
  switch (index) {
    case 0: return F("ASSIST");
    case 1:
      if (gAssistFocusId >= 0) {
        for (uint8_t option = 1; option <= REMOTE_FOCUS_COUNT; ++option) {
          if (focusMotorId(exo, option) == gAssistFocusId) {
            return String(F("FOCUS ")) + focusOptionLabel(option);
          }
        }
      }
      return F("FOCUS");
    case 2: return F("MOTORS ON");
    case 3: return F("MOTORS OFF");
    case 4: return F("RESET MOTORS");
    default: return F("CLOSE");
  }
}

String remoteTitle(const __FlashStringHelper* title) {
  return String(title);
}

void showNavigate(NMLHandExo& exo) {
  const uint8_t previous = (gSelected + REMOTE_MENU_COUNT - 1) % REMOTE_MENU_COUNT;
  const uint8_t next = (gSelected + 1) % REMOTE_MENU_COUNT;
  oledShowRemoteMenu(remoteTitle(F("REMOTE")),
                     String(F("^ ")) + menuLabel(exo, previous),
                     String(F("> ")) + menuLabel(exo, gSelected),
                     String(F("v ")) + menuLabel(exo, next), gHeartbeatAlive);
}

void showConfirm(NMLHandExo& exo) {
  oledShowRemoteMenu(remoteTitle(F("CONFIRM")), String(F("Run ")) + menuLabel(exo, gSelected) + F("?"),
                     F("YES"), F("NO"), gHeartbeatAlive);
}

uint8_t focusOptionCount(NMLHandExo& exo) {
  (void)exo;
  return REMOTE_FOCUS_COUNT + 1;  // clear focus + six logical joints
}

void showFocusMenu(NMLHandExo& exo) {
  const uint8_t count = focusOptionCount(exo);
  if (!count) return;
  gFocusSelected %= count;
  const uint8_t previous = (gFocusSelected + count - 1) % count;
  const uint8_t next = (gFocusSelected + 1) % count;
  oledShowRemoteMenu(F("FOCUS"),
                     String(F("^ ")) + focusOptionLabel(previous),
                     String(F("> ")) + focusOptionLabel(gFocusSelected),
                     String(F("v ")) + focusOptionLabel(next), gHeartbeatAlive);
}

void showAssistFocus(NMLHandExo& exo) {
  AssistStatusSnapshot snapshot;
  exo.getAssistSnapshot(snapshot);

  String state;
  switch (snapshot.state) {
    case ASSIST_STATE_CALIBRATING: state = F("CALIBRATING"); break;
    case ASSIST_STATE_READY:       state = F("READY"); break;
    case ASSIST_STATE_ACTIVE:      state = F("ACTIVE"); break;
    case ASSIST_STATE_STOP_FAULT:  state = F("FAULT"); break;
    default:                       state = F("OFF"); break;
  }

  const String motorName = focusNameForId(exo, gAssistFocusId);
  String line2;
  String line3;
  bool found = false;
  for (uint8_t i = 0; i < snapshot.count; ++i) {
    const AssistJointStatus& joint = snapshot.joints[i];
    if (joint.id != (uint8_t)gAssistFocusId) continue;
    found = true;
    line2 = String(F("A ")) + String(joint.angle, 0) + F(" G ") + String(joint.goal, 0);
    line3 = String(F("E ")) + String(joint.effort_mA, 0) +
            F(" D ") + String(joint.deflection_deg, 1) +
            F(" M") + String(joint.moving ? 1 : 0) +
            F(" R") + String(joint.rearm_blocked ? 1 : 0);
    break;
  }
  if (!found) {
    line2 = F("NO ASSIST TARGET");
    line3 = String(F("reason ")) + assistReasonName(snapshot.reason);
  }
  oledShowAssistFocus(String(F("FOCUS ")) + motorName,
                      state, line2, line3,
                      gHeartbeatAlive);
}

bool selectAssistFocus(NMLHandExo& exo) {
  if (gFocusSelected == 0) {
    gAssistFocusId = -1;
  } else {
    gAssistFocusId = focusMotorId(exo, gFocusSelected);
    if (gAssistFocusId < 0) return false;
  }
  gAssistDebugVisible = exo.isAssistBusy() && gAssistFocusId >= 0;
  gNextAssistOledMs = 0;
  return true;
}

void showFeedback() {
  oledShowRemoteMenu(remoteTitle(F("RESULT")), gFeedback,
                    F("Continue"), F("Back"), gHeartbeatAlive);
}

uint8_t collectMotorIds(NMLHandExo& exo, uint8_t* ids) {
  uint8_t count = 0;
  for (int i = 0; i < exo.getMotorCount() && count < N_MOTORS; ++i) {
    ids[count++] = exo.getMotorIDByIndex(i);
  }
  return count;
}

String compactAssistStatus(NMLHandExo& exo) {
  String status = exo.assistStatus();
  status.replace('\n', ' ');
  status.replace(';', ',');
  return status;
}

String prepareAssistFromRemote(NMLHandExo& exo) {
  AssistStatusSnapshot status;
  exo.getAssistSnapshot(status);
  if (status.state == ASSIST_STATE_CALIBRATING)
    return F("Assist calibration already running");
  if (status.state == ASSIST_STATE_READY)
    return F("Assist already ready");
  if (status.state == ASSIST_STATE_ACTIVE)
    return F("Assist already active");

  uint8_t prepared = 0;
  uint8_t rebooted = 0;
  uint8_t failed = 0;
  if (exo.prepareRemoteAssist(300, &prepared, &rebooted, &failed)) {
    return String(F("Assist calibration started motors=")) + String(prepared) +
           F(" rebooted=") + String(rebooted);
  }
  return String(F("Assist preparation rejected - ")) + compactAssistStatus(exo) +
         F(" prepared=") + String(prepared) +
         F(" rebooted=") + String(rebooted) +
         F(" failed=") + String(failed);
}

String executeSelection(NMLHandExo& exo) {
  if (gSelected == 0) {
    AssistStatusSnapshot assist;
    exo.getAssistSnapshot(assist);
    if (assist.state == ASSIST_STATE_CALIBRATING) {
      return F("Assist calibration in progress");
    }
    if (assist.state == ASSIST_STATE_ACTIVE ||
        assist.state == ASSIST_STATE_STOP_FAULT) {
      exo.stopAssist();
      gAssistDebugVisible = false;
      return F("Assist stopped");
    }
    // READY is an armed/calibrated session, not a busy session. The previous
    // isAssistBusy() check incorrectly stopped READY before startAssist() had
    // a chance to run.
    if (exo.startAssist()) {
      gAssistDebugVisible = gAssistFocusId >= 0;
      gNextAssistOledMs = 0;
      return F("Assist started");
    }
    // The first explicit ASSIST confirmation is a safe preparation macro. It
    // leaves the controller in READY after the stationary baseline; a second
    // confirmation is required to activate assistance.
    return prepareAssistFromRemote(exo);
  }

  uint8_t ids[N_MOTORS];
  const uint8_t count = collectMotorIds(exo, ids);
  if (gSelected == 2 || gSelected == 3) {
    if (gSelected == 2 && exo.isAssistBusy()) return F("Stop assist first");
    const bool enable = gSelected == 2;
    for (uint8_t i = 0; i < count; ++i) exo.enableTorque(ids[i], enable);
    return enable ? F("Motors enabled") : F("Motors disabled");
  }
  if (gSelected == 4) {
    if (count == 0 || !exo.resetMotors(ids, count)) return F("Motor reset rejected");
    gAssistDebugVisible = false;
    return F("Motors reset");
  }
  return F("Remote menu closed");
}

void enterFeedback(const String& message, bool closeAfter) {
  gFeedback = message;
  gCloseAfterFeedback = closeAfter;
  gFeedbackUntil = millis() + REMOTE_FEEDBACK_MS;
  gPhase = REMOTE_FEEDBACK;
  showFeedback();
}

// Re-enter the remote state machine at a known boundary without changing
// motor power, Assist state, or the selected logical focus. This is safe to
// call after an Android reconnect, even if the previous app stopped while
// the OLED was on a confirmation, result, or focused-diagnostics page.
bool synchronizeRemoteMenu(NMLHandExo& exo) {
  if (!oledEnabled()) return false;

  gRemoteConnectionActive = true;
  gHeartbeatAlive = true;
  gLastHeartbeatAck = millis();
  gNextHeartbeat = 0;
  gHeartbeatAwaitingAck = false;
  gHeartbeatMisses = 0;
  gPhase = REMOTE_NAVIGATE;
  gSelected = 0;
  gFeedback = "";
  gFeedbackUntil = 0;
  gConfirmUntil = 0;
  gCloseAfterFeedback = false;
  gAssistDebugVisible = false;

  // Keep the focused joint, but make the focus selector agree with the
  // fixed logical-name catalog rather than a raw motor-array index.
  gFocusSelected = 0;
  for (uint8_t option = 1; option <= REMOTE_FOCUS_COUNT; ++option) {
    if (focusMotorId(exo, option) == gAssistFocusId) {
      gFocusSelected = option;
      break;
    }
  }

  showNavigate(exo);
  sendHeartbeat();
  gNextHeartbeat = millis() + EXO_REMOTE_HEARTBEAT_PERIOD_MS;
  return true;
}
}  // namespace

String remoteMenuHandle(NMLHandExo& exo, const String& rawAction) {
  String action = rawAction;
  action.trim();
  action.toLowerCase();
  if (action != "up" && action != "down" && action != "left" && action != "right" &&
      action != "primary" && action != "secondary" && action != "start" &&
      action != "select" && action != "open" && action != "close" &&
      action != "heartbeat" && action != "heartbeat_ack" &&
      action != "ready_curpos" && action != "assist_ready" &&
      action != "assist_heartbeat" && action != "sync" && action != "state") {
    return F("ERROR: unknown remote action");
  }

  if (action == "open") {
    if (!oledEnabled()) {
      gRemoteConnectionActive = false;
      gHeartbeatAlive = false;
      gPhase = REMOTE_HIDDEN;
      oledHideRemoteMenu();
      return F("ERROR: OLED unavailable");
    }
    gRemoteConnectionActive = true;
    gHeartbeatAlive = false;
    gLastHeartbeatAck = millis();
    gNextHeartbeat = 0;
    gHeartbeatAwaitingAck = false;
    gHeartbeatMisses = 0;
    gPhase = REMOTE_NAVIGATE;
    gSelected = 0;
    gFeedback = "";
    gFeedbackUntil = 0;
    gConfirmUntil = 0;
    gCloseAfterFeedback = false;
    gAssistDebugVisible = false;
    showNavigate(exo);
    // Prove the firmware-side heartbeat path immediately instead of waiting
    // for the next loop-period boundary.
    sendHeartbeat();
    gNextHeartbeat = millis() + EXO_REMOTE_HEARTBEAT_PERIOD_MS;
    return F("OK: remote menu opened");
  }

  if (action == "sync") {
    if (!synchronizeRemoteMenu(exo)) {
      gRemoteConnectionActive = false;
      gHeartbeatAlive = false;
      gPhase = REMOTE_HIDDEN;
      oledHideRemoteMenu();
      return F("ERROR: OLED unavailable");
    }
    return remoteStateReply(exo, F("OK: remote menu synchronized"));
  }

  // State is deliberately read-only. The Android client requests it after
  // every button action so its mirror follows the firmware's actual phase,
  // rather than relying on an optimistic local transition.
  if (action == "state") {
    return remoteStateReply(exo, F("OK: remote state"));
  }

  if (action == "close") {
    gRemoteConnectionActive = false;
    gHeartbeatAlive = false;
    gPhase = REMOTE_HIDDEN;
    gLastHeartbeatAck = 0;
    gNextHeartbeat = 0;
    gHeartbeatAwaitingAck = false;
    gHeartbeatMisses = 0;
    gConfirmUntil = 0;
    oledHideRemoteMenu();
    gAssistDebugVisible = false;
    return F("OK: remote menu closed");
  }

  if (action == "ready_curpos") {
    // This is the one-shot handoff from the OLED remote to the direct-pose
    // views. Close any menu/heartbeat lease first so the motor preparation
    // cannot leave the OLED remote visible while the app is editing joints.
    gRemoteConnectionActive = false;
    gHeartbeatAlive = false;
    gLastHeartbeatAck = 0;
    gNextHeartbeat = 0;
    gHeartbeatAwaitingAck = false;
    gHeartbeatMisses = 0;
    gPhase = REMOTE_HIDDEN;
    oledHideRemoteMenu();
    gAssistDebugVisible = false;

    uint8_t prepared = 0;
    uint8_t rebooted = 0;
    uint8_t failed = 0;
    if (exo.prepareRemoteCurrentPosition(300, &prepared, &rebooted, &failed)) {
      return String(F("OK: remote ready_curpos motors=")) + String(prepared) +
             F(" rebooted=") + String(rebooted);
    }
    return String(F("ERROR: remote ready_curpos motors=")) + String(prepared) +
           F(" rebooted=") + String(rebooted) +
           F(" failed=") + String(failed);
  }

  if (action == "assist_ready") {
    if (!gRemoteConnectionActive)
      return F("ERROR: remote connection is not open");
    return String(F("OK: ")) + prepareAssistFromRemote(exo);
  }

  if (action == "assist_heartbeat") {
    if (!gRemoteConnectionActive)
      return F("ERROR: remote heartbeat inactive");
    return exo.heartbeatAssist()
        ? F("OK: remote assist heartbeat")
        : F("ERROR: remote assist heartbeat inactive");
  }

  if (action == "heartbeat_ack") {
    if (!gRemoteConnectionActive) return F("ERROR: remote heartbeat inactive");
    gLastHeartbeatAck = millis();
    gHeartbeatAwaitingAck = false;
    gHeartbeatMisses = 0;
    if (!gHeartbeatAlive) {
      gHeartbeatAlive = true;
      if (gPhase == REMOTE_NAVIGATE) showNavigate(exo);
      else if (gPhase == REMOTE_CONFIRM) showConfirm(exo);
      else if (gPhase == REMOTE_FEEDBACK) showFeedback();
    }
    return F("OK: remote heartbeat");
  }

  // The Android app also probes the firmware. This verifies that the
  // RFCOMM socket is still reaching the command parser even if the next
  // firmware-originated heartbeat has not arrived yet.
  if (action == "heartbeat") {
    // The ordinary remote heartbeat also services the Assist lease when a
    // prepared/active session is being driven from this Bluetooth menu.
    if (gRemoteConnectionActive && exo.isAssistBusy()) exo.heartbeatAssist();
    if (gRemoteConnectionActive) {
      // Any valid heartbeat traffic proves the app is still present. Treat
      // the app's probe as an acknowledgement opportunity as well; this
      // avoids expiring the lease solely because one firmware-originated
      // heartbeat packet was lost in the opposite direction.
      gLastHeartbeatAck = millis();
      gHeartbeatAwaitingAck = false;
      gHeartbeatMisses = 0;
    }
    if (!gHeartbeatAlive) {
      gHeartbeatAlive = true;
      if (gPhase == REMOTE_NAVIGATE) showNavigate(exo);
      else if (gPhase == REMOTE_CONFIRM) showConfirm(exo);
      else if (gPhase == REMOTE_FEEDBACK) showFeedback();
    }
    return F("OK: remote heartbeat");
  }

  // Keep the console-shaped START/SELECT buttons available to the Android
  // client without assigning them OLED semantics yet.
  if (action == "start" || action == "select") {
    return String(F("OK: remote ")) + action + F(" reserved");
  }

  if (gPhase == REMOTE_HIDDEN) {
    return F("ERROR: remote connection is not open");
  }

  // A focused Assist view is intentionally a live diagnostic page. Any
  // navigation button returns to the ordinary menu first, so the operator
  // can still reach ASSIST and stop the controller without losing the focus.
  if (gAssistDebugVisible) {
    gAssistDebugVisible = false;
    gPhase = REMOTE_NAVIGATE;
    showNavigate(exo);
    return F("OK: remote navigation");
  }

  if (gPhase == REMOTE_FOCUS) {
    const uint8_t count = focusOptionCount(exo);
    if (!count) return F("ERROR: no motor focus options");
    if (action == "secondary") {
      gPhase = REMOTE_NAVIGATE;
      gConfirmUntil = 0;
      showNavigate(exo);
      return F("OK: remote navigation");
    }
    if (action == "up" || action == "left") {
      gFocusSelected = (gFocusSelected + count - 1) % count;
      showFocusMenu(exo);
      return F("OK: assist focus navigation");
    }
    if (action == "down" || action == "right") {
      gFocusSelected = (gFocusSelected + 1) % count;
      showFocusMenu(exo);
      return F("OK: assist focus navigation");
    }
    if (action == "primary") {
      if (!selectAssistFocus(exo)) return F("ERROR: assist focus joint unavailable");
      gPhase = REMOTE_NAVIGATE;
      showNavigate(exo);
      if (gAssistFocusId >= 0) {
        return String(F("OK: assist focus ")) +
               focusNameForId(exo, gAssistFocusId);
      }
      return String(F("OK: assist focus cleared"));
    }
  }

  if (gPhase == REMOTE_FEEDBACK) {
    if (action == "primary" || action == "secondary") {
      if (gCloseAfterFeedback) {
        gPhase = REMOTE_HIDDEN;
        oledHideRemoteMenu();
      } else {
        gPhase = REMOTE_NAVIGATE;
        showNavigate(exo);
      }
    }
    return F("OK: remote feedback");
  }

  if (gPhase == REMOTE_CONFIRM) {
    if (action == "secondary") {
      gPhase = REMOTE_NAVIGATE;
      gConfirmUntil = 0;
      showNavigate(exo);
      return F("OK: remote cancelled");
    }
    if (action == "primary") {
      gConfirmUntil = 0;
      const bool closes = gSelected == 5;
      const String result = closes ? F("Remote menu closed") : executeSelection(exo);
      if (closes) {
        gPhase = REMOTE_HIDDEN;
        oledHideRemoteMenu();
      } else {
        enterFeedback(result, false);
      }
      return String(F("OK: ")) + result;
    }
    return F("OK: remote confirmation pending");
  }

  if (action == "up" || action == "left") {
    gSelected = (gSelected + REMOTE_MENU_COUNT - 1) % REMOTE_MENU_COUNT;
    showNavigate(exo);
  } else if (action == "down" || action == "right") {
    gSelected = (gSelected + 1) % REMOTE_MENU_COUNT;
    showNavigate(exo);
  } else if (action == "secondary") {
    gPhase = REMOTE_HIDDEN;
    oledHideRemoteMenu();
    return F("OK: remote menu closed");
  } else if (action == "primary") {
    if (gSelected == 1) {
      gFocusSelected = 0;
      for (uint8_t option = 1; option <= REMOTE_FOCUS_COUNT; ++option) {
        if (focusMotorId(exo, option) == gAssistFocusId) {
          gFocusSelected = option;
          break;
        }
      }
      gPhase = REMOTE_FOCUS;
      showFocusMenu(exo);
      return F("OK: assist focus menu");
    }
    gPhase = REMOTE_CONFIRM;
    gConfirmUntil = millis() + REMOTE_CONFIRM_MS;
    showConfirm(exo);
    return String(F("OK: confirm ")) + menuLabel(exo, gSelected);
  }
  return F("OK: remote navigation");
}

void remoteMenuTick(NMLHandExo& exo) {
  if (!gRemoteConnectionActive) return;

  const uint32_t now = millis();
  if ((int32_t)(now - gNextHeartbeat) >= 0) {
    if (gHeartbeatAwaitingAck) {
      if (gHeartbeatMisses < 255) ++gHeartbeatMisses;
      if (gHeartbeatMisses >= EXO_REMOTE_HEARTBEAT_MAX_MISSES) {
        // The UART may remain electrically present after an RFCOMM disconnect,
        // so this lease is the firmware's authoritative remote-connection state.
        gRemoteConnectionActive = false;
        gHeartbeatAlive = false;
        gHeartbeatAwaitingAck = false;
        gHeartbeatMisses = 0;
        gPhase = REMOTE_HIDDEN;
        gAssistDebugVisible = false;
        oledHideRemoteMenu();
        return;
      }
    }
    sendHeartbeat();
    gNextHeartbeat = now + EXO_REMOTE_HEARTBEAT_PERIOD_MS;
  }

  if (gPhase == REMOTE_FEEDBACK && (int32_t)(now - gFeedbackUntil) >= 0) {
    if (gCloseAfterFeedback) {
      gPhase = REMOTE_HIDDEN;
      oledHideRemoteMenu();
    } else {
      gPhase = REMOTE_NAVIGATE;
      showNavigate(exo);
    }
  }

  if (gPhase == REMOTE_CONFIRM && (int32_t)(now - gConfirmUntil) >= 0) {
    // A lost or overly-early app tap must not leave the physical controller
    // stranded on "Run ...?" forever. Returning to navigation is safe and
    // lets the next primary press start a fresh confirmation.
    gConfirmUntil = 0;
    gPhase = REMOTE_NAVIGATE;
    showNavigate(exo);
  }

  if (gAssistDebugVisible && gAssistFocusId >= 0) {
    if (!exo.isAssistBusy()) {
      gAssistDebugVisible = false;
      showNavigate(exo);
      return;
    }
    if ((int32_t)(millis() - gNextAssistOledMs) >= 0) {
      showAssistFocus(exo);
      gNextAssistOledMs = millis() + REMOTE_ASSIST_OLED_PERIOD_MS;
    }
  }
}

#else

String remoteMenuHandle(NMLHandExo& exo, const String& action) {
  (void)exo;
  (void)action;
  return F("ERROR: Exo Remote is disabled in this firmware build");
}

void remoteMenuTick(NMLHandExo& exo) {
  (void)exo;
}

#endif
