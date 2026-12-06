#include "libpad_hooks.h"
#include "ir_tracker_hooks.h"
#include "tracker_research.h"

#include "hmd_driver_loader.h"
#include "latency_calibrator.h"
#include "math_helpers.h"
#include "sense_controller.h"
#include "util.h"

#include "utils/diag.h"
#include "utils/driver_settings.h"
#include "utils/hook_lib.h"

#include <cstdint>
#include <hidsdi.h>
#include <hidpi.h>

namespace psvr2_toolkit {

#pragma pack(push, 1)
// Field names corrected from RE of parseSenseInputReport (0x1D1D10) / AppendReceiveDataSense (0x1C6EE0), see 2a-1.
struct ProcessedControllerState {
  uint64_t hostReceiveTime;
  uint64_t imuHostTime;  // 0x08
  uint8_t reportCounter; // 0x10: 8-bit input report counter (D[7])
  uint8_t unknown0x11[3];
  uint32_t buttons;
  uint8_t leftStickX;
  uint8_t leftStickY;
  uint8_t rightStickX;
  uint8_t rightStickY;
  uint8_t leftTrigger;
  uint8_t rightTrigger;
  uint16_t unknown0x1E;
  uint32_t sensorTimestamp;
  uint8_t maybeTouchData;
  uint8_t unknown0x25;
  int16_t angularVelocityX;
  int16_t angularVelocityZ;
  int16_t angularVelocityY;
  int16_t accelerometerX;
  int16_t accelerometerY;
  int16_t accelerometerZ;
  uint8_t unknown0x32[0x0C];
  uint8_t leftTriggerFeedback;
  uint8_t rightTriggerFeedback;
  uint8_t triggerFeedbackLoc;
  uint8_t unknown0x41[0x1B];
  uint8_t isLeftController;
  uint8_t proximityBits;
  uint8_t triggerProximityAnalog;
  uint8_t gripProximityAnalog;
  uint32_t deviceTimestamp;   // 0x60: 1/3 us device ticks
  uint32_t loopbackTimestamp; // 0x64: controller's echo of the host u32 us timestamp we sent (settings+0x0F)
  uint8_t flags68;
  uint8_t flags69;
  uint8_t padding[6];
};
#pragma pack(pop)
static_assert(sizeof(ProcessedControllerState) == 0x70, "Size of ProcessedControllerState is not 0x70 bytes!");

struct HidDeviceDescriptor {
  uint32_t unknown1[2];
  int32_t padHandle;
  uint32_t unknown2;
  HANDLE controllerFileHandle;
};

enum class CommandType : uint8_t {
  SET_SYNC_PHASE = 1,
  SET_LEDS_IMMEDIATE = 2,
  ADJUST_FRAME_CYCLE = 3,
  ADJUST_BASE_TIME = 4,
  ADJUST_TIME_AND_CYCLE = 5,
  SYSTEM_CONTROL = 7
};

#pragma pack(push, 1)
struct SetSyncPhasePayload {
  uint8_t phase;
  uint8_t period;
  uint8_t leds[4];
  union {
    uint32_t frameCycle;
    int32_t offset;
  };
};

struct SetLedsPayload {
  uint8_t leds[4];
};

struct AdjustFrameCyclePayload {
  float adjustmentFactor;
};

struct AdjustBaseTimePayload {
  int32_t offset;
};

struct AdjustTimeAndCyclePayload {
  float adjustmentFactor;
  int32_t offset;
};

struct SystemControlPayload {
  uint8_t subCommand;
  uint8_t subCommandPayload;
};

struct LedCommand {
  CommandType type;

  union Payload {
    SetSyncPhasePayload syncPhase;
    SetLedsPayload setLeds;
    AdjustFrameCyclePayload adjustCycle;
    AdjustBaseTimePayload adjustTime;
    AdjustTimeAndCyclePayload adjustTimeAndCycle;
    SystemControlPayload sysControl;
  } payload;
};
#pragma pack(pop)

const int32_t k_libpadDeviceTypeSenseLeft = 3;
const int32_t k_libpadDeviceTypeSenseRight = 4;

const int32_t k_driverDeviceTypeHmd = 0;
const int32_t k_driverDeviceTypeSenseLeft = 2;
const int32_t k_driverDeviceTypeSenseRight = 1;

const int32_t k_prescanPhasePeriod = 32;
const int32_t k_broadPhasePeriod = 32;
const int32_t k_bgPhasePeriod = 20;
const int32_t k_stablePhasePeriod = 9;

enum class CalibrationState {
  Idle = -1,
  Start,
  FindInitialOnPoint,
  BinarySearchLeftEdge,
  BinarySearchRightEdge,
  ConfirmLeftEdgeOuter,
  ConfirmLeftEdgeInner,
  ConfirmRightEdgeOuter,
  ConfirmRightEdgeInner,
  Finalize
};

struct ControllerContext {
  CalibrationState state = CalibrationState::Idle;
  int32_t thresholdLedCount = 0;
  uint64_t syncStartTime = 0;
  uint64_t lastSync = 0;
  uint64_t lastSyncFrame = 0;
  int32_t searchLowerBound = 0;
  int32_t searchUpperBound = 16666;
  int32_t leftEdge = 0;
  int32_t rightEdge = 0;

  int32_t tunedCycle = 16683350; // 59.94hz. When we hit STABLE, we'll replace this.

  // CAL-gating (latencyCalibration=1)
  LatencyCalibrator cal;
  uint64_t nextAttemptUs = 0;
  int fails = 0;              // failed attempts this session (back-off index)
  int attemptsThisTrigger = 0; // failed attempts since the last trigger (connect / F9); max 3
  bool sweepUsed = false;     // escape-hatch sweep used for this trigger
  bool wasConnected = false;
  bool wasNeeded = false;
  uint64_t connectSeenUs = 0;
};
static ControllerContext controllerCtx[2];

// True while a latency calibration owns this side's LEDs (Sony's LED commands are blocked meanwhile).
static bool IsCalibratingCtx(int32_t controller) { return controllerCtx[controller].state != CalibrationState::Idle || controllerCtx[controller].cal.Active(); }

bool LibpadHooks::IsCalibrating(bool isLeft) { return IsCalibratingCtx(isLeft ? 1 : 0); }

// Exact int64 time arithmetic (hygiene-h2d-signature). All host times are taken modulo M = k_unDeviceTimestampModulus
// from the full 64-bit QPC microseconds, in the clock-offset samples as well as in the conversions, so the domains match.
static inline int64_t PosModM(int64_t v) {
  const int64_t m = static_cast<int64_t>(k_unDeviceTimestampModulus);
  v %= m;
  return v < 0 ? v + m : v;
}

static inline int64_t CentredModM(int64_t v) {
  const int64_t m = static_cast<int64_t>(k_unDeviceTimestampModulus);
  v = PosModM(v);
  return v > m / 2 ? v - m : v;
}

// Device time (us, mod M) -> host time (64-bit us) nearest to 'nowUs'.
static inline uint64_t DeviceToHostNear(uint32_t deviceUs, double offset, uint64_t nowUs) {
  int64_t off = llround(offset);
  int64_t hostModM = PosModM(static_cast<int64_t>(deviceUs) - off);
  int64_t diff = CentredModM(hostModM - PosModM(static_cast<int64_t>(nowUs)));
  return static_cast<uint64_t>(static_cast<int64_t>(nowUs) + diff);
}

// Sony's hostToDevice (0x1C09E0) takes a 64-bit host time.
uint32_t libpad_hostToDeviceHook(LibpadTimeSync *timeSync, uint64_t host, uint32_t *outDevice) {
  SenseController &senseController = SenseController::GetControllerByIsLeft(timeSync->isLeft);

  int64_t off = llround(senseController.GetLedTimestampOffset());
  *outDevice = static_cast<uint32_t>(PosModM(static_cast<int64_t>(host) + off));

  return 0;
}

uint32_t libpad_deviceToHostHook(LibpadTimeSync *timeSync, uint32_t device, void *outHost) {
  SenseController &senseController = SenseController::GetControllerByIsLeft(timeSync->isLeft);

  uint64_t currentTime = GetHostTimestamp();

  // Translate the device timestamp back to the host's 64-bit time domain.
  if (outHost) {
    *reinterpret_cast<uint64_t *>(outHost) = DeviceToHostNear(device, senseController.GetInputTimestampOffset(), currentTime);
  }

  return 0;
}

void (*libpad_SetSyncLedCommand)(LibpadTimeSync *timeSync, LibpadLedSync *ledSync, LedCommand *ledCommand, uint8_t commandSize, bool isLeft) = nullptr;

static const char *LedCommandTypeName(CommandType type) {
  switch (type) {
  case CommandType::SET_SYNC_PHASE:
    return "SET_SYNC_PHASE";
  case CommandType::SET_LEDS_IMMEDIATE:
    return "SET_LEDS_IMMEDIATE";
  case CommandType::ADJUST_FRAME_CYCLE:
    return "ADJUST_FRAME_CYCLE";
  case CommandType::ADJUST_BASE_TIME:
    return "ADJUST_BASE_TIME";
  case CommandType::ADJUST_TIME_AND_CYCLE:
    return "ADJUST_TIME_AND_CYCLE";
  case CommandType::SYSTEM_CONTROL:
    return "SYSTEM_CONTROL";
  default:
    return "UNKNOWN";
  }
}

// Logs one LED command (3-measure): with the side and, for SET_SYNC_PHASE, the values Sony asked for.
// Level >= 1: '[PSVR2TK-DIAG] [L] LEDCMD ...'. Level 0: the original un-prefixed lines (no side).
static void LogLedCommand(const LedCommand *cmd, const LedCommand &orig, uint8_t commandSize, bool isLeft, const LibpadLedSync *ledSync) {
  const char *side = isLeft ? "L" : "R";
  const auto &sp = cmd->payload.syncPhase;
  if (g_diagLevel >= 1) {
    switch (cmd->type) {
    case CommandType::SET_SYNC_PHASE:
      if (sp.phase == LedPhase::PRESCAN) {
        PSVR2TK_DIAG(1, "[{}] LEDCMD SET_SYNC_PHASE ph={} per={} cycle={} sz={} leds=[{},{},{},{}] (orig per={} cycle={})", side, sp.phase, sp.period,
                     commandSize >= 11 ? static_cast<int64_t>(sp.frameCycle) : -1, commandSize, sp.leds[0], sp.leds[1], sp.leds[2], sp.leds[3],
                     orig.payload.syncPhase.period, commandSize >= 11 ? static_cast<int64_t>(orig.payload.syncPhase.frameCycle) : -1);
      } else {
        PSVR2TK_DIAG(1, "[{}] LEDCMD SET_SYNC_PHASE ph={} per={} off={} sz={} leds=[{},{},{},{}] (orig per={} off={}) from={} sg={}", side, sp.phase, sp.period,
                     commandSize >= 11 ? sp.offset : 0, commandSize, sp.leds[0], sp.leds[1], sp.leds[2], sp.leds[3], orig.payload.syncPhase.period,
                     commandSize >= 11 ? orig.payload.syncPhase.offset : 0, static_cast<int>(ledSync->phase), ledSync->oneSubGridTime);
      }
      break;
    case CommandType::SET_LEDS_IMMEDIATE:
      PSVR2TK_DIAG(1, "[{}] LEDCMD SET_LEDS_IMMEDIATE leds=[{},{},{},{}]", side, cmd->payload.setLeds.leds[0], cmd->payload.setLeds.leds[1],
                   cmd->payload.setLeds.leds[2], cmd->payload.setLeds.leds[3]);
      break;
    case CommandType::ADJUST_FRAME_CYCLE:
      PSVR2TK_DIAG(1, "[{}] LEDCMD ADJUST_FRAME_CYCLE factor={}", side, cmd->payload.adjustCycle.adjustmentFactor);
      break;
    case CommandType::ADJUST_BASE_TIME:
      PSVR2TK_DIAG(1, "[{}] LEDCMD ADJUST_BASE_TIME off={} phase={}", side, cmd->payload.adjustTime.offset, static_cast<int>(ledSync->phase));
      break;
    case CommandType::ADJUST_TIME_AND_CYCLE:
      PSVR2TK_DIAG(1, "[{}] LEDCMD ADJUST_TIME_AND_CYCLE factor={} off={} frameCycle={} phase={}", side, cmd->payload.adjustTimeAndCycle.adjustmentFactor,
                   cmd->payload.adjustTimeAndCycle.offset, ledSync->frameCycle, static_cast<int>(ledSync->phase));
      break;
    case CommandType::SYSTEM_CONTROL:
      PSVR2TK_DIAG(1, "[{}] LEDCMD SYSTEM_CONTROL sub={} payload={}", side, cmd->payload.sysControl.subCommand, cmd->payload.sysControl.subCommandPayload);
      break;
    default:
      PSVR2TK_DIAG(1, "[{}] LEDCMD type={} sz={}", side, static_cast<int>(cmd->type), commandSize);
      break;
    }
    return;
  }

  // diagnosticsLevel 0: the original lines.
  switch (cmd->type) {
  case CommandType::SET_SYNC_PHASE:
    if (sp.phase == LedPhase::PRESCAN) {
      Util::DriverLog("SET_SYNC_PHASE: phase={}, period={}, frameCycle={}, leds=[{},{},{},{}] {}", sp.phase, sp.period, sp.frameCycle, sp.leds[0], sp.leds[1],
                      sp.leds[2], sp.leds[3], commandSize);
    } else {
      Util::DriverLog("SET_SYNC_PHASE: phase={}, period={}, offset={}, leds=[{},{},{},{}] {}", sp.phase, sp.period, sp.offset, sp.leds[0], sp.leds[1], sp.leds[2],
                      sp.leds[3], commandSize);
    }
    break;
  case CommandType::SET_LEDS_IMMEDIATE:
    Util::DriverLog("SET_LEDS_IMMEDIATE: leds=[{},{},{},{}]", cmd->payload.setLeds.leds[0], cmd->payload.setLeds.leds[1], cmd->payload.setLeds.leds[2],
                    cmd->payload.setLeds.leds[3]);
    break;
  case CommandType::ADJUST_FRAME_CYCLE:
    Util::DriverLog("ADJUST_FRAME_CYCLE: adjustmentFactor={}", cmd->payload.adjustCycle.adjustmentFactor);
    break;
  case CommandType::ADJUST_BASE_TIME:
    Util::DriverLog("ADJUST_BASE_TIME: offset={}", cmd->payload.adjustTime.offset);
    break;
  case CommandType::ADJUST_TIME_AND_CYCLE:
    Util::DriverLog("ADJUST_TIME_AND_CYCLE: adjustmentFactor={}, offset={}, ledsync.frameCycle={}", cmd->payload.adjustTimeAndCycle.adjustmentFactor,
                    cmd->payload.adjustTimeAndCycle.offset, ledSync->frameCycle);
    break;
  case CommandType::SYSTEM_CONTROL:
    Util::DriverLog("SYSTEM_CONTROL: subCommand={}, subCommandPayload={}", cmd->payload.sysControl.subCommand, cmd->payload.sysControl.subCommandPayload);
    break;
  default:
    break;
  }
}

// ---- Adaptive LED windows (2b-2, ledWindowMode 1 = adaptive, 2 = shadow) ------------------------------------------
// Default is Sony's wide windows. Narrow (STABLE period 9) only at Sony's own BG->STABLE transition, with the
// centre-preserving offset (+(Pst-9)*sg/2), only after the side has been HEALTHY for needS seconds and the measured
// STABLE drift is small; widen immediately (injected STABLE re-command with period Pst and offset -(Pst-9)*sg/2) on
// any warning or loss, and at Sony's STABLE->BG undo the shift. Shadow mode only logs what it would do.
struct LedWindowState {
  int sonyPhase = 0;
  int pBg = 30, pSt = 12; // Sony's periods as last commanded
  uint64_t lastSonyCmdUs = 0;
  bool narrow = false;       // adaptive: narrow window active on the controller
  bool shadowNarrow = false; // shadow: we would be narrow now
  uint64_t narrowSince = 0, lastWidenUs = 0, lastInjectUs = 0, lastHalveUs = 0;
  uint64_t needS = 60;
  uint64_t stableEnteredUs = 0, stableDurUs = 0;
  bool measuring = false;
  double corrSum = 0;
  double driftUsPerS = -1;
  uint64_t driftAtUs = 0;
  int injectFails = 0;
  bool forcedOff = false;
  uint32_t narrows = 0, widens = 0;
  // ledWindowMode 3 = boost (user, test 3): never narrower than Sony; STABLE widened to pSt + 4 subgrids after a loss.
  bool boosted = false;
  uint64_t boostSince = 0, lastLossUs = 0;
  int pBoost = 0; // period actually on the controller while boosted
  uint32_t boosts = 0, unboosts = 0;
};
static constexpr int k_ledBoostExtra = 4;                  // subgrids added to Sony's STABLE period (12 -> 16 = +200 us)
static constexpr uint64_t k_ledBoostHoldUs = 300000000ull; // stay boosted while a loss happened in the last 300 s
static LedWindowState g_ledWin[2];
static std::mutex g_ledWinMutex;

static bool LedWinActive() { return g_cfg.useSonyLedPeriods && (g_cfg.ledWindowMode >= 1 && g_cfg.ledWindowMode <= 3); }
static int LedBoostPeriod(const LedWindowState &st) { return std::min(st.pSt + k_ledBoostExtra, st.pBg); }

// Called with g_ledWinMutex held. Returns "" if eligible, else the first failing reason.
static const char *LedWinNotEligible(LedWindowState &st, bool isLeft, uint64_t now) {
  SenseController &sc = SenseController::GetControllerByIsLeft(isLeft);
  if (st.forcedOff) {
    return "selfTestOff";
  }
  uint64_t hs = sc.HealthySince();
  if (hs == 0) {
    return "degraded";
  }
  if (now - hs < st.needS * 1000000ull) {
    return "notHealthyLongEnough";
  }
  if (st.driftAtUs == 0 || now - st.driftAtUs > 600000000ull) {
    return "noDriftMeasurement";
  }
  if (st.driftUsPerS * 100.0 >= 150.0) {
    return "driftTooHigh";
  }
  if (SenseController::PassThroughActive(now)) {
    return "passthrough";
  }
  if (IsCalibratingCtx(isLeft ? 1 : 0)) {
    return "calibrating";
  }
  return "";
}

// Sony SET_SYNC_PHASE / ADJUST_BASE_TIME for this side (Sony periods active, after the calibration early-return).
// May modify the command (adaptive mode, BG->STABLE narrow / STABLE->BG undo).
static void LedWinOnSonyCommand(LedCommand *cmd, uint8_t commandSize, bool isLeft, const LibpadLedSync *ledSync) {
  if (!LedWinActive()) {
    return;
  }
  std::scoped_lock lock(g_ledWinMutex);
  LedWindowState &st = g_ledWin[isLeft ? 1 : 0];
  const char *side = isLeft ? "L" : "R";
  const uint64_t now = GetHostTimestamp();
  const int32_t sg = ledSync->oneSubGridTime;
  st.lastSonyCmdUs = now;

  if (cmd->type == CommandType::ADJUST_BASE_TIME) {
    if (st.sonyPhase == LedPhase::BG && st.measuring) {
      st.corrSum += cmd->payload.adjustTime.offset;
    }
    return;
  }
  if (cmd->type != CommandType::SET_SYNC_PHASE) {
    return;
  }
  // Only the 11-byte form carries an offset; shorter forms still change the phase.
  const bool hasOffset = commandSize >= 11;

  auto &sp = cmd->payload.syncPhase;
  const int prev = st.sonyPhase;
  const int ph = sp.phase;

  if (ph == LedPhase::BG) {
    st.pBg = sp.period;
    if (prev == LedPhase::STABLE) {
      // STABLE -> BG: drift measurement window (2b-8).
      st.stableDurUs = st.stableEnteredUs ? now - st.stableEnteredUs : 0;
      st.corrSum = 0;
      st.measuring = true;
      if (st.narrow && hasOffset) {
        int32_t adj = ((st.pSt - 9) * sg) / 2;
        sp.offset -= adj;
        st.narrow = false;
        st.widens++;
        PSVR2TK_DIAG(1, "[{}] LEDWIN widen at STABLE->BG (narrow for {}s): offset -{}us", side, (now - st.narrowSince) / 1000000, adj);
      }
      if (st.boosted) {
        if (hasOffset) {
          int32_t adj = ((st.pBoost - st.pSt) * sg) / 2;
          sp.offset += adj;
          PSVR2TK_DIAG(1, "[{}] LEDBOOST end at STABLE->BG (boosted for {}s, per {}): offset +{}us", side, (now - st.boostSince) / 1000000, st.pBoost, adj);
        } else {
          PSVR2TK_DIAG(1, "[{}] LEDBOOST end at STABLE->BG (short command, no offset fix)", side);
        }
        st.boosted = false;
        st.unboosts++;
      }
      st.narrow = false; // (a BG without offset leaves Sony's BG window as commanded)
      st.shadowNarrow = false;
    }
  } else if (ph == LedPhase::STABLE) {
    if (prev == LedPhase::STABLE && st.boosted) {
      // Sony re-commanded STABLE while we were boosted: its offset assumes its own period; keep the centre, end the boost.
      if (hasOffset) {
        sp.offset += ((st.pBoost - st.pSt) * sg) / 2;
      }
      st.boosted = false;
      st.unboosts++;
      PSVR2TK_DIAG(1, "[{}] LEDBOOST end: Sony re-commanded STABLE per {} (offset fixed: {})", side, sp.period, hasOffset ? 1 : 0);
    }
    st.pSt = sp.period;
    if (prev == LedPhase::BG) {
      if (st.measuring && hasOffset) {
        // Sony's 50*(10-pos) correction term = offset minus the centre-preserving period term.
        st.corrSum += sp.offset - ((st.pBg - st.pSt) * sg) / 2.0;
        st.measuring = false;
        if (st.stableDurUs >= 30000000ull) {
          st.driftUsPerS = std::fabs(st.corrSum) / (st.stableDurUs / 1e6);
          st.driftAtUs = now;
          PSVR2TK_DIAG(1, "[{}] STABLE drift={:.2f}us/s over {:.0f}s (correction {:.0f}us)", side, st.driftUsPerS, st.stableDurUs / 1e6, st.corrSum);
        }
      }
      st.stableEnteredUs = now;
      if (g_cfg.ledWindowMode == 3) {
        st.boosted = false;
        const bool recentLoss = st.lastLossUs != 0 && now - st.lastLossUs < k_ledBoostHoldUs;
        if (recentLoss && hasOffset && !st.forcedOff) {
          const int pb = LedBoostPeriod(st);
          int origOff = sp.offset;
          sp.period = static_cast<uint8_t>(pb);
          sp.offset += ((st.pSt - pb) * sg) / 2; // centre-preserving
          st.boosted = true;
          st.pBoost = pb;
          st.boostSince = now;
          st.boosts++;
          PSVR2TK_DIAG(1, "[{}] LEDBOOST at BG->STABLE: per {}->{} off {}->{} (loss {}s ago)", side, st.pSt, pb, origOff, sp.offset,
                       (now - st.lastLossUs) / 1000000);
        } else {
          PSVR2TK_DIAG(1, "[{}] LEDBOOST off at BG->STABLE: Sony per {} ({})", side, st.pSt,
                       st.forcedOff ? "selfTestOff" : (!hasOffset ? "shortCommand" : "no loss in 300 s"));
        }
        st.sonyPhase = ph;
        return;
      }
      const char *why = LedWinNotEligible(st, isLeft, now);
      if (why[0] == '\0' && !hasOffset) {
        why = "shortCommand";
      }
      if (why[0] == '\0' && st.pSt > 9) {
        int32_t adj = ((st.pSt - 9) * sg) / 2;
        if (g_cfg.ledWindowMode == 1) {
          int origPer = sp.period;
          int32_t origOff = sp.offset;
          sp.period = 9;
          sp.offset += adj;
          st.narrow = true;
          st.narrowSince = now;
          st.narrows++;
          PSVR2TK_DIAG(1, "[{}] LEDWIN narrow at BG->STABLE: per {}->9 off {}->{} (needS={} drift={:.2f}us/s)", side, origPer, origOff, sp.offset, st.needS,
                       st.driftUsPerS);
        } else {
          st.shadowNarrow = true;
          st.narrowSince = now;
          st.narrows++;
          PSVR2TK_DIAG(1, "[{}] LEDWIN would narrow at BG->STABLE: per {}->9 off +{} (needS={} drift={:.2f}us/s)", side, sp.period, adj, st.needS,
                       st.driftUsPerS);
        }
      } else {
        PSVR2TK_DIAG(1, "[{}] LEDWIN stays wide at BG->STABLE: {}", side, why[0] ? why : "period");
      }
    }
  } else {
    // PRESCAN / BROAD / ALL_OFF ...: the controller leaves BG/STABLE.
    if (st.boosted) {
      st.boosted = false;
      st.unboosts++;
      PSVR2TK_DIAG(1, "[{}] LEDBOOST end (phase {})", side, ph);
    }
    st.narrow = false;
    st.shadowNarrow = false;
    st.measuring = false;
  }
  st.sonyPhase = ph;
}

// Called from libpad_SetSyncLedBaseTimeHook (LED sync mutex held, not calibrating): widen immediately on a warning.
static void LedWinCheckWiden(LibpadTimeSync *timeSync, LibpadLedSync *ledSync) {
  if (!LedWinActive()) {
    return;
  }
  const bool isLeft = timeSync->isLeft != 0;
  const char *side = isLeft ? "L" : "R";
  SenseController &sc = SenseController::GetControllerByIsLeft(isLeft);
  const uint64_t now = GetHostTimestamp();
  uint64_t lastWarn = sc.LastWarnUs();
  uint64_t lastTracked = 0;
  bool tracking = sc.GetTrackingState(lastTracked);

  std::scoped_lock lock(g_ledWinMutex);
  LedWindowState &st = g_ledWin[isLeft ? 1 : 0];

  // needS halves back toward 60 s after 600 s without a widen.
  if (st.needS > 60 && st.lastWidenUs != 0 && now - st.lastWidenUs > 600000000ull && now - st.lastHalveUs > 600000000ull) {
    st.needS = std::max<uint64_t>(60, st.needS / 2);
    st.lastHalveUs = now;
    PSVR2TK_DIAG(1, "[{}] LEDWIN needS -> {}s (600 s without a widen)", side, st.needS);
  }

  if (g_cfg.ledWindowMode == 3) {
    // Boost: a loss while in STABLE -> widen this side's STABLE window right away (centre kept).
    if (st.boosted || st.forcedOff || st.sonyPhase != LedPhase::STABLE || st.lastLossUs == 0 || st.lastLossUs < st.stableEnteredUs) {
      return;
    }
    if (now - st.lastSonyCmdUs <= 50000 || now - st.lastInjectUs <= 200000) {
      return;
    }
    if (g_cfg.useEnhancedHaptics && !SenseController::PassThroughActive(now) && sc.GetLastSentLedSeq() != ledSync->seq) {
      return; // the previous LED command has not been sent yet
    }
    const int pb = LedBoostPeriod(st);
    LedCommand command = {};
    command.type = CommandType::SET_SYNC_PHASE;
    command.payload.syncPhase.phase = STABLE;
    command.payload.syncPhase.period = static_cast<uint8_t>(pb);
    memcpy(command.payload.syncPhase.leds, ledSync->leds, sizeof(command.payload.syncPhase.leds));
    command.payload.syncPhase.offset = ((st.pSt - pb) * ledSync->oneSubGridTime) / 2; // centre-preserving
    libpad_SetSyncLedCommand(timeSync, ledSync, &command, 11, isLeft);
    st.boosted = true;
    st.pBoost = pb;
    st.boostSince = now;
    st.boosts++;
    st.lastInjectUs = now;
    PSVR2TK_DIAG(1, "[{}] LEDBOOST injected in STABLE after a loss ({}ms ago): per {}->{} off {} (tracking={})", side, (now - st.lastLossUs) / 1000, st.pSt,
                 pb, command.payload.syncPhase.offset, tracking ? 1 : 0);
    return;
  }

  bool isNarrow = g_cfg.ledWindowMode == 1 ? st.narrow : st.shadowNarrow;
  if (!isNarrow || st.sonyPhase != LedPhase::STABLE) {
    return;
  }
  bool warned = lastWarn > st.narrowSince;
  if (!(warned || !tracking)) {
    return;
  }
  if (now - st.lastSonyCmdUs <= 50000 || now - st.lastInjectUs <= 200000) {
    return;
  }
  if (g_cfg.ledWindowMode == 1 && g_cfg.useEnhancedHaptics && !SenseController::PassThroughActive(now) && sc.GetLastSentLedSeq() != ledSync->seq) {
    return; // the previous LED command has not been sent yet
  }

  uint64_t narrowFor = now - st.narrowSince;
  if (narrowFor < 300000000ull) {
    st.needS = std::min<uint64_t>(st.needS * 2, 600);
  }
  st.lastWidenUs = now;
  st.widens++;
  const char *reason = !tracking ? "lost" : "warning";

  if (g_cfg.ledWindowMode == 2) {
    st.shadowNarrow = false;
    PSVR2TK_DIAG(1, "[{}] LEDWIN would widen ({}) after {}ms narrow -> needS={}s", side, reason, narrowFor / 1000, st.needS);
    return;
  }

  LedCommand command = {};
  command.type = CommandType::SET_SYNC_PHASE;
  command.payload.syncPhase.phase = STABLE;
  command.payload.syncPhase.period = static_cast<uint8_t>(st.pSt);
  memcpy(command.payload.syncPhase.leds, ledSync->leds, sizeof(command.payload.syncPhase.leds));
  command.payload.syncPhase.offset = -((st.pSt - 9) * ledSync->oneSubGridTime) / 2;
  libpad_SetSyncLedCommand(timeSync, ledSync, &command, 11, isLeft);
  st.narrow = false;
  st.lastInjectUs = now;
  PSVR2TK_DIAG(1, "[{}] LEDWIN widen injected ({}) after {}ms narrow: per 9->{} off {} -> needS={}s", side, reason, narrowFor / 1000, st.pSt,
               command.payload.syncPhase.offset, st.needS);
}

// Tracking lost: self-test of the injection (2 losses within 1 s after an injection -> adaptive mode off).
static void LedWinOnLost(bool isLeft, uint64_t now) {
  if (!LedWinActive() || (g_cfg.ledWindowMode != 1 && g_cfg.ledWindowMode != 3)) {
    return;
  }
  std::scoped_lock lock(g_ledWinMutex);
  LedWindowState &st = g_ledWin[isLeft ? 1 : 0];
  if (g_cfg.ledWindowMode == 3) {
    st.lastLossUs = now;
  }
  if (st.lastInjectUs != 0 && now >= st.lastInjectUs && now - st.lastInjectUs < 1000000) {
    st.injectFails++;
    PSVR2TK_DIAG(1, "[{}] LEDWIN self-test: lost {}ms after an injected widen ({}/2)", isLeft ? "L" : "R", (now - st.lastInjectUs) / 1000, st.injectFails);
    if (st.injectFails >= 2 && !st.forcedOff) {
      g_ledWin[0].forcedOff = g_ledWin[1].forcedOff = true;
      PSVR2TK_DIAG(1, "LEDWIN self-test failed twice -> adaptive LED windows OFF for this session (Sony-wide only)");
    }
  }
}

// useSonyLedPeriods=true (USER DECISION 16:55): Sony's own LED periods and phase offsets pass through unchanged
// (wider LED windows, centre-preserving offsets incl. Sony's 50*(10-pos) correction). Only timing is kept:
// the PRESCAN frame cycle is replaced by the tuned cycle captured when the controller last reached STABLE.
// Called with the LED command mutex held, after the calibration early-return.
static void LedCommandSonyPeriods(LibpadTimeSync *timeSync, LibpadLedSync *ledSync, LedCommand *ledCommand, uint8_t commandSize, bool isLeft) {
  int32_t controller = isLeft ? 1 : 0;
  LedCommand orig = *ledCommand;

  if (ledCommand->type == CommandType::SET_SYNC_PHASE) {
    if (ledCommand->payload.syncPhase.phase == LedPhase::PRESCAN) {
      // Only the 11-byte form carries a frame cycle (a size-7 command must not be written past its end).
      if (commandSize >= 11) {
        ledCommand->payload.syncPhase.frameCycle = controllerCtx[controller].tunedCycle;
      }
    } else if (ledCommand->payload.syncPhase.phase == LedPhase::STABLE) {
      // Store the new tuned frequency to make it so we work less on future led syncs.
      controllerCtx[controller].tunedCycle = ledSync->frameCycle;
    }
  }

  LedWinOnSonyCommand(ledCommand, commandSize, isLeft, ledSync);

  LogLedCommand(ledCommand, orig, commandSize, isLeft, ledSync);

  libpad_SetSyncLedCommand(timeSync, ledSync, ledCommand, commandSize, isLeft);
}
void libpad_SetSyncLedCommandHook(LibpadTimeSync *timeSync, LibpadLedSync *ledSync, LedCommand *ledCommand, uint8_t commandSize, bool isLeft) {
  static std::mutex ledCommandMutex;
  std::scoped_lock lock(ledCommandMutex);

  int32_t controller = isLeft ? 1 : 0;
  if (ledCommand->type == CommandType::SET_SYNC_PHASE) {
    TrackerResearch::OnSetSyncPhase(isLeft, ledCommand->payload.syncPhase.phase, GetHostTimestamp());
  }
  if (IsCalibratingCtx(controller)) {
    // Don't allow the driver to issue LED commands while calibrating.
    return;
  }

  // Health warnings from Sony's own LED decisions for this side (re-search / broad / off / big corrections).
  {
    const char *warn = nullptr;
    if (ledCommand->type == CommandType::SET_SYNC_PHASE) {
      uint8_t ph = ledCommand->payload.syncPhase.phase;
      if (ph == LedPhase::PRESCAN || ph == LedPhase::BROAD || ph == LedPhase::LED_ALL_OFF) {
        warn = ph == LedPhase::PRESCAN ? "sonyPrescan" : (ph == LedPhase::BROAD ? "sonyBroad" : "sonyAllOff");
      }
    } else if (ledCommand->type == CommandType::SYSTEM_CONTROL) {
      warn = "sonySysCtl";
    } else if (ledCommand->type == CommandType::ADJUST_BASE_TIME && std::abs(ledCommand->payload.adjustTime.offset) >= 250) {
      warn = "sonyAdjust";
    }
    if (warn != nullptr) {
      SenseController::GetControllerByIsLeft(isLeft).HealthWarn(warn);
    }
  }

  if (g_cfg.useSonyLedPeriods) {
    LedCommandSonyPeriods(timeSync, ledSync, ledCommand, commandSize, isLeft);
    return;
  }

  switch (ledCommand->type) {
  case CommandType::SET_SYNC_PHASE:
    // Use lower LED period time for better battery life.
    switch (ledCommand->payload.syncPhase.phase) {
    case LedPhase::PRESCAN:
      ledCommand->payload.syncPhase.period = k_prescanPhasePeriod;
      break;
    case LedPhase::BROAD:
      ledCommand->payload.syncPhase.period = k_broadPhasePeriod;
      break;
    case LedPhase::BG:
      ledCommand->payload.syncPhase.period = k_bgPhasePeriod;

      if (ledSync->phase == LedPhase::STABLE) {
        // If we're going from STABLE to BG, do the reverse of what we did going from BG to STABLE
        ledCommand->payload.syncPhase.offset = (ledSync->oneSubGridTime * (k_stablePhasePeriod - k_bgPhasePeriod));
      }

      break;
    case LedPhase::STABLE:
      ledCommand->payload.syncPhase.period = k_stablePhasePeriod;

      // Ensure we correctly line up with the center due to the difference in period
      ledCommand->payload.syncPhase.offset = (ledSync->oneSubGridTime * (k_bgPhasePeriod - k_stablePhasePeriod));

      // Store the new tuned frequency to make it so we work less on future led syncs.
      controllerCtx[controller].tunedCycle = ledSync->frameCycle;

      break;
    }

    if (ledCommand->payload.syncPhase.phase == LedPhase::PRESCAN) {
      ledCommand->payload.syncPhase.frameCycle = controllerCtx[controller].tunedCycle;
      Util::DriverLog("SET_SYNC_PHASE: phase={}, period={}, frameCycle={}, leds=[{},{},{},{}] {}", ledCommand->payload.syncPhase.phase,
                      ledCommand->payload.syncPhase.period, ledCommand->payload.syncPhase.frameCycle, ledCommand->payload.syncPhase.leds[0],
                      ledCommand->payload.syncPhase.leds[1], ledCommand->payload.syncPhase.leds[2], ledCommand->payload.syncPhase.leds[3], commandSize);
    } else {
      Util::DriverLog("SET_SYNC_PHASE: phase={}, period={}, offset={}, leds=[{},{},{},{}] {}", ledCommand->payload.syncPhase.phase,
                      ledCommand->payload.syncPhase.period, ledCommand->payload.syncPhase.offset, ledCommand->payload.syncPhase.leds[0],
                      ledCommand->payload.syncPhase.leds[1], ledCommand->payload.syncPhase.leds[2], ledCommand->payload.syncPhase.leds[3], commandSize);
    }

    break;
  case CommandType::SET_LEDS_IMMEDIATE:
    Util::DriverLog("SET_LEDS_IMMEDIATE: leds=[{},{},{},{}]", ledCommand->payload.setLeds.leds[0], ledCommand->payload.setLeds.leds[1],
                    ledCommand->payload.setLeds.leds[2], ledCommand->payload.setLeds.leds[3]);
    break;
  case CommandType::ADJUST_FRAME_CYCLE:
    Util::DriverLog("ADJUST_FRAME_CYCLE: adjustmentFactor={}", ledCommand->payload.adjustCycle.adjustmentFactor);
    break;
  case CommandType::ADJUST_BASE_TIME:
    Util::DriverLog("ADJUST_BASE_TIME: offset={}", ledCommand->payload.adjustTime.offset);
    break;
  case CommandType::ADJUST_TIME_AND_CYCLE:
    Util::DriverLog("ADJUST_TIME_AND_CYCLE: adjustmentFactor={}, offset={}, ledsync.frameCycle={}", ledCommand->payload.adjustTimeAndCycle.adjustmentFactor,
                    ledCommand->payload.adjustTimeAndCycle.offset, ledSync->frameCycle);
    break;
  case CommandType::SYSTEM_CONTROL:
    Util::DriverLog("SYSTEM_CONTROL: subCommand={}, subCommandPayload={}", ledCommand->payload.sysControl.subCommand,
                    ledCommand->payload.sysControl.subCommandPayload);
    break;
  default:
    break;
  }

  libpad_SetSyncLedCommand(timeSync, ledSync, ledCommand, commandSize, isLeft);
}

void (*libpad_SetSyncLedBaseTime)(LibpadTimeSync *timeSync, LibpadLedSync *ledSync) = nullptr;
// latencyCalibration=2: the previous (v2) state machine, recalibrating on every connect. Called with the LED sync
// mutex held.
static void LegacyCalibrationStep(LibpadTimeSync *timeSync, LibpadLedSync *ledSync) {
  int32_t controller = timeSync->isLeft ? 1 : 0;
  char controllerChar = timeSync->isLeft ? 'L' : 'R';
  uint64_t lastTrackedTimestamp;

  SenseController &senseController = SenseController::GetControllerByIsLeft(timeSync->isLeft);

  int32_t latencyOffset = senseController.GetLatencyOffset();
  size_t hasTimeOffset = senseController.GetHasTimestampOffset();
  bool isTracking = senseController.GetTrackingState(lastTrackedTimestamp);

  ControllerContext &ctx = controllerCtx[controller];

  auto resetCalibration = [&]() {
    senseController.SetLatencyOffset(-1);
    ctx.state = CalibrationState::Start;
    ctx.syncStartTime = GetHostTimestamp();
    ctx.lastSyncFrame = IrTrackerHooks::g_opticalFrameIndex[controller];
    ctx.searchLowerBound = 0;
    ctx.searchUpperBound = 16666;
    Util::DriverLog("[{}] Latency calibration has been reset.", controllerChar);
  };

  int32_t currentLedCount = IrTrackerHooks::g_controllerLedCount[controller];

  // TODO: calibration should be triggered via IPC
  static bool f9Pressed = false;
  if (GetAsyncKeyState(VK_F9) & 0x8000) {
    if (!f9Pressed) {
      controllerCtx[0].state = CalibrationState::Idle;
      controllerCtx[1].state = CalibrationState::Idle;
      SenseController::GetLeftController().SetLatencyOffset(-1);
      SenseController::GetRightController().SetLatencyOffset(-1);
      f9Pressed = true;
    }
  } else {
    f9Pressed = false;
  }

  const bool isConnected = senseController.IsConnected();
  if (!isConnected) {
    if (ctx.state != CalibrationState::Idle) {
      // NEW-5g: just stop. Do not call resetCalibration() here: it set the offset to -1, which (hasTimestampOffset
      // stays true after SetHandle(NULL,-1)) restarted calibration on the next call -> start/stop ping-pong.
      ctx.state = CalibrationState::Idle;
      Util::DriverLog("[{}] Controller disconnected, stopping latency calibration.", controllerChar);
    }
  }

  if (isConnected && hasTimeOffset && latencyOffset == -1 && ctx.state == CalibrationState::Idle) {
    ctx.state = CalibrationState::Start;
    senseController.SetLatencyOffset(0);
    ctx.syncStartTime = GetHostTimestamp();
    ctx.lastSyncFrame = IrTrackerHooks::g_opticalFrameIndex[controller];
    ctx.searchLowerBound = 0;
    ctx.searchUpperBound = 16666;
  }

  if (isConnected && ctx.state != CalibrationState::Idle && GetHostTimestamp() - ctx.syncStartTime > 300000) {
    // Force to PRESCAN phase while calibrating.
    ledSync->phase = PRESCAN;
    ledSync->period = k_prescanPhasePeriod;

    int32_t fullWindow = (ledSync->oneSubGridTime * static_cast<int32_t>(ledSync->period)) + ledSync->camExposure;

    if (IrTrackerHooks::g_opticalFrameIndex[controller] - ctx.lastSyncFrame >= 4) {
      int32_t newLatencyOffset = 0;

      switch (ctx.state) {
      case CalibrationState::Idle:
        break;

      case CalibrationState::Start:
        ctx.thresholdLedCount = currentLedCount + 3;
        ctx.state = CalibrationState::FindInitialOnPoint;
        break;

      case CalibrationState::FindInitialOnPoint: {
        newLatencyOffset = latencyOffset + fullWindow;

        if (currentLedCount > ctx.thresholdLedCount) { // LEDs are on, we found a point
          ctx.searchUpperBound = latencyOffset;
          ctx.searchLowerBound = latencyOffset - fullWindow;
          Util::DriverLog("[{}] Found initial on point32_t at {}. Searching for left edge.", controllerChar, latencyOffset);
          ctx.state = CalibrationState::BinarySearchLeftEdge;

        } else { // LEDs are off
          senseController.SetLatencyOffset(newLatencyOffset);
          ctx.searchLowerBound = newLatencyOffset;
          if (ctx.searchUpperBound - ctx.searchLowerBound < fullWindow / 2) {
            Util::DriverLog("[{}] Could not find an initial on point.", controllerChar);
            resetCalibration();
          }
          break;
        }

        [[fallthrough]];
      }

      case CalibrationState::BinarySearchLeftEdge: {
        if (currentLedCount > ctx.thresholdLedCount) { // LEDs are on
          ctx.searchUpperBound = latencyOffset;
        } else { // LEDs are off
          ctx.searchLowerBound = latencyOffset;
        }

        newLatencyOffset = (ctx.searchLowerBound + ctx.searchUpperBound) / 2;

        if (ctx.searchUpperBound - ctx.searchLowerBound < 25) {
          ctx.leftEdge = newLatencyOffset;
          Util::DriverLog("[{}] Found left edge at {}", controllerChar, ctx.leftEdge);
          ctx.searchLowerBound = ctx.leftEdge + static_cast<int32_t>(fullWindow * 0.9);
          ctx.searchUpperBound = ctx.leftEdge + static_cast<int32_t>(fullWindow * 1.1);
          ctx.state = CalibrationState::BinarySearchRightEdge;
          // The next measurement must be taken inside the right-edge range, not at the left edge.
          senseController.SetLatencyOffset((ctx.searchLowerBound + ctx.searchUpperBound) / 2);
        } else {
          senseController.SetLatencyOffset(newLatencyOffset);
          break;
        }

        break;
      }

      case CalibrationState::BinarySearchRightEdge: {
        if (currentLedCount > ctx.thresholdLedCount) { // LEDs are on
          ctx.searchLowerBound = latencyOffset;
        } else { // LEDs are off
          ctx.searchUpperBound = latencyOffset;
        }

        newLatencyOffset = (ctx.searchLowerBound + ctx.searchUpperBound) / 2;

        if (ctx.searchUpperBound - ctx.searchLowerBound < 25) {
          ctx.rightEdge = newLatencyOffset;
          Util::DriverLog("[{}] Found right edge at {}", controllerChar, ctx.rightEdge);
          ctx.state = CalibrationState::ConfirmLeftEdgeOuter;
          senseController.SetLatencyOffset(ctx.leftEdge - 50);
        } else {
          senseController.SetLatencyOffset(newLatencyOffset);
        }

        break;
      }

      case CalibrationState::ConfirmLeftEdgeOuter:
        if (currentLedCount > ctx.thresholdLedCount) { // Should be off
          Util::DriverLog("[{}] Left edge confirmation failed (outer).", controllerChar);
          resetCalibration();
          break;
        }
        Util::DriverLog("[{}] Left edge confirmation passed (outer).", controllerChar);
        ctx.state = CalibrationState::ConfirmLeftEdgeInner;
        senseController.SetLatencyOffset(ctx.leftEdge + 50);
        break;

      case CalibrationState::ConfirmLeftEdgeInner:
        if (currentLedCount <= ctx.thresholdLedCount) { // Should be on
          Util::DriverLog("[{}] Left edge confirmation failed (inner).", controllerChar);
          resetCalibration();
          break;
        }
        Util::DriverLog("[{}] Left edge confirmation passed (inner).", controllerChar);
        ctx.state = CalibrationState::ConfirmRightEdgeOuter;
        senseController.SetLatencyOffset(ctx.rightEdge + 50);
        break;

      case CalibrationState::ConfirmRightEdgeOuter:
        if (currentLedCount > ctx.thresholdLedCount) { // Should be off
          Util::DriverLog("[{}] Right edge confirmation failed (outer).", controllerChar);
          resetCalibration();
          break;
        }
        Util::DriverLog("[{}] Right edge confirmation passed (outer).", controllerChar);
        senseController.SetLatencyOffset(ctx.rightEdge - 50);
        ctx.state = CalibrationState::ConfirmRightEdgeInner;
        break;

      case CalibrationState::ConfirmRightEdgeInner:
        if (currentLedCount <= ctx.thresholdLedCount) { // Should be on
          Util::DriverLog("[{}] Right edge confirmation failed (inner).", controllerChar);
          resetCalibration();
          break;
        }
        Util::DriverLog("[{}] Right edge confirmation passed (inner).", controllerChar);
        ctx.state = CalibrationState::Finalize;
        [[fallthrough]];

      case CalibrationState::Finalize:
        ctx.state = CalibrationState::Idle;

        int32_t finalOffset = ctx.leftEdge + (ctx.rightEdge - ctx.leftEdge) / 2;

        senseController.SetLatencyOffset(finalOffset);
        senseController.SetInputLatency(finalOffset);

        Util::DriverLog("[{}] Final latency offset: {} microseconds. LED on time: actual: {} expected: {}", controllerChar, finalOffset,
                        ctx.rightEdge - ctx.leftEdge, fullWindow);

        {
          LibpadTimeSync *controllerTimeSync;
          LibpadLedSync *controllerLedSync;

          senseController.GetLibpadSyncs(controllerTimeSync, controllerLedSync);

          if (controllerTimeSync != nullptr && controllerLedSync != nullptr) {
            LedCommand command = {};
            command.type = CommandType::SET_SYNC_PHASE;
            command.payload.syncPhase.phase = PRESCAN;
            command.payload.syncPhase.period = k_prescanPhasePeriod;
            memset(command.payload.syncPhase.leds, 0xFF, sizeof(command.payload.syncPhase.leds));

            libpad_SetSyncLedCommand(controllerTimeSync, controllerLedSync, &command,
                                     sizeof(command.type) + sizeof(command.payload.syncPhase) - sizeof(command.payload.syncPhase.frameCycle),
                                     senseController.isLeft);

            TrackerResearch::RequestRetrack(senseController.isLeft, "calibration");
          }
        }
        break;
      }

      if (ctx.state != CalibrationState::Idle) {
        LedCommand command = {};
        command.type = CommandType::SET_SYNC_PHASE;
        command.payload.syncPhase.phase = PRESCAN;
        command.payload.syncPhase.period = k_prescanPhasePeriod;
        memset(command.payload.syncPhase.leds, 0xFF, sizeof(command.payload.syncPhase.leds));

        libpad_SetSyncLedCommand(timeSync, ledSync, &command,
                                 sizeof(command.type) + sizeof(command.payload.syncPhase) - sizeof(command.payload.syncPhase.frameCycle), timeSync->isLeft);

        Util::DriverLog("[{}] Latency Offset is currently at {} microseconds. Current LED count: {} Threshold: {} Step: {}", controllerChar,
                        senseController.GetLatencyOffset(), currentLedCount, ctx.thresholdLedCount, (int)ctx.state);

        ctx.lastSync = GetHostTimestamp();
        ctx.lastSyncFrame = IrTrackerHooks::g_opticalFrameIndex[controller];
      }
    }
  } else if (ctx.state != CalibrationState::Idle) {
    // Ensure LEDs are off before we start calibration
    ledSync->phase = LED_ALL_OFF;
    ledSync->seq++;

    // Set threshold LED count.
    // Also add a small margin of error.
    if (ctx.state == CalibrationState::Start) {
      ctx.thresholdLedCount = currentLedCount + 3;
    }
  } else if (GetHostTimestamp() - ctx.lastSync < 500000) {
    // If we haven't tracked in the last half of a second, reset the calibration.
    if (!isTracking && static_cast<int64_t>(GetHostTimestamp() - lastTrackedTimestamp) > 500000) {
      Util::DriverLog("[{}] Reset latency calibration due to controller not tracking. {}", controllerChar,
                      static_cast<int64_t>(GetHostTimestamp() - lastTrackedTimestamp));
      resetCalibration();
    }
  }

}

// Re-search this side after a calibration (per-controller tracker helper, replaces the 0x35b9f5 write).
static void RequestRetrackAfterCalibration(int32_t controller) { TrackerResearch::RequestRetrack(controller == 1, "calibration"); }

// Sends the calibration's PRESCAN command (period 32, all LEDs) so the new latency offset takes effect now.
static void SendCalibrationPrescan(LibpadTimeSync *timeSync, LibpadLedSync *ledSync, bool isLeft) {
  LedCommand command = {};
  command.type = CommandType::SET_SYNC_PHASE;
  command.payload.syncPhase.phase = PRESCAN;
  command.payload.syncPhase.period = k_prescanPhasePeriod;
  memset(command.payload.syncPhase.leds, 0xFF, sizeof(command.payload.syncPhase.leds));
  libpad_SetSyncLedCommand(timeSync, ledSync, &command, sizeof(command.type) + sizeof(command.payload.syncPhase) - sizeof(command.payload.syncPhase.frameCycle),
                           isLeft);
}

static const char *CalPlanName(LatencyCalibrator::Plan p) {
  switch (p) {
  case LatencyCalibrator::Plan::Anchor:
    return "anchor";
  case LatencyCalibrator::Plan::Sweep:
    return "sweep";
  case LatencyCalibrator::Plan::Left:
    return "left";
  case LatencyCalibrator::Plan::RightLower:
    return "rightLower";
  case LatencyCalibrator::Plan::Right:
    return "right";
  case LatencyCalibrator::Plan::Confirm:
    return "confirm";
  }
  return "?";
}

static constexpr uint64_t k_calBackoffUs[5] = {1000000, 2000000, 4000000, 8000000, 30000000};

// latencyCalibration=1 (CAL-gating + 5b/5c): calibrate rarely, only while the side is tracked, never in a loop.
// Called with the LED sync mutex held.
static void GatedCalibrationStep(LibpadTimeSync *timeSync, LibpadLedSync *ledSync) {
  const bool isLeft = timeSync->isLeft != 0;
  const int32_t controller = isLeft ? 1 : 0;
  const char *side = isLeft ? "L" : "R";
  SenseController &senseController = SenseController::GetControllerByIsLeft(isLeft);
  ControllerContext &ctx = controllerCtx[controller];
  LatencyCalibrator &cal = ctx.cal;
  const uint64_t now = GetHostTimestamp();
  const bool connected = senseController.IsConnected();

  // TODO: calibration should be triggered via IPC. F9: recalibrate both sides (clears the back-off).
  static bool f9Pressed = false;
  if (GetAsyncKeyState(VK_F9) & 0x8000) {
    if (!f9Pressed) {
      f9Pressed = true;
      for (int i = 0; i < 2; i++) {
        controllerCtx[i].fails = 0;
        controllerCtx[i].attemptsThisTrigger = 0;
        controllerCtx[i].nextAttemptUs = 0;
        controllerCtx[i].sweepUsed = false;
        SenseController::GetControllerByIsLeft(i == 1).SetNeedsCalibration(true);
      }
      PSVR2TK_DIAG(1, "cal F9: recalibration requested for both sides");
    }
  } else {
    f9Pressed = false;
  }

  if (connected && !ctx.wasConnected) {
    // New connection = new trigger.
    ctx.connectSeenUs = now;
    ctx.attemptsThisTrigger = 0;
    ctx.sweepUsed = false;
    ctx.nextAttemptUs = 0;
  }
  ctx.wasConnected = connected;

  auto apply = [&](const LatencyCalibrator::Action &a) {
    if (a.setOffset) {
      senseController.SetLatencyOffset(a.offset);
      if (connected) {
        SendCalibrationPrescan(timeSync, ledSync, isLeft);
      }
      if (a.result == 0) {
        PSVR2TK_DIAG(2, "[{}] cal probe plan={} off={} lastVotes={}", side, CalPlanName(cal.GetPlan()), a.offset, cal.LastVotes());
      }
    }
    if (a.result == 1) {
      SenseController::s_lastGoodLatency[controller] = a.offset;
      senseController.SetInputLatency(a.offset);
      senseController.SetNeedsCalibration(false);
      ctx.fails = 0;
      ctx.attemptsThisTrigger = 0;
      uint32_t v = cal.ConfirmVotes();
      PSVR2TK_DIAG(1, "[{}] cal final={} left={} right={} width={} votes={}{}{}{} probes={} reprobes={} dur={}ms", side, a.offset, cal.Left(), cal.Right(),
                   cal.Right() - cal.Left(), v & 0xF, (v >> 4) & 0xF, (v >> 8) & 0xF, (v >> 12) & 0xF, cal.Probes(), cal.Reprobes(), (now - cal.StartUs()) / 1000);
      // Re-search with the new offset (the LEDs were held in PRESCAN during the attempt).
      RequestRetrackAfterCalibration(controller);
    } else if (a.result == -1) {
      ctx.fails++;
      ctx.attemptsThisTrigger++;
      uint64_t backoff = k_calBackoffUs[std::min(ctx.fails - 1, 4)];
      ctx.nextAttemptUs = now + backoff;
      PSVR2TK_DIAG(1, "[{}] cal abort reason={} plan={} after {}ms probes={} -> offset restored to {}, attempt {}/3, backoff {}s", side, a.reason,
                   CalPlanName(cal.GetPlan()), (now - cal.StartUs()) / 1000, cal.Probes(), a.offset, ctx.attemptsThisTrigger, backoff / 1000000);
      if (ctx.attemptsThisTrigger >= 3 && senseController.NeedsCalibration()) {
        senseController.SetNeedsCalibration(false);
        PSVR2TK_DIAG(1, "[{}] cal gave up for this connection after 3 failed attempts; keeping offset {}", side, a.offset);
      }
      if (connected) {
        RequestRetrackAfterCalibration(controller);
      }
    }
  };

  if (cal.Active()) {
    if (!connected) {
      LatencyCalibrator::Action a = cal.Cancel("disconnected");
      senseController.SetLatencyOffset(a.offset);
      PSVR2TK_DIAG(1, "[{}] cal abort reason=disconnected", side);
    } else {
      // Hold the LEDs in PRESCAN with the calibration period while probing (Sony's LED commands are blocked).
      ledSync->phase = PRESCAN;
      ledSync->period = k_prescanPhasePeriod;
      uint64_t frame = IrTrackerHooks::g_opticalFrameIndex[controller];
      if (frame != ctx.lastSyncFrame) {
        uint64_t delta = frame - ctx.lastSyncFrame;
        ctx.lastSyncFrame = frame;
        apply(cal.OnFrame(IrTrackerHooks::g_controllerLedCount[controller], delta, now));
      }
    }
    senseController.SetCalibrating(cal.Active());
    return;
  }

  senseController.SetCalibrating(false);

  // ---- gates (all must hold)
  if (!connected || !senseController.GetHasTimestampOffset() || now < ctx.nextAttemptUs || SenseController::PassThroughActive(now)) {
    return;
  }
  uint64_t lastTracked = 0;
  bool tracking = senseController.GetTrackingState(lastTracked);
  bool trackedNow = tracking && now >= lastTracked && now - lastTracked < 200000;

  bool sweep = false;
  if (senseController.NeedsCalibration() && trackedNow) {
    // Normal path: only on a HEALTHY link (no calibration start while DEGRADED).
    if (!senseController.IsHealthy()) {
      return;
    }
    sweep = false;
  } else if (!trackedNow && !ctx.sweepUsed && SenseController::s_lastGoodLatency[controller] < 0) {
    // Escape hatch: this side untracked for 10 s while the other side is tracked (HMD awake): maybe the fallback offset
    // is wrong for this controller -> ONE legacy-style sweep from 0.
    uint64_t since = lastTracked > ctx.connectSeenUs ? lastTracked : ctx.connectSeenUs;
    uint64_t otherLast = 0;
    bool otherTracking = SenseController::GetControllerByIsLeft(!isLeft).GetTrackingState(otherLast);
    bool otherTracked = otherTracking && now >= otherLast && now - otherLast < 1000000;
    if (!(otherTracked && now - since >= 10000000)) {
      return;
    }
    sweep = true;
    ctx.sweepUsed = true;
    PSVR2TK_DIAG(1, "[{}] cal escape hatch: untracked for {}ms while the other side is tracked -> one sweep attempt from 0", side, (now - since) / 1000);
  } else {
    return;
  }

  int32_t fullWindow = (ledSync->oneSubGridTime * k_prescanPhasePeriod) + ledSync->camExposure;
  int32_t anchor = senseController.GetLatencyOffset();
  ctx.lastSyncFrame = IrTrackerHooks::g_opticalFrameIndex[controller];
  PSVR2TK_DIAG(1, "[{}] cal attempt start mode={} anchor={} fullWindow={} attempt={}/3", side, sweep ? "sweep" : "anchor", anchor, fullWindow,
               ctx.attemptsThisTrigger + 1);
  senseController.SetCalibrating(true);
  senseController.HealthWarn("calibration");
  apply(cal.Start(anchor, fullWindow, now, sweep));
}

void libpad_SetSyncLedBaseTimeHook(LibpadTimeSync *timeSync, LibpadLedSync *ledSync) {
  static std::mutex ledSyncMutex;
  std::scoped_lock lock(ledSyncMutex);

  SenseController &senseController = SenseController::GetControllerByIsLeft(timeSync->isLeft);
  senseController.SetLibpadSyncs(timeSync, ledSync);

  if (g_cfg.latencyCalibration == 2) {
    LegacyCalibrationStep(timeSync, ledSync);
    senseController.SetCalibrating(controllerCtx[timeSync->isLeft ? 1 : 0].state != CalibrationState::Idle);
  } else if (g_cfg.latencyCalibration == 1) {
    GatedCalibrationStep(timeSync, ledSync);
  }
  // latencyCalibration=0: never calibrate (fallback / last good offset).

  if (!IsCalibratingCtx(timeSync->isLeft ? 1 : 0)) {
    LedWinCheckWiden(timeSync, ledSync);
  }

  // This call uses libpad_hostToDevice, which will factor in the updated latencyOffset.
  libpad_SetSyncLedBaseTime(timeSync, ledSync);
}

void (*logDeviceTrackingState)(void *session, int32_t deviceType, uint64_t timestamp, void *previousPose, void *previousMeta, void *currentPose,
                               void *currentMeta) = nullptr;
void logDeviceTrackingStateHook(void *session, int32_t deviceType, uint64_t timestamp, void *previousPose, void *previousMeta, void *currentPose,
                                void *currentMeta) {
  char *trackingFlag = reinterpret_cast<char *>(currentMeta) + 0x8;

  int32_t controller = -1;

  if (deviceType == k_driverDeviceTypeSenseLeft) {
    controller = 0;
  } else if (deviceType == k_driverDeviceTypeSenseRight) {
    controller = 1;
  }

  if (controller != -1) {
    SenseController &senseController = SenseController::GetControllerByIsLeft(controller == 0 ? true : false);
    bool isTracking = (*trackingFlag == 9);

    uint64_t now = GetHostTimestamp();
    {
      // Sony's own lost/tracked rule (FUN_180161520 prints [CONT_x] Lost/Boot from this): pose valid byte at pose+0x4C
      // and state (meta+8) >= 4. Used by the fast re-search gate (test 3: state 4..8 is still tracked).
      const int state = *reinterpret_cast<int32_t *>(reinterpret_cast<char *>(currentMeta) + 0x8);
      const bool poseValid = currentPose != nullptr && *(reinterpret_cast<char *>(currentPose) + 0x4C) != 0;
      const bool sonyTracked = poseValid && state >= 4;
      const int prevState = senseController.GetLastTrackState();
      int sedge = senseController.SetSonyTracked(sonyTracked, state, now);
      if (prevState != state) {
        // state 9 = full; 4..8 = tracked but partial; < 4 = lost (Sony). Rate-limited: one line per 2 s per side.
        PSVR2TK_DIAG_RL(1, 2000, controller == 0, "[{}] track state {} -> {}{}", controller == 0 ? "L" : "R", prevState, state,
                        sedge < 0 ? " (Sony lost)" : (sedge > 0 ? " (Sony tracked)" : ""));
      }
    }
    int edge = senseController.SetIsTracking(isTracking, now);
    if (edge != 0) {
      if (edge < 0) {
        senseController.HealthWarn("lost");
        LedWinOnLost(senseController.isLeft, now);
      }
      TrackerResearch::OnTrackingEdge(senseController.isLeft, edge > 0, now);
      PSVR2TK_DIAG(2, "[{}] tracking {}", senseController.isLeft ? "L" : "R", edge > 0 ? "regained" : "lost");
    }
  }

  logDeviceTrackingState(session, deviceType, timestamp, previousPose, previousMeta, currentPose, currentMeta);
}

int32_t (*libpad_SendOutputReport)(int32_t device, const uint8_t *buffer, uint16_t size) = nullptr;

// Calls libpad's original send (Sony's send thread) and, with diagnostics on, logs calls slower than 500 ms (6b/NEW-6g).
static int32_t TimedSendOutputReport(int32_t device, const uint8_t *buffer, uint16_t size) {
  if (g_diagLevel < 1) {
    return libpad_SendOutputReport(device, buffer, size);
  }
  uint64_t t0 = GetHostTimestamp();
  int32_t ret = libpad_SendOutputReport(device, buffer, size);
  uint64_t dt = GetHostTimestamp() - t0;
  if (dt > 500000) {
    PSVR2TK_DIAG_RL(1, 1000, false, "libpad SendOutputReport took {}ms size={} padHandle={} ret={:#x}", dt / 1000, size, device, static_cast<uint32_t>(ret));
  }
  return ret;
}

// Timing-only wrapper, installed when enhanced haptics are off (the call is passed through unchanged).
int32_t libpad_SendOutputReportTimingHook(int32_t device, const uint8_t *buffer, uint16_t size) { return TimedSendOutputReport(device, buffer, size); }

int32_t libpad_SendOutputReportHook(int32_t device, const uint8_t *buffer, uint16_t size) {
  if (size != sizeof(SenseControllerPCModePacket_t)) {
    return TimedSendOutputReport(device, buffer, size);
  }

  try {
    SenseController &controller = SenseController::GetControllerByPadHandle(device);
    if (controller.GetHandle() == NULL) {
      return TimedSendOutputReport(device, buffer, size);
    }
    controller.SetTrackingControllerSettings(reinterpret_cast<const SenseControllerPCModePacket_t *>(buffer));

    if (SenseController::PassThroughFeatureOn()) {
      // BTPOLICY: libpad has given us settings for this connection.
      controller.SetPrimed();
      if (SenseController::PassThroughActive(GetHostTimestamp())) {
        // Connect window / after a stall: Sony's own send path (stock behaviour).
        return TimedSendOutputReport(device, buffer, size);
      }
    }
  } catch (const std::runtime_error &) {
    // No controller with the given pad handle.
    return 0x8001002b;
  }

  return 0;
}

static int (*g_fn_libpadIsInitialized)() = nullptr;
static uint64_t (*g_fn_libpadResendDeviceSettings)(int32_t padHandle, uint64_t hostTimestamp) = nullptr;
static void (*g_fn_libpadAppendReceiveDataSense)(int32_t padHandle, ProcessedControllerState *pState, uint8_t isBt) = nullptr;
static int32_t (*g_fn_libpadCreateDeviceSense)(int32_t padHandle, uint16_t devType, uint16_t subId1, uint32_t devInterface, void *param_132, void *param_1b4,
                                               uint32_t isBt, const void *calibInfo, uint8_t flag) = nullptr;
static void (*g_fn_libpadFreeDevice)(int32_t padHandle) = nullptr;
static char (*g_fn_isSense)(uint16_t vid, uint16_t pid) = nullptr;
static int (*g_fn_libpadDisconnect)(void *pDev, int32_t reason) = nullptr;
static int (*g_fn_checkReportSize)(void *pDev, size_t reportSize, uint32_t caps) = nullptr;
static int (*g_fn_checkSupportedFeatureReport)(void *pDev, void *pMem, uint16_t caps) = nullptr;
static void (*g_fn_libpadFreeHidDevice)(void *pDev) = nullptr;
static void (*g_fn_freeThreadHandle)(uintptr_t threadHandle) = nullptr;
static int (*g_fn_getFirmwareInfo)(void *pDev, void *pBuf, size_t size, uint8_t isBt) = nullptr;
static void (*g_fn_parseSenseInputReport)(void *pDev, const void *pReport, uint32_t size, uint8_t isBt, ProcessedControllerState *pState) = nullptr;
static void (*g_fn_parseCalibration)(void *pOutCalib, const void *pFeatureBuf, int32_t chunkIndex) = nullptr;
static int (*g_fn_libpadDeviceLock)() = nullptr;
static int (*g_fn_libpadDeviceUnlock)() = nullptr;
static char (*g_fn_hasCrcErrorOnBtHid)(uint8_t reportType, const void *pData, uint32_t size) = nullptr;

static uint8_t *g_p_InputDeviceReportThreadLoop = nullptr;
static uint8_t *g_p_StopThread = nullptr;
static uintptr_t *g_p_deviceThreads = nullptr;

static void ResolveLibpadSymbols(uintptr_t baseAddress) {
  g_fn_libpadIsInitialized = decltype(g_fn_libpadIsInitialized)(baseAddress + 0x1BC440);
  g_fn_libpadResendDeviceSettings = decltype(g_fn_libpadResendDeviceSettings)(baseAddress + 0x1C1720);
  g_fn_libpadAppendReceiveDataSense = decltype(g_fn_libpadAppendReceiveDataSense)(baseAddress + 0x1C6EE0);
  g_fn_libpadCreateDeviceSense = decltype(g_fn_libpadCreateDeviceSense)(baseAddress + 0x1C7B10);
  g_fn_libpadFreeDevice = decltype(g_fn_libpadFreeDevice)(baseAddress + 0x1C7E90);
  g_fn_isSense = decltype(g_fn_isSense)(baseAddress + 0x1C9440);
  g_fn_libpadDisconnect = decltype(g_fn_libpadDisconnect)(baseAddress + 0x1CA7E0);
  g_fn_checkReportSize = decltype(g_fn_checkReportSize)(baseAddress + 0x1CC9F0);
  g_fn_checkSupportedFeatureReport = decltype(g_fn_checkSupportedFeatureReport)(baseAddress + 0x1CCA80);
  g_fn_libpadFreeHidDevice = decltype(g_fn_libpadFreeHidDevice)(baseAddress + 0x1CE6C0);
  g_fn_freeThreadHandle = decltype(g_fn_freeThreadHandle)(baseAddress + 0x1CE8A0);
  g_fn_getFirmwareInfo = decltype(g_fn_getFirmwareInfo)(baseAddress + 0x1CFCA0);
  g_fn_parseSenseInputReport = decltype(g_fn_parseSenseInputReport)(baseAddress + 0x1D1D10);
  g_fn_parseCalibration = decltype(g_fn_parseCalibration)(baseAddress + 0x1D2A90);
  g_fn_libpadDeviceLock = decltype(g_fn_libpadDeviceLock)(baseAddress + 0x1D42D0);
  g_fn_libpadDeviceUnlock = decltype(g_fn_libpadDeviceUnlock)(baseAddress + 0x1D4300);
  g_fn_hasCrcErrorOnBtHid = decltype(g_fn_hasCrcErrorOnBtHid)(baseAddress + 0x1D43F0);

  g_p_InputDeviceReportThreadLoop = decltype(g_p_InputDeviceReportThreadLoop)(baseAddress + 0x5B1577);
  g_p_StopThread = decltype(g_p_StopThread)(baseAddress + 0x5B157A);
  g_p_deviceThreads = decltype(g_p_deviceThreads)(baseAddress + 0x5CAD80);
}

struct PadContext {
  uintptr_t unk0;
  int32_t padHandle;
  uint32_t unk0C;
  HANDLE hidHandle;
  uintptr_t threadId;
  uint16_t vid;
  uint16_t pid;
  uint32_t devInterface;
  uint8_t unk28[0x10A];
  uint8_t param_132[0x82];
  uint8_t param_1b4[1];
};

static const char *LedPhaseName(int phase) {
  switch (phase) {
  case 0:
    return "INIT";
  case 1:
    return "PRESCAN";
  case 2:
    return "BROAD";
  case 3:
    return "BG";
  case 4:
    return "STABLE";
  case 5:
    return "ALL_OFF";
  case 6:
    return "ALL_ON";
  default:
    return "?";
  }
}

// Called by the device thread whenever the link profiler closed a 10 s window: feeds the health monitor and prints
// the per-side summary line ('[PSVR2TK-DIAG] [L] sum ...').
static void OnLinkWindowClosed(SenseController &senseController, uint64_t now) {
  if (g_diagLevel < 1) {
    return;
  }
  const bool isLeft = senseController.isLeft;
  const char *side = isLeft ? "L" : "R";
  const int controller = isLeft ? 1 : 0;

  LibpadTimeSync *ts = nullptr;
  LibpadLedSync *ls = nullptr;
  senseController.GetLibpadSyncs(ts, ls);
  int phase = ls ? static_cast<int>(ls->phase) : -1;
  int period = ls ? static_cast<int>(ls->period) : -1;

  uint32_t lost = 0, regained = 0;
  senseController.GetTrackingCounts(lost, regained);
  uint64_t lastTracked = 0;
  bool tracking = senseController.GetTrackingState(lastTracked);

  std::string calStr;
  const ControllerContext &ctx = controllerCtx[controller];
  if (g_cfg.latencyCalibration == 2) {
    calStr = std::format("legacy:{}", static_cast<int>(ctx.state));
  } else if (g_cfg.latencyCalibration == 0) {
    calStr = "off";
  } else if (ctx.cal.Active()) {
    calStr = std::string("run:") + CalPlanName(ctx.cal.GetPlan());
  } else if (senseController.NeedsCalibration()) {
    calStr = "pending";
  } else {
    calStr = SenseController::s_lastGoodLatency[controller] >= 0 ? "done" : "fallback";
  }

  uint32_t relocks = 0;
  double driftPpm = 0;
  bool acquired = false;
  senseController.GetClockStats(relocks, driftPpm, acquired);

  bool healthy = false, holdActive = false;
  const char *lastWarn = "";
  uint32_t warns = 0, episodes = 0;
  senseController.GetHealthStats(healthy, lastWarn, warns, episodes, holdActive);

  std::string ledwin = "off";
  if (LedWinActive()) {
    std::scoped_lock lock(g_ledWinMutex);
    const LedWindowState &st = g_ledWin[controller];
    if (g_cfg.ledWindowMode == 3) {
      ledwin = std::format("boost:{} per={} boosts={} ends={}", st.boosted ? "WIDE+" : "sony", st.boosted ? st.pBoost : st.pSt, st.boosts, st.unboosts);
    } else
    ledwin = std::format("{}{} needS={} drift={} n/w={}/{}", g_cfg.ledWindowMode == 1 ? "adaptive" : "shadow",
                         (g_cfg.ledWindowMode == 1 ? st.narrow : st.shadowNarrow) ? ":NARROW" : ":wide", st.needS,
                         st.driftAtUs ? std::format("{:.2f}", st.driftUsPerS) : std::string("-"), st.narrows, st.widens);
    if (st.forcedOff) {
      ledwin += " selfTestOff";
    }
  }

  uint32_t parked = 0, drops = 0, discards = 0;
  senseController.GetSendStats(parked, drops, discards);

  const LinkWindowResult &w = senseController.Profiler().LastWindow();
  PSVR2TK_DIAG(1,
               "[{}] sum led={}({}) per={} tracking={} lost={} regained={} | cal={} latOff={} inLat={} | clk acq={} relocks={} drift={:+.1f}ppm hold={} | "
               "health={} lastWarn={} warns={} episodes={} | ledwin={} | stalls={} passthrough={} lateTicks={} parked={} drops={} discards={} | "
               "retrack={} fast={} staleBlocked={} | link={}",
               side, LedPhaseName(phase), phase, period, tracking ? 1 : 0, lost, regained, calStr, senseController.GetLatencyOffset(),
               senseController.GetInputLatency(), acquired ? 1 : 0, relocks, driftPpm, holdActive ? 1 : 0, healthy ? "HEALTHY" : "DEGRADED", lastWarn, warns,
               episodes, ledwin, senseController.GetStallCount(), SenseController::PassThroughActive(now) ? 1 : 0, SenseController::s_lateTickResyncs.load(),
               parked, drops, discards, TrackerResearch::RetrackCount(isLeft), TrackerResearch::FastResearchCount(isLeft),
               TrackerResearch::StaleBlockedCount(isLeft), w.healthy ? std::string("ok") : w.reasons);
}

void libpad_deviceThreadHook(PadContext *padContext) {
  HANDLE hThread = GetCurrentThread();
  SetThreadPriority(hThread, 0xf);

  uintptr_t threadId = padContext->threadId;
  HANDLE hidHandle = padContext->hidHandle;
  int32_t padHandle = padContext->padHandle;
  uint16_t vid = padContext->vid;
  uint16_t pid = padContext->pid;
  uint32_t devInterface = padContext->devInterface;

  bool isLeft = vid == 0x054C && pid == 0x0E45;
  const char *sideName = isLeft ? "L" : "R";

  Util::DriverLog("[Device Thread] Entry for handle={}, padHandle={}, vid={:#x}, pid={:#x}, devInterface={:#x}", hidHandle, padHandle, vid, pid, devInterface);

  PHIDP_PREPARSED_DATA preparsedData = nullptr;
  if (!HidD_GetPreparsedData(hidHandle, &preparsedData)) {
    Util::DriverLog("[Device Thread] HidD_GetPreparsedData failed! LastError={:#x}", GetLastError());
    HidD_FreePreparsedData(preparsedData);

    g_fn_libpadFreeHidDevice(padContext);
    g_fn_freeThreadHandle(threadId);

    _endthread();
    return;
  }

  HIDP_CAPS caps = {};
  if (HidP_GetCaps(preparsedData, &caps) != HIDP_STATUS_SUCCESS) {
    Util::DriverLog("[Device Thread] HidP_GetCaps failed!");
    HidD_FreePreparsedData(preparsedData);

    g_fn_libpadFreeHidDevice(padContext);
    g_fn_freeThreadHandle(threadId);

    _endthread();
    return;
  }

  USHORT numValueCaps = caps.NumberInputValueCaps;
  std::vector<HIDP_VALUE_CAPS> valueCaps(numValueCaps);

  if (HidP_GetValueCaps(HidP_Input, valueCaps.data(), &numValueCaps, preparsedData) != HIDP_STATUS_SUCCESS) {
    Util::DriverLog("[Device Thread] HidP_GetValueCaps failed!");
    HidD_FreePreparsedData(preparsedData);

    g_fn_libpadFreeHidDevice(padContext);
    g_fn_freeThreadHandle(threadId);

    _endthread();
    return;
  }

  size_t inputReportByteLength = caps.InputReportByteLength;
  size_t featureReportByteLength = caps.FeatureReportByteLength;

  int checkSizeRet = g_fn_checkReportSize(padContext, inputReportByteLength, static_cast<uint32_t>(featureReportByteLength));
  if (checkSizeRet != 0) {
    Util::DriverLog("[Device Thread] checkReportSize failed with code={}", checkSizeRet);
    HidD_FreePreparsedData(preparsedData);

    g_fn_libpadFreeHidDevice(padContext);
    g_fn_freeThreadHandle(threadId);

    _endthread();
    return;
  }

  std::vector<uint8_t> featureReportBuf(featureReportByteLength, 0);
  int supportedFeature = g_fn_checkSupportedFeatureReport(padContext, valueCaps.data(), numValueCaps);

  uint8_t isBt = (inputReportByteLength == 0x4e) ? 1 : 0;
  size_t readBufSize = isBt ? 32 * 78 : 32 * 64;

  std::vector<char> inputReadBuf(readBufSize, 0);

  int fwRet = g_fn_getFirmwareInfo(padContext, featureReportBuf.data(), featureReportByteLength, isBt);
  Util::DriverLog("[Device Thread] getFirmwareInfo returned {}", fwRet);

  bool isSenseDev = g_fn_isSense(vid, pid) != 0;
  Util::DriverLog("[Device Thread] isSenseDev={}, isBt={}, readBufSize={}", isSenseDev, isBt, readBufSize);

  if (isSenseDev) {
    uint8_t motionCalibData[0x80] = {0};
    memset(featureReportBuf.data(), 0, featureReportByteLength);
    int calibChunk = 0;

    do {
      featureReportBuf[0] = 5;
      if (!HidD_GetFeature(hidHandle, featureReportBuf.data(), 0x40)) {
        Util::DriverLog("[Device Thread] HidD_GetFeature(5) failed at chunk {}, LastError={:#x}", calibChunk, GetLastError());
        break;
      }

      int32_t chunkIndex = static_cast<int32_t>(featureReportBuf[1]) & 0x7f;
      g_fn_parseCalibration(motionCalibData, featureReportBuf.data(), chunkIndex);

      calibChunk++;
    } while (static_cast<int8_t>(featureReportBuf[1]) >= 0);

    Util::DriverLog("[Device Thread] Calling libpadCreateDeviceSense...");
    int createRet = g_fn_libpadCreateDeviceSense(padHandle, vid, pid, devInterface, padContext->param_132, padContext->param_1b4, isBt, motionCalibData, 1);
    Util::DriverLog("[Device Thread] libpadCreateDeviceSense returned {:#x}", createRet);
    if (createRet >= 0) {
      SenseController &senseController = SenseController::GetControllerByIsLeft(isLeft);
      senseController.SetHandle(isBt ? hidHandle : NULL, padHandle);

      int isInit = g_fn_libpadIsInitialized();
      uint8_t loopFlag = *g_p_InputDeviceReportThreadLoop;
      Util::DriverLog("[Device Thread] Entering polling loop: isInit={}, loopFlag={}", isInit, loopFlag);

      OVERLAPPED readOverlapped = {};
      readOverlapped.hEvent = CreateEvent(NULL, TRUE, FALSE, NULL);
      uint64_t lastReadUs = 0;

      while (g_fn_libpadIsInitialized() != 0 && *g_p_InputDeviceReportThreadLoop != '\0') {
        {
          uint64_t tickNow = GetHostTimestamp();
          senseController.HealthUpdate(tickNow);
          if (senseController.Profiler().Tick(tickNow, g_diagLevel, sideName)) {
            OnLinkWindowClosed(senseController, tickNow);
          }
        }
        if (senseController.DisconnectRequested()) {
          Util::DriverLog("[Device Thread] Disconnecting {} (Bluetooth link stuck); it will reconnect.", isLeft ? "L" : "R");
          break;
        }
        ResetEvent(readOverlapped.hEvent);
        DWORD bytesRead = 0;
        BOOL readOk = ReadFile(hidHandle, inputReadBuf.data(), static_cast<DWORD>(readBufSize), &bytesRead, &readOverlapped);
        if (!readOk) {
          DWORD err = GetLastError();
          if (err == ERROR_IO_PENDING) {
            DWORD waitRes = WaitForSingleObject(readOverlapped.hEvent, 1000);
            if (waitRes == WAIT_OBJECT_0) {
              if (GetOverlappedResult(hidHandle, &readOverlapped, &bytesRead, FALSE)) {
                readOk = TRUE;
              }
            } else {
              uint64_t tCancel = g_diagLevel >= 1 ? GetHostTimestamp() : 0;
              CancelIo(hidHandle);
              // Let the cancelled read finish before the buffer and OVERLAPPED are reused.
              GetOverlappedResult(hidHandle, &readOverlapped, &bytesRead, TRUE);
              if (g_diagLevel >= 1) {
                uint64_t dt = GetHostTimestamp() - tCancel;
                if (dt > 200000) {
                  PSVR2TK_DIAG_RL(1, 1000, isLeft, "[{}] slow call: read CancelIo+GetOverlappedResult took {}ms", sideName, dt / 1000);
                }
              }
              continue;
            }
          } else if (err == ERROR_OPERATION_ABORTED) {
            // Our own cancel, not a disconnect: read again.
            continue;
          } else {
            Util::DriverLog("[Device Thread] ReadFile failed! LastError={:#x}", err);
            break;
          }
        }

        if (bytesRead > 0x3f) {
          uint32_t reportCount = 0;
          if (isBt == 0) {
            if ((bytesRead & 0x3f) == 0) {
              reportCount = bytesRead >> 6;
            }
          } else {
            if ((bytesRead % 0x4e) == 0) {
              reportCount = bytesRead / 0x4e;
            }
          }

          uint64_t nowMicroseconds = GetHostTimestamp();
          if (reportCount != 0) {
            // Health warnings from the read side: a gap > 60 ms between reads, or a backlog batch of >= 8 reports.
            if (lastReadUs != 0 && nowMicroseconds - lastReadUs > 60000) {
              senseController.HealthWarn("readGap");
            }
            if (reportCount >= 8) {
              senseController.HealthWarn("batch");
            }
            lastReadUs = nowMicroseconds;
            senseController.NoteInput(nowMicroseconds);
            senseController.Profiler().OnRead(nowMicroseconds, reportCount, g_diagLevel);
            for (uint32_t pktIdx = 1; pktIdx <= reportCount; pktIdx++) {
              size_t reportStride = isBt ? 0x4e : 0x40;
              char *pSingleReport = inputReadBuf.data() + ((pktIdx - 1) * reportStride);

              if (isBt != 0) {
                if (g_fn_hasCrcErrorOnBtHid(0xa1, pSingleReport, static_cast<uint32_t>(reportStride)) != '\0') {
                  continue;
                }
              }

              ProcessedControllerState controllerState = {};

              g_fn_parseSenseInputReport(padContext, pSingleReport, static_cast<uint32_t>(reportStride), isBt, &controllerState);

              SenseController &senseController = SenseController::GetControllerByIsLeft(isLeft);
              uint32_t devTimeMicros = controllerState.deviceTimestamp / k_unSenseUnitsPerMicrosecond;
              // Offset sample = device time - host time, both modulo M, centred (same domain as hostToDevice).
              int64_t clockOffset = CentredModM(static_cast<int64_t>(devTimeMicros) - PosModM(static_cast<int64_t>(nowMicroseconds)));
              bool clockReset = senseController.AddTimestampOffsetSample(static_cast<double>(clockOffset), nowMicroseconds);
              senseController.Profiler().OnReport(nowMicroseconds, controllerState.deviceTimestamp, controllerState.sensorTimestamp,
                                                  controllerState.loopbackTimestamp, controllerState.reportCounter, static_cast<double>(clockOffset),
                                                  senseController.GetRawTimestampOffset(), senseController.GetHasTimestampOffset(), clockReset, g_diagLevel);

              controllerState.hostReceiveTime = DeviceToHostNear(devTimeMicros, senseController.GetInputTimestampOffset(), nowMicroseconds);

              if (g_diagLevel >= 1) {
                uint64_t tAppend = GetHostTimestamp();
                g_fn_libpadAppendReceiveDataSense(padHandle, &controllerState, isBt);
                uint64_t dt = GetHostTimestamp() - tAppend;
                if (dt > 200000) {
                  PSVR2TK_DIAG_RL(1, 1000, isLeft, "[{}] slow call: AppendReceiveDataSense took {}ms", sideName, dt / 1000);
                }
              } else {
                g_fn_libpadAppendReceiveDataSense(padHandle, &controllerState, isBt);
              }
            }
          }

          if (*g_p_StopThread == '\0') {
            if (g_diagLevel >= 1) {
              uint64_t tResend = GetHostTimestamp();
              g_fn_libpadResendDeviceSettings(padHandle, nowMicroseconds);
              uint64_t dt = GetHostTimestamp() - tResend;
              if (dt > 200000) {
                PSVR2TK_DIAG_RL(1, 1000, isLeft, "[{}] slow call: ResendDeviceSettings took {}ms", sideName, dt / 1000);
              }
            } else {
              g_fn_libpadResendDeviceSettings(padHandle, nowMicroseconds);
            }
          }
        }
      }

      if (readOverlapped.hEvent) {
        CloseHandle(readOverlapped.hEvent);
      }
    }
  }

  SenseController &senseController = SenseController::GetControllerByIsLeft(isLeft);
  uint64_t tExit = GetHostTimestamp();
  uint64_t lastInput = senseController.GetLastInputUs();
  senseController.SetHandle(NULL, -1);

  HidD_FreePreparsedData(preparsedData);

  // 6c: Sony's own deviceMain exit path never sends the BT 'disconnect' feature report (0x08); it only does so after a
  // long PS-button press. Sending it on a wedged link is the likely source of the 5 s teardown gaps, so only the
  // legacy policy keeps it.
  int64_t discMs = -1;
  if (isBt && g_cfg.btWritePolicy == 0) {
    uint64_t t0 = GetHostTimestamp();
    g_fn_libpadDisconnect(padContext, 0);
    discMs = static_cast<int64_t>((GetHostTimestamp() - t0) / 1000);
  }
  uint64_t t1 = GetHostTimestamp();
  g_fn_libpadFreeDevice(padHandle);
  uint64_t t2 = GetHostTimestamp();
  g_fn_libpadFreeHidDevice(padContext);
  uint64_t t3 = GetHostTimestamp();
  PSVR2TK_DIAG(1, "[{}] exit steps: disc={}ms freeDev={}ms freeHid={}ms lastInputAge={}ms total={}ms", sideName, discMs, (t2 - t1) / 1000, (t3 - t2) / 1000,
               lastInput != 0 && tExit > lastInput ? static_cast<int64_t>((tExit - lastInput) / 1000) : -1, (t3 - tExit) / 1000);
  g_fn_freeThreadHandle(threadId);

  _endthread();
}

static void (*g_fn_libpadProcessImu)(uintptr_t padDevice, uintptr_t dstState, uintptr_t srcRaw) = nullptr;
static void libpad_ProcessImuHook(uintptr_t padDevice, uintptr_t dstState, uintptr_t srcRaw) {
  if (padDevice != 0) {
    // Disable libpad's pre-rotation on accel (bit 0) and gyro (bit 1).
    // We do the rotation in UkfManager__setImuPoseHook (see the comments there).
    *reinterpret_cast<uint32_t *>(padDevice + 0xA8) &= ~3u;
  }
  g_fn_libpadProcessImu(padDevice, dstState, srcRaw);
}

void LibpadHooks::InstallHooks() {
  static HmdDriverLoader *pHmdDriverLoader = HmdDriverLoader::Instance();
  uintptr_t baseAddress = pHmdDriverLoader->GetBaseAddress();

  // libpad function for void libpad_ProcessImu(uintptr_t padDevice, uintptr_t dstState, uintptr_t srcRaw) @ 0x1D4A90
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x1D4A90), reinterpret_cast<void *>(libpad_ProcessImuHook),
                       reinterpret_cast<void **>(&g_fn_libpadProcessImu));

  if (DriverSettings::GetBool(STEAMVR_SETTINGS_USE_TOOLKIT_SYNC, SETTING_USE_TOOLKIT_SYNC_DEFAULT_VALUE)) {
    Util::DriverLog("Using custom controller/LED sync...");

    ResolveLibpadSymbols(baseAddress);

    // libpad function for void libpad_deviceMain(void* padContext) @ 0x1CE8E0
    HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x1CE8E0), reinterpret_cast<void *>(libpad_deviceThreadHook));

    // libpad function for uint32_t libpad_hostToDevice(LibpadTimeSync* timeSync, uint32_t host, uint32_t* outDevice) @ 0x1C09E0
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1C09E0), reinterpret_cast<void *>(libpad_hostToDeviceHook));

    // libpad function for uint32_t libpad_deviceToHost(LibpadTimeSync* timeSync, uint32_t device, ProcessedControllerState* outHost) @ 0x1C1520
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1C1520), reinterpret_cast<void *>(libpad_deviceToHostHook));

    // libpad function for void libpad_SetSyncLedCommand(LibpadTimeSync* timeSync, LibpadLedSync* ledSync, LedCommand* ledCommand, uint8_t commandSize, bool
    // isLeft) @ 0x1C1880
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1C1880), reinterpret_cast<void *>(libpad_SetSyncLedCommandHook),
                         reinterpret_cast<void **>(&libpad_SetSyncLedCommand));

    // libpad function for void libpad_SetSyncLedBaseTime(LibpadTimeSync* timeSync, LibpadLedSync* ledSync) @ 0x1C27D0
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1C27D0), reinterpret_cast<void *>(libpad_SetSyncLedBaseTimeHook),
                         reinterpret_cast<void **>(&libpad_SetSyncLedBaseTime));

    // Per-controller tracker re-search helper (2b-6): fast re-search + re-search requests.
    TrackerResearch::Install(baseAddress);

    // Display-frequency changes re-search both sides (PollNextEvent), also when enhanced haptics are off.
    SenseController::RegisterEventHandlerOnce();

    // TODO: this should be moved out
    // driver function for void logDeviceTrackingState(void* session, int32_t deviceType, uint64_t timestamp, void* previousPose, void* previousMeta, void*
    // currentPose, void* currentMeta) @ 0x161520
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x161520), reinterpret_cast<void *>(logDeviceTrackingStateHook),
                         reinterpret_cast<void **>(&logDeviceTrackingState));
  }

  if (DriverSettings::GetBool(STEAMVR_SETTINGS_USE_ENHANCED_HAPTICS, SETTING_USE_TOOLKIT_SYNC_DEFAULT_VALUE)) {
    // libpad function for int32_t libpad_SendOutputReport(int32_t handle, uchar * buffer, uint16_t size) @ 0x1CBA20
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1CBA20), reinterpret_cast<void *>(libpad_SendOutputReportHook),
                         reinterpret_cast<void **>(&libpad_SendOutputReport));
  } else if (g_diagLevel >= 1) {
    // 6b/NEW-6g: timing-only pass-through wrapper on the same function (logs libpad sends slower than 500 ms).
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1CBA20), reinterpret_cast<void *>(libpad_SendOutputReportTimingHook),
                         reinterpret_cast<void **>(&libpad_SendOutputReport));
    PSVR2TK_DIAG(1, "send timing wrapper installed (enhanced haptics off)");
  }
}

} // namespace psvr2_toolkit