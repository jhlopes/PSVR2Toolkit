#pragma once

#include "common.h"
#include "driver_hooks/libpad_hooks.h"
#include "write_file_async.h"
#include "link_profiler.h"
#include "clock_estimator.h"
#include "send_scheduler.h"
#include "utils/diag.h"

#include <array>
#include <atomic>
#include <mutex>

constexpr uint32_t k_unSenseSubsamples = 10000;
constexpr uint32_t k_unSenseMaxSamplePosition = k_senseSampleRate * k_unSenseSubsamples;
constexpr uint32_t k_unSenseHalfSamplePosition = k_unSenseMaxSamplePosition / 2;
constexpr uint8_t k_unSenseMaxHapticAmplitude = 127;

// Do not apply alignment
#pragma pack(push, 1)
struct SenseAdaptiveTriggerCommand_t {
  uint8_t mode;
  uint8_t commandData[10];
};

// BT input report 0x31 as received (78 bytes). Field names from RE of parseSenseInputReport (0x1D1D10), see 2a-1.
struct SenseResponse_t {
  uint8_t unkData1[29];
  uint32_t sensorTs;     // +29: IMU sample time, 1/3 us device ticks (-> ProcessedControllerState::sensorTimestamp)
  uint8_t unkData2[12];
  uint32_t loopbackEcho; // +45: echo of the host u32 us timestamp we sent in settings.timeStampMicrosecondsLastSend
  uint32_t deviceTs;     // +49: device time, 1/3 us ticks (-> ProcessedControllerState::deviceTimestamp)
  uint8_t unkData3[25];
};
static_assert(sizeof(SenseResponse_t) == 78, "Size of SenseResponse_t is not 78 bytes!");

struct SenseLED_t {
  uint8_t phase;
  uint8_t sequenceNumber; // Increment when this struct changes
  uint8_t periodId;
  uint32_t cyclePosition; // For PRESCAN, this sets the position in the cycle, for other phases this is an offset from the existing cycle position.
  uint32_t cycleLength;   // Length of the cycle
  uint8_t ledBlink[4];    // Unsure of what this is used for, but it looks like it is used for blinking the LEDs in a certain pattern.
};
static_assert(sizeof(SenseLED_t) == 15, "Size of SenseLED_t is not 15 bytes!");

struct SenseControllerSettings_t {
  uint8_t unkSettingsBit0 : 1;
  uint8_t rumbleEmulation : 1;
  uint8_t adaptiveTriggerSetEnable : 1;
  uint8_t intensityIncreaseSetEnable : 1; // Required to allow going from off to some level of intensity.
  uint8_t intensityReductionSetEnable : 1;
  uint8_t unkSettingsBit5 : 1;
  uint8_t unkSettingsBit6 : 1;
  uint8_t unkSettingsBit7 : 1;

  uint8_t unkSettingsBit8 : 1;
  uint8_t unkSettingsBit9 : 1;
  uint8_t statusLEDSetEnable : 1;
  uint8_t unkSettingsBit11 : 1;
  uint8_t unkSettingsBit12 : 1;
  uint8_t unkSettingsBit13 : 1;
  uint8_t unkSettingsBit14 : 1;
  uint8_t unkSettingsBit15 : 1;

  uint8_t rumbleIntensity;
  uint8_t unkData1; // Sony driver sometimes sets this to 0x82 for a report. Not sure what it does.
  SenseAdaptiveTriggerCommand_t adaptiveTriggerData;
  uint32_t timeStampMicrosecondsLastSend;
  SenseLED_t ledData;

  // From 0x0 (no reduction) to 0x7 (max reduction). Decreases in 12.5% increments.
  uint8_t hapticsIntensityReduction : 4;
  uint8_t triggerIntensityReduction : 4;

  bool ledEnable;
  uint8_t unkData3;
  uint8_t unkData4;
};
static_assert(sizeof(SenseControllerSettings_t) == 38, "Size of SenseControllerSettings_t is not 38 bytes!");

// This assumes mode 0xa0.
struct SenseControllerPacket_t {
  uint8_t reportId;
  uint8_t mode;     // This does seem to change the layout of the struct depending on how this is set.
  uint8_t unkData1; // Enables or disables some stuff, but doesn't seem to change the layout?
  SenseControllerSettings_t settings;
  uint8_t packetNum;                   // Incremented every time we send a packet to this controller.
  uint8_t hapticPCM[k_senseChunkSize]; // 3000hz, 8 bit signed PCM data. This means we must send PCM packets at a rate of 93.75 times per second.
  uint8_t crc[4];                      // uint8_t for alignment
};
static_assert(sizeof(SenseControllerPacket_t) == 78, "Size of SenseControllerPacket_t is not 78 bytes!");

// This assumes mode 0xa2.
struct SenseControllerPCModePacket_t {
  uint8_t mode; // This does seem to change the layout of the struct depending on how this is set.
  SenseControllerSettings_t settings;
  uint8_t padding[9];
};
static_assert(sizeof(SenseControllerPCModePacket_t) == 0x30, "Size of SenseControllerPacket_t is not 78 bytes!");
#pragma pack(pop)

typedef std::array<int8_t, k_senseChunkSize> PCMBufferType;

// The official driver calculates the host timestamp this way.
// It simply converts QueryPerformanceCounter to unsigned 64bit microseconds.
inline const uint64_t GetHostTimestamp() {
  static LARGE_INTEGER frequency{};
  if (frequency.QuadPart == 0) {
    QueryPerformanceFrequency(&frequency);
  }

  LARGE_INTEGER now;
  QueryPerformanceCounter(&now);

  return static_cast<uint64_t>((static_cast<double>(now.QuadPart) / static_cast<double>(frequency.QuadPart)) * 1e6);
}

namespace psvr2_toolkit {
class SenseController {
public:
  SenseController(bool isLeft) : isLeft(isLeft) {}
  ~SenseController() = default;

  static void Initialize();
  static void Destroy();
  static void RegisterEventHandlerOnce();

  void SetGeneratedHaptic(float freq, uint32_t amp, uint32_t sampleCount);
  void MixPCM(const PCMBufferType &newPCMData);
  void ResetPCM();

  const SenseControllerPCModePacket_t &GetTrackingControllerSettings() { return driverTrackingData; };

  void SetTrackingControllerSettings(const SenseControllerPCModePacket_t *data);
  void SetAdaptiveTriggerData(const SenseAdaptiveTriggerCommand_t *data);

  // Returns +1 on a lost->tracked edge, -1 on a tracked->lost edge, 0 otherwise.
  int SetIsTracking(bool tracking, uint64_t timestamp) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    int edge = 0;
    if (tracking != this->isTracking) {
      edge = tracking ? 1 : -1;
      if (tracking) {
        this->regainedCount++;
        this->trackedSince = timestamp;
      } else {
        this->lostCount++;
        this->lostSince = timestamp;
      }
    }
    this->isTracking = tracking;
    if (tracking) {
      this->lastTrackedTimestamp = timestamp;
    }
    return edge;
  }

  void GetTrackingCounts(uint32_t &outLost, uint32_t &outRegained) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    outLost = this->lostCount;
    outRegained = this->regainedCount;
  }

  // Time the current tracked (or lost) streak started.
  uint64_t GetTrackedSince() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->isTracking ? this->trackedSince : 0;
  }
  uint64_t GetLostSince() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->isTracking ? 0 : this->lostSince;
  }

  // Sony's own "lost" (the one SteamVR logs as [CONT_x] Lost): pose invalid or tracking state < 4 (FUN_180161520).
  // isTracking above is stricter (state == 9); states 4..8 are still tracked for Sony and the user (test 3, 21:29-21:31).
  // Returns +1/-1 on an edge. Host us of the current Sony-lost streak start, 0 while Sony-tracked.
  int SetSonyTracked(bool tracked, int state, uint64_t timestamp) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    int edge = 0;
    if (tracked != this->sonyTracked) {
      edge = tracked ? 1 : -1;
      this->sonyLostSince = tracked ? 0 : timestamp;
    }
    this->sonyTracked = tracked;
    this->lastTrackState = state;
    return edge;
  }
  uint64_t GetSonyLostSince() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->sonyTracked ? 0 : this->sonyLostSince;
  }
  int GetLastTrackState() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->lastTrackState;
  }

  LinkProfiler &Profiler() { return this->profiler; }

  bool GetTrackingState(uint64_t &outLastTrackedTimestamp) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    outLastTrackedTimestamp = this->lastTrackedTimestamp;
    return this->isTracking;
  }

  void SetCalibrating(bool calibrating) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    this->calibrating = calibrating;
  }

  void SetLibpadSyncs(LibpadTimeSync *timeSync, LibpadLedSync *ledSync) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    this->timeSync = timeSync;
    this->ledSync = ledSync;
  }

  void GetLibpadSyncs(LibpadTimeSync *&outTimeSync, LibpadLedSync *&outLedSync) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    outTimeSync = this->timeSync;
    outLedSync = this->ledSync;
  }

  // Set when the Bluetooth link is stuck; libpad's device thread then exits and cleans up.
  bool DisconnectRequested() { return this->disconnectRequested; }

  // ---- BTPOLICY (btWritePolicy=1, enhanced haptics on) ----------------------------------------------------------
  // Global pass-through window: while active, libpad's own output reports (Sony's send thread, one write in flight)
  // go straight to the controller like the stock driver, and the Sense thread does not write. Used for 6 s around
  // every (re)connect and after a write stall.
  static bool PassThroughActive(uint64_t nowUs) { return nowUs < s_passThroughUntilUs.load(); }
  static bool PassThroughFeatureOn();
  static void ExtendPassThrough(uint64_t untilUs, const char *reason, const char *side);

  // libpad delivered at least one settings packet since the connect (SendOutputReport hook).
  void SetPrimed() { this->primed = true; }
  bool IsPrimed() const { return this->primed; }

  // Device thread: a read returned >= 1 report.
  void NoteInput(uint64_t nowUs) { this->lastInputUs = nowUs; }
  uint64_t GetLastInputUs() const { return this->lastInputUs; }

  // Sense thread, once per tick: dead-link escalation (stall within 10 s and no input for 3 s -> disconnect).
  void CheckLinkEscalation(uint64_t nowUs);

  uint32_t GetStallCount() const { return this->stallCount; }

  // LED sequence number of the last 0xa0 packet queued to the controller (adaptive LED windows: an injected command
  // must not overtake a libpad LED command that has not been sent yet). -1 = none yet.
  int GetLastSentLedSeq() const { return this->lastSentLedSeq; }

  bool IsConnected() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->padHandle != -1;
  }

  int32_t GetLatencyOffset() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->offsetLatency;
  }

  void SetLatencyOffset(int32_t newOffsetLatency) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    this->offsetLatency = newOffsetLatency;
  }

  // NEW-5e: the LED path (hostToDevice -> LED base times) uses the latency offset being calibrated/probed; IMU/host
  // input timestamps use inputLatency, which only changes when a calibration finishes (no 16.8 ms sweep jitter).
  double GetLedTimestampOffset() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->EffectiveClockOffset() + this->offsetLatency;
  }

  double GetInputTimestampOffset() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->EffectiveClockOffset() + this->inputLatency;
  }

  // ---- Health monitor (2b-5): per side HEALTHY / DEGRADED -----------------------------------------------------
  // IsHealthy = connected && > 10 s since connect && > 10 s since the last warning. Over-triggering is on the safe side.
  void HealthWarn(const char *reason) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    HealthWarnLocked(reason, GetHostTimestamp());
  }
  static void HealthWarnBoth(const char *reason) {
    leftController.HealthWarn(reason);
    rightController.HealthWarn(reason);
  }
  // Detects the DEGRADED -> HEALTHY edge (device thread, every loop iteration).
  void HealthUpdate(uint64_t now) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    const char *side = this->isLeft ? "L" : "R";
    bool connected = this->padHandle != -1;
    if (!health.healthy && connected && now > health.connectUs + 10000000 && now > health.lastWarnUs + 10000000) {
      health.healthy = true;
      health.healthySince = now;
      PSVR2TK_DIAG(1, "[{}] health HEALTHY after {}ms degraded (last warning: {}, warnings: {})", side, (now - health.degradedSince) / 1000, health.lastReason,
                   health.warnsInEpisode);
    } else if (health.healthy && !connected) {
      health.healthy = false;
      health.degradedSince = now;
      PSVR2TK_DIAG(1, "[{}] health DEGRADED reason=disconnected", side);
    }
  }
  bool IsHealthy() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return health.healthy;
  }
  // 0 if not healthy.
  uint64_t HealthySince() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return health.healthy ? health.healthySince : 0;
  }
  uint64_t LastWarnUs() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return health.lastWarnUs;
  }
  void GetHealthStats(bool &outHealthy, const char *&outLastReason, uint32_t &outWarns, uint32_t &outEpisodes, bool &outHoldActive) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    outHealthy = health.healthy;
    outLastReason = health.lastReason;
    outWarns = health.warns;
    outEpisodes = health.episodes;
    outHoldActive = this->clockHold.Active();
  }

  // Legacy name: the LED offset.
  double GetTimestampOffset() { return GetLedTimestampOffset(); }

  void SetInputLatency(int32_t latency) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    this->inputLatency = latency;
  }

  int32_t GetInputLatency() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->inputLatency;
  }

  // Clock-estimator counters for the 10 s summary (relocks since connect, current drift in ppm).
  void GetClockStats(uint32_t &outRelocks, double &outDriftPpm, bool &outAcquired) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    outRelocks = this->clockRelocks;
    outDriftPpm = this->clockEst.Drift() * 1e6;
    outAcquired = this->hasTimestampOffset;
  }

  // Estimator output without any latency offset (link profiler).
  double GetRawTimestampOffset() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->timeStampOffset;
  }

  bool GetHasTimestampOffset() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->hasTimestampOffset;
  }

  // Returns true if the estimate was reset (legacy) / relocked (robust) on this sample.
  bool AddTimestampOffsetSample(double sample, uint64_t now) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    bool wasReset = false;

    if (g_cfg.clockEstimator == 1) {
      // Robust estimator (item 4). No a=1.0 path, no 10 ms reset; output held while calibrating.
      const char *side = this->isLeft ? "L" : "R";
      // 2b-9: no relock while DEGRADED unless the disagreement exceeds 20 ms.
      this->clockRelockUs = health.healthy ? 5000.0 : 20000.0;
      uint32_t ev = this->clockEst.Add(sample, now, this->calibrating, this->clockRelockUs);
      this->timeStampOffset = this->clockEst.Value();
      this->hasTimestampOffset = this->clockEst.HasEstimate();
      if (ev & ClockEstimator::kRelock) {
        HealthWarnLocked("relock", now);
      }
      if (this->clockEst.ConsumeStepWarn()) {
        HealthWarnLocked("clkStep", now);
      }
      // Test 1 (20:32-20:42): normal BT jitter on this adapter (round trip p95 16-26 ms) puts >1.5 ms spread in almost
      // every 250 ms bucket, so 'spread' kept both sides DEGRADED 100% of the time (74k warnings), which blocked
      // calibration retries and the Step 2/3 features. The estimator already uses only the fastest sample per bucket,
      // so spread alone is not a health problem; real envelope jumps are caught by 'clkStep' and 'relock'. Log only.
      if (this->clockEst.SpreadWarn()) {
        this->spreadBuckets++;
      }
      UpdateClockHoldLocked(now, this->clockEst.Drift());
      if (ev & ClockEstimator::kAcquired) {
        PSVR2TK_DIAG(1, "[{}] clock acquired off={:.0f}us buckets={}", side, this->timeStampOffset, this->clockEst.Buckets());
      }
      if (ev & ClockEstimator::kRelock) {
        this->clockRelocks++;
        wasReset = true;
        PSVR2TK_DIAG(1, "[{}] clock relock d={:.0f}us (relock #{})", side, this->clockEst.LastRelockDiff(), this->clockRelocks);
      }
      if (g_diagLevel >= 2 && now - this->clockLogUs >= 10000000) {
        this->clockLogUs = now;
        double env = 0;
        bool hasEnv = this->clockEst.EnvelopeNow(now, env);
        PSVR2TK_DIAG(2, "[{}] clock out={:.0f} env={} drift={:.2f}ppm buckets={} cal={}", side, this->timeStampOffset,
                     hasEnv ? std::format("{:.0f}", env) : std::string("-"), this->clockEst.Drift() * 1e6, this->clockEst.Buckets(), this->calibrating ? 1 : 0);
      }
      this->lastSampleTimestamp = now;
      return wasReset;
    }

    // Average in the new sample with exponential decay.
    // We'll use this as a sanity check to make sure we're not off by a lot.
    this->averageSample = this->averageSample * 0.999 + sample * 0.001;

    // Reset if the average sample is more than 10000 microseconds off or we don't have a timestamp offset
    if (!this->hasTimestampOffset || std::abs(this->timeStampOffset - this->averageSample) > 10000.0) {
      this->timeStampOffset = sample;
      this->averageSample = sample;
      this->hasTimestampOffset = true;
      wasReset = true;

      Util::DriverLog("[{}] Reset timestamp offset", this->isLeft ? "L" : "R");
    } else {
      double dt = std::min(static_cast<double>(now - this->lastSampleTimestamp) / 1.0E6, 0.1);

      // Counter any potential drift to ensure accuracy.
      this->timeStampOffset = std::lerp(this->timeStampOffset, this->averageSample, 0.025 * dt);

      if (this->timeStampOffset < sample) {
        double a = (this->calibrating || this->offsetLatency == -1) ? 1.0 : 0.05;
        this->timeStampOffset = std::lerp(this->timeStampOffset, sample, a);
      }
    }

    UpdateClockHoldLocked(now, 0.0);
    this->lastSampleTimestamp = now;
    return wasReset;
  }

  void ClearTimestampOffset() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    this->hasTimestampOffset = false;
    this->clockEst.Clear();
    this->clockHold.Clear();

    if (g_cfg.latencyCalibration == 2) {
      // Legacy: recalibrate on every connect.
      this->offsetLatency = -1;
      return;
    }

    // CAL-gating: start from the last good calibration of this session (or the 2000 us fallback; observed finals were
    // 1620-2472 us, inside PRESCAN's ~+-1050 us tolerance), and calibrate only if this side has none yet.
    int32_t lastGood = s_lastGoodLatency[this->isLeft ? 1 : 0];
    this->offsetLatency = lastGood >= 0 ? lastGood : k_fallbackLatency;
    this->inputLatency = this->offsetLatency;
    this->needsCalibration = (g_cfg.latencyCalibration == 1) && lastGood < 0;
  }

  static constexpr int32_t k_fallbackLatency = 2000;
  // Last successful calibration per side (index 1 = L), kept for the process lifetime across reconnects.
  static std::atomic<int32_t> s_lastGoodLatency[2];

  bool NeedsCalibration() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->needsCalibration;
  }
  void SetNeedsCalibration(bool v) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    this->needsCalibration = v;
  }

  const void *GetHandle();
  void SetHandle(void *handle, int padHandle);

  void SendToDevice();
  void SendToDevicePolicy1();
  // btWritePolicy=1: write the pending packet (1+1 model) if the in-flight write has completed. Sense thread only;
  // called at the start of every tick and after every alertable wait (write-completion APCs run there).
  void FlushPendingPolicy1();
  void WritePolicy1(HANDLE writeHandle, const SenseControllerPacket_t &buffer);
  bool BuildPacket(SenseControllerPacket_t &buffer);
  // 1+1 send model totals (diagnostics; any thread).
  void GetSendStats(uint32_t &outParked, uint32_t &outDrops, uint32_t &outDiscards) {
    outParked = this->sendSched.queued.load();
    outDrops = this->sendSched.drops.load();
    outDiscards = this->pendingDiscards.load();
  }

  static SenseController &GetLeftController() { return leftController; }
  static SenseController &GetRightController() { return rightController; }

  static SenseController &GetControllerByPadHandle(int padHandle) {
    std::scoped_lock<std::mutex, std::mutex> lock1(leftController.controllerMutex, rightController.controllerMutex);

    if (leftController.padHandle == padHandle) {
      return leftController;
    } else if (rightController.padHandle == padHandle) {
      return rightController;
    }
    throw std::runtime_error("No controller with the given pad handle.");
  }

  static SenseController &GetControllerByIsLeft(bool isLeft) { return isLeft ? leftController : rightController; }

  const bool isLeft;

  // Should visible LEDs on the controllers be on or off?
  // This should be set to false to save power when the user is wearing the headset and doesn't need to see the LEDs.
  static std::atomic<bool> g_StatusLED;


  static std::atomic<uint64_t> s_passThroughUntilUs;
  static std::atomic<uint32_t> s_lateTickResyncs;

private:
  void *handle = NULL;
  int padHandle = -1;
  std::mutex controllerMutex;

  double timeStampOffset = 0.0;
  double averageSample = 0.0;
  bool hasTimestampOffset = false;
  uint64_t lastSampleTimestamp = 0;

  bool isTracking = false;
  uint64_t lastTrackedTimestamp = 0;
  uint64_t trackedSince = 0, lostSince = 0;
  bool sonyTracked = false;
  uint64_t sonyLostSince = 0;
  int lastTrackState = -1;
  uint32_t lostCount = 0, regainedCount = 0;

  LinkProfiler profiler;

  struct LinkHealth {
    bool healthy = false;
    uint64_t connectUs = 0, lastWarnUs = 0, degradedSince = 0, healthySince = 0;
    const char *lastReason = "init";
    uint32_t warns = 0, warnsInEpisode = 0, episodes = 0;
  } health; // guarded by controllerMutex

  void HealthWarnLocked(const char *reason, uint64_t now) {
    const char *side = this->isLeft ? "L" : "R";
    health.lastWarnUs = now;
    health.lastReason = reason;
    health.warns++;
    if (health.healthy) {
      health.healthy = false;
      health.degradedSince = now;
      health.episodes++;
      health.warnsInEpisode = 1;
      PSVR2TK_DIAG(1, "[{}] health DEGRADED reason={} (healthy for {}ms)", side, reason, (now - health.healthySince) / 1000);
    } else {
      health.warnsInEpisode++;
      PSVR2TK_DIAG_RL(2, 1000, this->isLeft, "[{}] health warn reason={}", side, reason);
    }
  }

  // Estimate used for timing: the held value while a hold is active in adaptiveSyncMode=2, else the live estimate.
  double EffectiveClockOffset() const {
    return (g_cfg.adaptiveSyncMode == 2) ? this->clockHold.Value(this->timeStampOffset) : this->timeStampOffset;
  }

  void UpdateClockHoldLocked(uint64_t now, double drift) {
    if (g_cfg.adaptiveSyncMode == 0) {
      return;
    }
    uint64_t durUs = 0;
    double maxDiff = 0;
    bool wasActive = this->clockHold.Active();
    if (this->clockHold.Update(now, !health.healthy, this->timeStampOffset, drift, this->hasTimestampOffset, durUs, maxDiff)) {
      PSVR2TK_DIAG(1, "[{}] clock hold episode end ({}): {}ms, max |held-live|={:.0f}us", this->isLeft ? "L" : "R",
                   g_cfg.adaptiveSyncMode == 2 ? "on" : "shadow", durUs / 1000, maxDiff);
    } else if (!wasActive && this->clockHold.Active()) {
      PSVR2TK_DIAG(2, "[{}] clock hold episode start ({})", this->isLeft ? "L" : "R", g_cfg.adaptiveSyncMode == 2 ? "on" : "shadow");
    }
  }

  bool calibrating = false;

  int32_t offsetLatency = -1;
  bool needsCalibration = false;
  int32_t inputLatency = 2000; // NEW-5e: latency used for input/IMU timestamps (fallback 2000 us until calibrated)

  ClockEstimator clockEst;
  ClockHold clockHold;
  uint32_t spreadBuckets = 0; // diagnostic only (was a health warning before test 1)
  uint32_t clockRelocks = 0;
  uint64_t clockLogUs = 0;
  double clockRelockUs = 5000.0;

  LibpadTimeSync *timeSync = nullptr;
  LibpadLedSync *ledSync = nullptr;

  AsyncFileWriter asyncWriter;
  uint32_t sendClampCount = 0;
  std::atomic<bool> disconnectRequested = false;

  // BTPOLICY state.
  std::atomic<bool> primed = false;
  std::atomic<bool> pendingConnectBuzz = false;
  std::atomic<uint64_t> lastInputUs = 0;
  std::atomic<uint64_t> lastStallUs = 0;
  std::atomic<uint32_t> stallCount = 0;
  uint64_t degradedMs = 5000; // pass-through length after a stall (Sense thread only)
  std::atomic<bool> stuckWriteLogged = false;
  std::atomic<int> lastSentLedSeq = -1;

  // Bluetooth write health, reported to the log every 10 s when something was off. Sense thread only.
  struct WriteStats {
    ULONGLONG windowStart = 0;
    ULONGLONG ok = 0, failed = 0, timeouts = 0, skipped = 0, queueFailed = 0;
    uint64_t totalUs = 0, maxUs = 0; // QPC write latency
    ULONGLONG passThroughTicks = 0;   // ticks where libpad's own send path had the link
  } writeStats;

  // btWritePolicy=1 1+1 send model (Sense thread only).
  SendScheduler sendSched;
  SenseControllerPacket_t pendingPacket = {};
  std::atomic<uint32_t> pendingDiscards = 0; // pending packets thrown away (pass-through started / disconnected)

  SenseControllerPCModePacket_t driverTrackingData = {};
  SenseAdaptiveTriggerCommand_t adaptiveTriggerData = {};

  static SenseController leftController;
  static SenseController rightController;

  uint8_t hapticPacketIncrement = 0;

  uint32_t hapticPosition = 0;
  uint32_t hapticSamplesLeft = 0;
  uint32_t hapticAmp = 0;
  float hapticFreq = 0.0f;

  PCMBufferType pcmData;
};
} // namespace psvr2_toolkit
