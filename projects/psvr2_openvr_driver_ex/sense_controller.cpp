#include "custom_share_manager.h"
#include "driver_hooks/tracker_research.h"
#include "driver_host_proxy.h"
#include "hmd_driver_loader.h"
#include "math_helpers.h"
#include "sense_controller.h"
#include "sense_crc.h"
#include "common.h"
#include "utils/diag.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <string>

#include <windows.h>

using namespace psvr2_toolkit;

std::atomic<bool> SenseController::g_StatusLED = true;
std::atomic<uint64_t> SenseController::s_passThroughUntilUs = 0;
std::atomic<uint32_t> SenseController::s_lateTickResyncs = 0;
std::atomic<int32_t> SenseController::s_lastGoodLatency[2] = {-1, -1};
SenseController SenseController::leftController = SenseController(true);
SenseController SenseController::rightController = SenseController(false);

std::atomic<std::thread *> hapticsThread;

void SenseController::SetGeneratedHaptic(float freq, uint32_t amp, uint32_t sampleCount) {
  std::scoped_lock<std::mutex> lock(controllerMutex);

  this->hapticFreq = freq;
  this->hapticAmp = amp;
  this->hapticSamplesLeft = sampleCount;
}

void SenseController::MixPCM(const PCMBufferType &newPCMData) {
  std::scoped_lock<std::mutex> lock(controllerMutex);

  for (size_t i = 0; i < pcmData.size(); i++) {
    pcmData[i] = ClampedAdd(pcmData[i], newPCMData[i]);
  }
}

void SenseController::ResetPCM() {
  std::scoped_lock<std::mutex> lock(controllerMutex);

  pcmData.fill(0);
}

void SenseController::SetTrackingControllerSettings(const SenseControllerPCModePacket_t *data) {
  std::scoped_lock<std::mutex> lock(controllerMutex);

  if (data->settings.adaptiveTriggerSetEnable) {
    memcpy(&this->adaptiveTriggerData, &data->settings.adaptiveTriggerData, sizeof(SenseAdaptiveTriggerCommand_t));
  }

  memcpy(&this->driverTrackingData, data, sizeof(SenseControllerPCModePacket_t));
}

void SenseController::SetAdaptiveTriggerData(const SenseAdaptiveTriggerCommand_t *data) {
  std::scoped_lock<std::mutex> lock(controllerMutex);

  memcpy(&this->adaptiveTriggerData, data, sizeof(SenseAdaptiveTriggerCommand_t));
}

const void *SenseController::GetHandle() {
  std::scoped_lock<std::mutex> lock(controllerMutex);

  return this->handle;
}

bool SenseController::PassThroughFeatureOn() { return g_cfg.btWritePolicy == 1 && g_cfg.useEnhancedHaptics; }

void SenseController::ExtendPassThrough(uint64_t untilUs, const char *reason, const char *side) {
  if (!PassThroughFeatureOn()) {
    return;
  }
  uint64_t now = GetHostTimestamp();
  uint64_t cur = s_passThroughUntilUs.load();
  while (cur < untilUs && !s_passThroughUntilUs.compare_exchange_weak(cur, untilUs)) {
  }
  if (cur < untilUs) {
    // Pass-through (connect window or stall) is a warning for both sides.
    leftController.HealthWarn("passthrough");
    rightController.HealthWarn("passthrough");
    if (cur <= now) {
      PSVR2TK_DIAG(1, "passthrough start reason={} side={} until=+{}ms", reason, side, (untilUs - now) / 1000);
    } else {
      PSVR2TK_DIAG_RL(1, 1000, side[0] == 'L', "passthrough extend reason={} side={} until=+{}ms", reason, side, (untilUs - now) / 1000);
    }
  }
}

void SenseController::SetHandle(void *handle, int padHandle) {
  const bool policy1 = PassThroughFeatureOn();
  {
    std::scoped_lock<std::mutex> lock(controllerMutex);

    this->handle = handle;
    this->padHandle = padHandle;

    if (policy1 && handle != NULL) {
      // Fresh connection: never send the previous connection's settings/trigger state; wait for libpad's own.
      memset(&this->driverTrackingData, 0, sizeof(this->driverTrackingData));
      memset(&this->adaptiveTriggerData, 0, sizeof(this->adaptiveTriggerData));
      this->hapticPacketIncrement = 0;
    }
  }

  if (padHandle != -1) {
    std::scoped_lock<std::mutex> lock(controllerMutex);
    uint64_t now = GetHostTimestamp();
    this->health.connectUs = now;
    if (!this->health.healthy) {
      this->health.degradedSince = now;
    }
    HealthWarnLocked("connect", now);
  }

  if (handle != NULL) {
    this->disconnectRequested = false; // fresh connection

    if (policy1) {
      uint64_t now = GetHostTimestamp();
      this->primed = false;
      this->pendingConnectBuzz = true; // played once the Toolkit takes over sending
      this->lastInputUs = now;
      this->stuckWriteLogged = false;
      // Connect window: libpad's own sends (one in flight, Sony's send thread) for 6 s, for both controllers.
      ExtendPassThrough(now + 6000000, "connect", this->isLeft ? "L" : "R");
    }
  }

  if (padHandle != -1) {
    this->profiler.ResetConnection();
    if (handle != nullptr && !policy1) {
      this->SetGeneratedHaptic(800.0f, k_unSenseMaxHapticAmplitude, 1500);
    }
    this->ClearTimestampOffset();
  }
}

// Builds the 0xa0 packet (settings from libpad + PCM haptics + CRC). Returns false if not connected over BT.
bool SenseController::BuildPacket(SenseControllerPacket_t &buffer) {
  {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);

    if (this->handle == NULL) {
      return false;
    }

    memset(&buffer, 0, sizeof(buffer));

    buffer.reportId = 0x31;
    buffer.mode = 0xa0;
    buffer.unkData1 = 0x10;

    uint32_t *crc = (uint32_t *)(&buffer.crc);

    // With the 0xa0 mode, the rest of the data past the first few bytes are shifted ahead by one byte.
    // So copy what we did starting from the 5th byte in the original buffer to the 6th byte in the new buffer.
    memcpy(&buffer.settings, &this->driverTrackingData.settings, sizeof(SenseControllerSettings_t));

    // Parity with Sony's own send path (FUN_1801cccf0, run before every Sense BT WriteFile, which this 0xa0 path
    // bypasses): clamp the LED period index and the frame cycle to sane ranges. Never observed to fire; logged if it does.
    if (buffer.settings.ledData.phase != 0) {
      uint8_t origPeriod = buffer.settings.ledData.periodId;
      uint32_t origCycle = buffer.settings.ledData.cycleLength;
      bool clamped = false;
      if (buffer.settings.ledData.periodId > 60) {
        buffer.settings.ledData.periodId = 60;
        clamped = true;
      }
      uint64_t cycleUs = (static_cast<uint64_t>(buffer.settings.ledData.cycleLength) + 1) / 3;
      if (cycleUs >= 17683351) {
        buffer.settings.ledData.cycleLength = 0x3297ac2;
        clamped = true;
      } else if (cycleUs <= 15683349) {
        buffer.settings.ledData.cycleLength = 0x2cded42;
        clamped = true;
      }
      if (clamped) {
        this->sendClampCount++;
        PSVR2TK_DIAG_RL(1, 2000, this->isLeft, "[{}] sendclamp phase={} period {}->{} cycle {}->{} (n={})", this->isLeft ? "L" : "R",
                        buffer.settings.ledData.phase, origPeriod, buffer.settings.ledData.periodId, origCycle, buffer.settings.ledData.cycleLength,
                        this->sendClampCount);
      }
    }

    // Disallow normal haptics, we are using PCM haptics.
    buffer.settings.rumbleEmulation = 0;

    // Always enable adaptive triggers
    buffer.settings.adaptiveTriggerSetEnable = 1;

    // Always enable intensity reduction and increase
    buffer.settings.intensityReductionSetEnable = 1;
    buffer.settings.intensityIncreaseSetEnable = 1;

    // Always enable LED setting change
    buffer.settings.statusLEDSetEnable = 1;

    // Rumble intensity will be ignored. (would require rumbleEmulation)
    buffer.settings.rumbleIntensity = 0;

    // Adaptive trigger data
    memcpy(&buffer.settings.adaptiveTriggerData, &this->adaptiveTriggerData, sizeof(SenseAdaptiveTriggerCommand_t));

    buffer.settings.ledEnable = g_StatusLED ? 0x01 : 0x00;

    // 0x7 is technically 12.5% intensity, but we want to match driver behavior and treat it as off.
    if (buffer.settings.hapticsIntensityReduction != 0x7) {
      buffer.packetNum = this->hapticPacketIncrement++;

      auto &pcmData = this->pcmData;

      // Copy the PCM data to the buffer.
      std::memcpy(buffer.hapticPCM, pcmData.data(), pcmData.size());

      // Calculate the haptic overdrive based on frequency. We want overdrive to range from 25.0 to 1.0.
      // Basically, this makes a square wave from the cosine wave. Lower frequencies will have a higher overdrive.
      // We also overdrive for frequencies above 300 Hz.

      double overdrive = 25.0;

      // Make sure we don't divide by zero
      if (this->hapticFreq != 0.0) {
        overdrive = Clamp(1000.0 / this->hapticFreq, 10.0 + 1.0, 35.0) - 10.0 + (this->hapticFreq - 300.0);
      }

      // In addition to copying the PCM data, we also want to add the generated haptic data to the buffer.
      for (int i = 0; i < sizeof(buffer.hapticPCM); i++) {
        if (this->hapticSamplesLeft != 0) {
          buffer.hapticPCM[i] = ClampedAdd(buffer.hapticPCM[i], CosineToByte(hapticPosition, k_unSenseMaxSamplePosition, this->hapticAmp, overdrive));
          hapticPosition = (hapticPosition + static_cast<int32_t>(this->hapticFreq * k_unSenseSubsamples)) % k_unSenseMaxSamplePosition;

          this->hapticSamplesLeft -= 1;
        }
      }

      if (this->hapticSamplesLeft == 0) {
        hapticPosition = hapticPosition > k_unSenseHalfSamplePosition ? 0 : k_unSenseHalfSamplePosition;
      }
    }

    buffer.settings.timeStampMicrosecondsLastSend = static_cast<uint32_t>(GetHostTimestamp());

    *crc = CalculateSenseCRC32(&buffer, sizeof(buffer) - sizeof(buffer.crc));
  }


  return true;
}

void SenseController::SendToDevice() {
  if (PassThroughFeatureOn()) {
    SendToDevicePolicy1();
    return;
  }

  // btWritePolicy=0: legacy v2 behaviour (up to 4 writes in flight, disconnect after a 3 s stall).
  SenseControllerPacket_t buffer;
  if (!BuildPacket(buffer)) {
    return;
  }

  // Everything below runs on the Sense thread only (write completions and timeouts are APCs on this thread).
  const char *side = this->isLeft ? "L" : "R";

  if (!asyncWriter.completionCallback) {
    asyncWriter.completionCallback = [this](DWORD err, uint64_t elapsedUs) {
      if (err == ERROR_SUCCESS) {
        this->writeStats.ok++;
      } else {
        this->writeStats.failed++;
      }
      this->writeStats.maxUs = std::max(this->writeStats.maxUs, elapsedUs);
      this->writeStats.totalUs += elapsedUs;
      this->profiler.OnWriteDone(elapsedUs, err == ERROR_SUCCESS);
      if (elapsedUs > 50000) {
        this->HealthWarn("wrLatency");
      }
    };
  }

  ULONGLONG nowTick = GetTickCount64();
  if (this->writeStats.windowStart == 0) {
    this->writeStats.windowStart = nowTick;
  } else if (nowTick - this->writeStats.windowStart >= 10000) {
    // Only report windows where Bluetooth writes were not healthy, so the log shows the real stalls.
    WriteStats &w = this->writeStats;
    if (w.maxUs >= 100000 || w.skipped > 0 || w.timeouts > 0 || w.failed > 0 || w.queueFailed > 0) {
      ULONGLONG done = w.ok + w.failed;
      Util::DriverLog("[{}] BT writes (10 s): ok={} failed={} timeouts={} skippedBusy={} queueFailed={} avg={:.1f}ms max={:.1f}ms", side, w.ok, w.failed,
                      w.timeouts, w.skipped, w.queueFailed, done ? (w.totalUs / 1000.0) / done : 0.0, w.maxUs / 1000.0);
    }
    w = WriteStats{};
    w.windowStart = nowTick;
  }

  long pendingOperationCount = asyncWriter.GetPendingOperationCount();
  if (pendingOperationCount > 3) {
    // Link is busy: skip this packet rather than queue up stale haptics/LED data.
    this->writeStats.skipped++;
    return;
  }

  // A write that hangs for 3 s means the Bluetooth link is wedged, and libpad's other HID calls on this handle hang
  // with it (that is what stalls the HMD frame and trips SteamVR's 10 s watchdog). Recover by disconnecting cleanly:
  // cancel every I/O on the handle and ask libpad's device thread to exit, so libpad frees the device once and its
  // rescan reconnects the controller. (Previously this called CloseHandle() on libpad's handle, which libpad then
  // closed a second time; handle values are reused, so that could close an unrelated, newly opened handle.)
  HANDLE writeHandle = this->handle;
  auto timeoutLambda = [this, side, writeHandle]() {
    this->writeStats.timeouts++;
    if (!this->disconnectRequested.exchange(true)) {
      Util::DriverLog("[{}] Send stalled for 3 s; Bluetooth link is stuck. Disconnecting cleanly so it can reconnect.", side);
      CancelIoEx(writeHandle, NULL);
      this->SetHandle(NULL, -1);
    }
  };

  if (!asyncWriter.Write(this->handle, &buffer, sizeof(buffer), 3000, timeoutLambda)) {
    DWORD err = GetLastError();
    if (this->writeStats.queueFailed++ == 0) {
      Util::DriverLog("[{}] Failed to queue send (error {:#x}); will keep retrying.", side, err);
    }
    return;
  }
}

// btWritePolicy=1 (BTPOLICY): Sony's 1+1 model per controller (one write in flight + one pending packet, see
// send_scheduler.h), 1 s write timeout, a stall hands the link to libpad's own send path for a while instead of
// disconnecting.
void SenseController::SendToDevicePolicy1() {
  const char *side = this->isLeft ? "L" : "R";
  HANDLE writeHandle = const_cast<HANDLE>(this->GetHandle());
  if (writeHandle == NULL) {
    if (this->sendSched.TakePending()) {
      this->pendingDiscards++;
    }
    return;
  }

  if (!asyncWriter.completionCallback) {
    asyncWriter.completionCallback = [this](DWORD err, uint64_t elapsedUs) {
      if (err == ERROR_SUCCESS) {
        this->writeStats.ok++;
      } else {
        this->writeStats.failed++;
      }
      this->writeStats.maxUs = std::max(this->writeStats.maxUs, elapsedUs);
      this->writeStats.totalUs += elapsedUs;
      this->profiler.OnWriteDone(elapsedUs, err == ERROR_SUCCESS);
      if (elapsedUs > 50000) {
        this->HealthWarn("wrLatency");
        PSVR2TK_DIAG_RL(2, 1000, this->isLeft, "[{}] slow write {}ms", this->isLeft ? "L" : "R", elapsedUs / 1000);
      }
    };
  }

  // The old 'BT writes (10 s)' line is replaced by the link profiler's per-side 'link' line (device thread).
  uint64_t now = GetHostTimestamp();

  if (PassThroughActive(now) || !this->primed) {
    // libpad's own send path owns the link (connect window / after a stall), or libpad has not sent settings yet.
    if (this->sendSched.TakePending()) {
      this->pendingDiscards++;
      PSVR2TK_DIAG(2, "[{}] pending packet discarded (passthrough)", side);
    }
    this->writeStats.passThroughTicks++;
    this->profiler.OnPassThroughTick();
    return;
  }

  // Write the packet parked behind the previous write first (keeps the order), if that write has completed.
  this->FlushPendingPolicy1();

  if (this->pendingConnectBuzz.exchange(false)) {
    this->SetGeneratedHaptic(800.0f, k_unSenseMaxHapticAmplitude, 1500);
  }

  SenseControllerPacket_t buffer;
  if (!BuildPacket(buffer)) {
    return;
  }

  SendScheduler::Warn warn = SendScheduler::Warn::None;
  SendScheduler::Action act = this->sendSched.OnTick(asyncWriter.GetPendingOperationCount() >= 1, now, warn);
  if (act == SendScheduler::Action::SendNow) {
    this->WritePolicy1(writeHandle, buffer);
    return;
  }

  if (act == SendScheduler::Action::Replace) {
    // The older pending packet was never sent: reuse its haptic packet number so the controller sees no gap
    // (before the fix-up, a busy tick built nothing). Its PCM chunk is lost.
    {
      std::scoped_lock<std::mutex> lock(this->controllerMutex);
      if (buffer.packetNum == static_cast<uint8_t>(this->pendingPacket.packetNum + 1) &&
          this->hapticPacketIncrement == static_cast<uint8_t>(buffer.packetNum + 1)) {
        buffer.packetNum = this->pendingPacket.packetNum;
        this->hapticPacketIncrement = static_cast<uint8_t>(buffer.packetNum + 1);
      }
    }
    this->writeStats.skipped++;
    this->profiler.OnWriteSkipped();
    if (warn != SendScheduler::Warn::None) {
      const char *why = warn == SendScheduler::Warn::Consecutive ? "wrDrop3" : "wrDropRate";
      this->HealthWarn(why);
      PSVR2TK_DIAG_RL(1, 2000, this->isLeft, "[{}] write drops reason={} (in a row={}, total drops={} parked={}), write in flight for {}ms", side, why,
                      this->sendSched.Consecutive(), this->sendSched.drops.load(), this->sendSched.queued.load(),
                      this->asyncWriter.OldestInFlightAgeUs(AsyncFileWriter::QpcMicros()) / 1000);
    } else {
      PSVR2TK_DIAG_RL(2, 1000, this->isLeft, "[{}] write drop (pending packet replaced, in a row={})", side, this->sendSched.Consecutive());
    }
  } else {
    this->profiler.OnWriteQueued();
  }
  this->pendingPacket = buffer;
}

void SenseController::FlushPendingPolicy1() {
  if (!this->sendSched.HasPending() || asyncWriter.GetPendingOperationCount() >= 1) {
    return;
  }
  this->sendSched.TakePending();
  HANDLE writeHandle = const_cast<HANDLE>(this->GetHandle());
  uint64_t now = GetHostTimestamp();
  if (writeHandle == NULL || PassThroughActive(now) || this->disconnectRequested) {
    this->pendingDiscards++;
    return;
  }
  // Built up to one tick ago: refresh the echoed host timestamp (link profiler round trip) and the CRC.
  this->pendingPacket.settings.timeStampMicrosecondsLastSend = static_cast<uint32_t>(now);
  uint32_t *crc = reinterpret_cast<uint32_t *>(&this->pendingPacket.crc);
  *crc = CalculateSenseCRC32(&this->pendingPacket, sizeof(this->pendingPacket) - sizeof(this->pendingPacket.crc));
  this->WritePolicy1(writeHandle, this->pendingPacket);
}

void SenseController::WritePolicy1(HANDLE writeHandle, const SenseControllerPacket_t &buffer) {
  const char *side = this->isLeft ? "L" : "R";
  auto timeoutLambda = [this, side]() {
    // TimerTimeoutRoutine has already cancelled exactly this write (CancelIoEx with its OVERLAPPED, never NULL).
    // No disconnect: hand the link to libpad's own send path for degradedMs.
    uint64_t t = GetHostTimestamp();
    this->writeStats.timeouts++;
    this->profiler.OnWriteTimeout();
    uint64_t last = this->lastStallUs;
    if (last != 0 && t - last < 60000000ull) {
      this->degradedMs = std::min<uint64_t>(this->degradedMs * 2, 60000);
    } else if (last == 0 || t - last >= 120000000ull) {
      this->degradedMs = 5000;
    }
    this->lastStallUs = t;
    uint32_t k = ++this->stallCount;
    HealthWarnBoth("stall");
    PSVR2TK_DIAG(1, "[{}] stall write>1000ms -> passthrough {}ms (stall #{})", side, this->degradedMs, k);
    ExtendPassThrough(t + this->degradedMs * 1000, "stall", side);
  };

  if (!asyncWriter.Write(writeHandle, &buffer, sizeof(buffer), 1000, timeoutLambda)) {
    DWORD err = GetLastError();
    if (this->writeStats.queueFailed++ == 0) {
      Util::DriverLog("[{}] Failed to queue send (error {:#x}); will keep retrying.", side, err);
    }
    return;
  }
  this->lastSentLedSeq = buffer.settings.ledData.sequenceNumber;
}

void SenseController::CheckLinkEscalation(uint64_t nowUs) {
  if (!PassThroughFeatureOn() || this->GetHandle() == NULL || this->disconnectRequested) {
    return;
  }
  const char *side = this->isLeft ? "L" : "R";

  // Dead link: a write stalled within the last 10 s AND no input for 3 s -> disconnect (the v2 safety net, but only
  // when input is gone too). libpad's device thread exits on disconnectRequested and libpad rescans.
  uint64_t ls = this->lastStallUs, li = this->lastInputUs;
  if (ls != 0 && nowUs > ls && nowUs - ls < 10000000ull && li != 0 && nowUs > li && nowUs - li > 3000000ull) {
    this->disconnectRequested = true;
    PSVR2TK_DIAG(1, "[{}] dead link: stall {}ms ago and no input for {}ms -> disconnect (libpad will reconnect)", side, (nowUs - ls) / 1000, (nowUs - li) / 1000);
    return;
  }

  // A cancelled write that never completes keeps the one-in-flight slot busy: keep libpad's own path in charge
  // meanwhile, and treat 30 s of that as a dead output path.
  uint64_t age = this->asyncWriter.OldestInFlightAgeUs(nowUs);
  if (age > 2000000ull) {
    if (!this->stuckWriteLogged) {
      this->stuckWriteLogged = true;
      PSVR2TK_DIAG(1, "[{}] write still pending {}ms after its timeout/cancel -> passthrough until it completes", side, age / 1000);
    }
    ExtendPassThrough(nowUs + 1000000ull, "stuck-write", side);
    if (age > 30000000ull) {
      this->disconnectRequested = true;
      PSVR2TK_DIAG(1, "[{}] dead output: write pending {}ms -> disconnect (libpad will reconnect)", side, age / 1000);
    }
  } else if (this->stuckWriteLogged && age == 0) {
    this->stuckWriteLogged = false;
    PSVR2TK_DIAG(1, "[{}] stuck write completed", side);
  }
}

void SenseThread() {
  // Set thread importance
  SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);

  auto &leftController = SenseController::GetLeftController();
  auto &rightController = SenseController::GetRightController();

  LARGE_INTEGER frequency;
  QueryPerformanceFrequency(&frequency);

  // Duration we want to run every iteration (32/3000 or 0.010666 seconds)
  LONGLONG duration = static_cast<LONGLONG>((static_cast<double>(k_senseChunkSize) / static_cast<double>(k_senseSampleRate)) * frequency.QuadPart);

  LARGE_INTEGER start;
  QueryPerformanceCounter(&start);

  while (hapticsThread) {
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);

    CustomShareManager *pShareManager = CustomShareManager::getSingleton();
    if (pShareManager) {
      leftController.ResetPCM();
      rightController.ResetPCM();
      for (int i = 0; i < k_maxSlots; i++) {
        unsigned char pcmLeft[k_senseChunkSize] = {0};
        unsigned char pcmRight[k_senseChunkSize] = {0};

        pShareManager->readPcm(i, pcmLeft, pcmRight);

        bool hasLeft = false;
        bool hasRight = false;
        for (int j = 0; j < k_senseChunkSize; j++) {
          if (pcmLeft[j] != 0)
            hasLeft = true;
          if (pcmRight[j] != 0)
            hasRight = true;
        }

        if (hasLeft) {
          PCMBufferType pcmVec;
          std::copy(std::begin(pcmLeft), std::end(pcmLeft), pcmVec.begin());

          leftController.MixPCM(pcmVec);
        }

        if (hasRight) {
          PCMBufferType pcmVec;
          std::copy(std::begin(pcmRight), std::end(pcmRight), pcmVec.begin());

          rightController.MixPCM(pcmVec);
        }
      }
    }

    leftController.SendToDevice();
    rightController.SendToDevice();

    if (SenseController::PassThroughFeatureOn()) {
      uint64_t nowUs = GetHostTimestamp();
      leftController.CheckLinkEscalation(nowUs);
      rightController.CheckLinkEscalation(nowUs);

      static bool s_ptWasActive = false;
      static uint64_t s_ptStartUs = 0;
      bool ptActive = SenseController::PassThroughActive(nowUs);
      if (ptActive && !s_ptWasActive) {
        s_ptStartUs = nowUs;
      } else if (!ptActive && s_ptWasActive) {
        PSVR2TK_DIAG(1, "passthrough end after {}ms", (nowUs - s_ptStartUs) / 1000);
      }
      s_ptWasActive = ptActive;
    }

    if (pShareManager) {
      pShareManager->signalPcmUpdate();
    }

    LONGLONG elapsed = now.QuadPart - start.QuadPart;

    // Wait out the duration
    const bool policy1 = SenseController::PassThroughFeatureOn();
    while (elapsed < duration) {
      // Sleep to not eat up CPU cycles.
      SleepEx(1, TRUE); // Sleep for 1ms, also be alertable for the AsyncFileWriter, which uses APCs.

      if (policy1) {
        // 1+1 model: a write that completed during the wait (its APC just ran) frees the slot for the pending packet.
        leftController.FlushPendingPolicy1();
        rightController.FlushPendingPolicy1();
      }

      QueryPerformanceCounter(&now);
      elapsed = now.QuadPart - start.QuadPart;
    }

    // Move to next expected start time
    if (SenseController::PassThroughFeatureOn()) {
      // Tick resync: after a long hiccup do not fire a burst of catch-up ticks.
      QueryPerformanceCounter(&now);
      if (now.QuadPart - start.QuadPart > 2 * duration) {
        start = now;
        SenseController::s_lateTickResyncs++;
      } else {
        start.QuadPart += duration;
      }
    } else {
      start.QuadPart += duration;
    }
  }
}

static void PollNextEvent(vr::VREvent_t *pEvent) {
  static DriverHostProxy *pDriverHostProxy = DriverHostProxy::Instance();

  switch (pEvent->eventType) {
  case vr::EVREventType::VREvent_PropertyChanged: {
    vr::VREvent_Property_t propertyEvent = *reinterpret_cast<vr::VREvent_Property_t *>(&pEvent->data);

    if (propertyEvent.prop == vr::ETrackedDeviceProperty::Prop_DisplayFrequency_Float) {
      // The LED/camera timing changes: re-search both sides (per-controller helper; the old code wrote Sony's
      // 0x35b9f5 LED-detection-mode byte, which forced PRESCAN on both controllers every tracker frame).
      PSVR2TK_DIAG(1, "display frequency changed -> retrack both sides");
      TrackerResearch::RequestRetrack(true, "display-frequency");
      TrackerResearch::RequestRetrack(false, "display-frequency");
    }

    break;
  }
  case vr::EVREventType::VREvent_TrackedDeviceUserInteractionEnded: {
    if (pEvent->trackedDeviceIndex == vr::k_unTrackedDeviceIndex_Hmd) {
      // Turn the controller status LED since the user isn't wearing the headset.
      // The user should be able to know if their controller is on.
      SenseController::g_StatusLED = true;
    }
    break;
  }
  case vr::EVREventType::VREvent_TrackedDeviceUserInteractionStarted: {
    if (pEvent->trackedDeviceIndex == vr::k_unTrackedDeviceIndex_Hmd) {
      // Conserve power and turn off the status LED.
      // The user is wearing the headset, and they likely don't need to see it.
      SenseController::g_StatusLED = false;
    }
    break;
  }
  case vr::EVREventType::VREvent_Input_HapticVibration: {
    vr::VREvent_HapticVibration_t hapticEvent = pEvent->data.hapticVibration;

    // hapticEvent.containerHandle
    DeviceType deviceType = pDriverHostProxy->GetDeviceType(hapticEvent.containerHandle);
    vr::ETrackedControllerRole role;
    if (deviceType == DeviceType::SenseControllerLeft) {
      role = vr::TrackedControllerRole_LeftHand;
    } else if (deviceType == DeviceType::SenseControllerRight) {
      role = vr::TrackedControllerRole_RightHand;
    } else {
      break;
    }

    float senseHapticFreq = hapticEvent.fFrequency;
    uint8_t senseHapticAmp = 0;
    uint32_t senseHapticSamplesLeft = 0;

    if (hapticEvent.fAmplitude != 0.0f) {
      senseHapticAmp = static_cast<uint8_t>(sqrtf(hapticEvent.fAmplitude) * k_unSenseMaxHapticAmplitude);
      if (hapticEvent.fDurationSeconds == 0.0f) {
        senseHapticFreq = std::max(80.0f, senseHapticFreq);
        senseHapticSamplesLeft = static_cast<uint32_t>(k_senseSampleRate / senseHapticFreq);
      } else {
        senseHapticSamplesLeft = static_cast<uint32_t>(hapticEvent.fDurationSeconds * k_senseSampleRate);
      }
    }

    SenseController *controller = nullptr;

    if (role == vr::TrackedControllerRole_LeftHand) {
      controller = &SenseController::GetLeftController();
    } else if (role == vr::TrackedControllerRole_RightHand) {
      controller = &SenseController::GetRightController();
    }

    if (controller != nullptr) {
      controller->SetGeneratedHaptic(senseHapticFreq, senseHapticAmp, senseHapticSamplesLeft);
    }

    break;
  }
  default: {
    break;
  }
  }
}

void SenseController::RegisterEventHandlerOnce() {
  static std::atomic<bool> registered = false;
  if (!registered.exchange(true)) {
    DriverHostProxy::Instance()->AddEventHandler(PollNextEvent);
  }
}

void SenseController::Initialize() {
  RegisterEventHandlerOnce();

  hapticsThread = new std::thread(SenseThread);
  hapticsThread.load()->detach();
}

void SenseController::Destroy() {
  auto &leftController = SenseController::GetLeftController();
  leftController.SetHandle(NULL, -1);

  auto &rightController = SenseController::GetRightController();
  rightController.SetHandle(NULL, -1);

  std::thread *hapticsThreadCopy = hapticsThread;
  hapticsThread = nullptr;

  if (hapticsThreadCopy->joinable()) {
    hapticsThreadCopy->join();
  }
  delete hapticsThreadCopy;
}