#pragma once

// Per-controller Bluetooth link profiler (round 2a-5). Port of toolkit-work\sim\link_profiler_sim.py (Profiler/Hist),
// whose statistics were checked there against exact ground truth. Pure logic: no Windows / OpenVR dependencies, so the
// histogram can be unit-tested stand-alone (toolkit-work\sim\cast_test\linkhist_test.cpp).
//
// Device thread: Tick(now) at the top of every loop iteration, OnRead(now, n) per ReadFile with n >= 1 reports,
// OnReport(...) per parsed report. Sense thread (write completion APC): OnWriteDone / OnWriteSkipped / OnWriteTimeout /
// OnPassThroughTick (these take the mutex). All times are QPC microseconds (GetHostTimestamp()).

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <format>
#include <mutex>
#include <string>

#ifndef LINK_PROFILER_STANDALONE
#include "util.h"
#endif

namespace psvr2_toolkit {

// HDR-lite histogram: values 0..31 exact, then 16 sub-bins per power of two (<= 6.25 % bin width); 448 bins cover
// 0..2^31 us. Pct() = nearest rank, reported as bin midpoint clamped to the exact max.
struct LinkHist {
  static constexpr int kSub = 16;
  static constexpr int kBins = 448;
  uint32_t bins[kBins];
  uint32_t n = 0;
  uint32_t mx = 0;

  LinkHist() { Reset(); }
  void Reset() {
    memset(bins, 0, sizeof(bins));
    n = 0;
    mx = 0;
  }

  static int Index(uint32_t v) {
    if (v < 2 * kSub) {
      return static_cast<int>(v);
    }
    int e = static_cast<int>(std::bit_width(v)) - 5; // v >> e in [16, 31]
    return kSub * (e + 1) + static_cast<int>((v >> e) - kSub);
  }

  static void Bounds(int i, uint64_t &lo, uint64_t &hi) {
    if (i < 2 * kSub) {
      lo = hi = static_cast<uint64_t>(i);
      return;
    }
    int e = i / kSub - 1;
    uint64_t m = static_cast<uint64_t>(i % kSub + kSub);
    lo = m << e;
    hi = ((m + 1) << e) - 1;
  }

  void Add(int64_t v) {
    if (v < 0) {
      v = 0;
    }
    if (v > 0x7FFFFFFF) {
      v = 0x7FFFFFFF;
    }
    uint32_t u = static_cast<uint32_t>(v);
    bins[Index(u)]++;
    n++;
    if (u > mx) {
      mx = u;
    }
  }

  // -1 if empty.
  int64_t Pct(double p) const {
    if (n == 0) {
      return -1;
    }
    double r = std::ceil(p * static_cast<double>(n));
    uint64_t rank = r < 1.0 ? 1 : static_cast<uint64_t>(r);
    uint64_t c = 0;
    for (int i = 0; i < kBins; i++) {
      c += bins[i];
      if (c >= rank) {
        uint64_t lo, hi;
        Bounds(i, lo, hi);
        return static_cast<int64_t>(std::min<uint64_t>((lo + hi) / 2, mx));
      }
    }
    return mx;
  }

  int64_t Max() const { return n ? static_cast<int64_t>(mx) : -1; }
};

inline std::string LinkMs(int64_t us) {
  if (us < 0) {
    return "-";
  }
  return std::format("{:.1f}", us / 1000.0);
}

constexpr uint32_t k_linkDeviceModulus = 0xFFFFFFFFu / 3 + 1; // == k_unDeviceTimestampModulus

inline int32_t LinkWrapDiffDev(uint32_t a, uint32_t b) {
  a %= k_linkDeviceModulus;
  b %= k_linkDeviceModulus;
  uint32_t f = (a - b + k_linkDeviceModulus) % k_linkDeviceModulus;
  return f > k_linkDeviceModulus / 2 ? static_cast<int32_t>(f - k_linkDeviceModulus) : static_cast<int32_t>(f);
}

// Result of one closed 10 s window (for the health monitor and the summary line).
struct LinkWindowResult {
  bool valid = false;
  double spanS = 0;
  uint32_t reports = 0, reads = 0, maxBatch = 0;
  int64_t rttP95 = -1, rttP50 = -1, echoGapMax = -1;
  uint32_t hostGap100 = 0, devGap100 = 0;
  uint32_t clkResets = 0;
  uint32_t wrOk = 0, wrTimeouts = 0, wrSkip = 0, wrQueued = 0, passThroughTicks = 0;
  bool healthy = false;
  std::string reasons;
};

class LinkProfiler {
public:
  static constexpr uint64_t kWindowUs = 10000000;

  // ---- device thread
  // Returns true when a 10 s window was closed (result in LastWindow()).
  bool Tick(uint64_t now, int diagLevel, const char *side) {
    if (winStart == 0) {
      winStart = now;
      return false;
    }
    if (now - winStart >= kWindowUs) {
      Close(now, diagLevel, side);
      return true;
    }
    return false;
  }

  void OnRead(uint64_t now, uint32_t n, int diagLevel) {
    if (n == 0) {
      return;
    }
    reads++;
    maxBatch = std::max(maxBatch, n);
    if (diagLevel >= 2) {
      hBatch.Add(n);
    }
    if (prevRead != 0) {
      uint64_t d = now - prevRead;
      hIaHost.Add(static_cast<int64_t>(d));
      if (d > 20000) {
        hostGap20++;
      }
      if (d > 100000) {
        hostGap100++;
      }
    }
    prevRead = now;
  }

  // devRaw/sensorRaw: 1/3 us device ticks. sample: clock-offset sample fed to the estimator. estAfter: raw estimate
  // after the sample (without latency). wasReset: the estimator reset/relocked on this sample.
  void OnReport(uint64_t now, uint32_t devRaw, uint32_t sensorRaw, uint32_t loopback, uint8_t seq, double sample, double estAfter, bool hasEst, bool wasReset,
                int diagLevel) {
    reports++;
    uint32_t devUs = devRaw / 3;
    if (hasPrevDev) {
      int32_t d = LinkWrapDiffDev(devUs, prevDev);
      if (d >= 0) {
        hIaDev.Add(d);
        if (d > 20000) {
          devGap20++;
        }
        if (d > 100000) {
          devGap100++;
        }
      }
    }
    prevDev = devUs;
    hasPrevDev = true;

    if (hasPrevSeq) {
      uint8_t ds = static_cast<uint8_t>(seq - prevSeq);
      seqN++;
      if (ds == 1) {
        seqOnes++;
      } else if (ds > 1 && ds < 128) {
        seqLost += ds - 1;
      }
    }
    prevSeq = seq;
    hasPrevSeq = true;

    if (hasEst) {
      double age = estAfter - sample;
      hAge.Add(static_cast<int64_t>(std::llround(std::max(0.0, age))));
      if (hasEstPrev) {
        double step = std::fabs(estAfter - estPrev);
        if (step > clkMaxStep) {
          clkMaxStep = step;
        }
      }
      if (!hasEstStart) {
        estStartT = now;
        estStartV = estAfter;
        hasEstStart = true;
      }
      estEndT = now;
      estEndV = estAfter;
      estPrev = estAfter;
      hasEstPrev = true;
      if (wasReset) {
        clkResets++;
      }
    }

    if (diagLevel >= 2) {
      hDevMinusSensor.Add(static_cast<int64_t>(LinkWrapDiffDev(devUs, sensorRaw / 3)));
    }

    // Round trip via the echoed host timestamp (Sony's own BT time sync uses this NTP-style).
    if (loopback != 0 && loopback != prevLoop) {
      uint32_t rtt = static_cast<uint32_t>(now) - loopback; // u32 wrap-safe
      if (lastLoopChange != 0) {
        uint64_t eg = now - lastLoopChange;
        if (eg > echoGapMax) {
          echoGapMax = eg;
        }
      }
      if (rtt < 60000000u) {
        hRtt.Add(rtt);
        if (rtt < rttMin) {
          rttMin = rtt;
        }
      } else {
        rttBad++;
      }
      prevLoop = loopback;
      lastLoopChange = now;
    }
  }

  // ---- Sense thread
  void OnWriteDone(uint64_t latUs, bool ok) {
    std::scoped_lock lock(wrMutex);
    if (ok) {
      wrOk++;
    } else {
      wrFail++;
    }
    hWr.Add(static_cast<int64_t>(latUs));
  }
  // btWritePolicy=1: a busy tick's packet replaced an older pending one (that PCM chunk is lost) / was parked in
  // the empty pending slot (no loss). In the link line: skip= (lost chunks) and q= (parked packets).
  void OnWriteSkipped() {
    std::scoped_lock lock(wrMutex);
    wrSkip++;
  }
  void OnWriteQueued() {
    std::scoped_lock lock(wrMutex);
    wrQueued++;
  }
  void OnWriteTimeout() {
    std::scoped_lock lock(wrMutex);
    wrTimeouts++;
  }
  void OnPassThroughTick() {
    std::scoped_lock lock(wrMutex);
    passThroughTicks++;
  }

  const LinkWindowResult &LastWindow() const { return last; }

  // Reset per-connection state (new connection).
  void ResetConnection() {
    hasPrevDev = hasPrevSeq = false;
    prevRead = 0;
    prevLoop = 0;
    lastLoopChange = 0;
    hasEstPrev = false;
    winStart = 0;
    ResetWindow();
    std::scoped_lock lock(wrMutex);
    ResetWriteWindow();
  }

private:
  uint64_t winStart = 0;

  // window (device thread)
  uint32_t reports = 0, reads = 0, maxBatch = 0;
  LinkHist hIaDev, hIaHost, hAge, hRtt, hBatch, hDevMinusSensor;
  uint32_t rttMin = 0xFFFFFFFFu;
  uint32_t devGap20 = 0, devGap100 = 0, hostGap20 = 0, hostGap100 = 0;
  uint32_t seqLost = 0, seqOnes = 0, seqN = 0, rttBad = 0;
  uint64_t echoGapMax = 0;
  uint32_t clkResets = 0;
  double clkMaxStep = 0;
  bool hasEstStart = false;
  uint64_t estStartT = 0, estEndT = 0;
  double estStartV = 0, estEndV = 0;

  // persistent (device thread)
  uint32_t prevDev = 0;
  bool hasPrevDev = false;
  uint8_t prevSeq = 0;
  bool hasPrevSeq = false;
  uint64_t prevRead = 0;
  uint32_t prevLoop = 0;
  uint64_t lastLoopChange = 0;
  double estPrev = 0;
  bool hasEstPrev = false;

  // writes (Sense thread, under wrMutex)
  std::mutex wrMutex;
  uint32_t wrOk = 0, wrFail = 0, wrSkip = 0, wrQueued = 0, wrTimeouts = 0, passThroughTicks = 0;
  LinkHist hWr;

  LinkWindowResult last;

  void ResetWindow() {
    reports = reads = maxBatch = 0;
    hIaDev.Reset();
    hIaHost.Reset();
    hAge.Reset();
    hRtt.Reset();
    hBatch.Reset();
    hDevMinusSensor.Reset();
    rttMin = 0xFFFFFFFFu;
    devGap20 = devGap100 = hostGap20 = hostGap100 = 0;
    seqLost = seqOnes = seqN = rttBad = 0;
    echoGapMax = 0;
    clkResets = 0;
    clkMaxStep = 0;
    hasEstStart = false;
  }

  void ResetWriteWindow() {
    wrOk = wrFail = wrSkip = wrQueued = wrTimeouts = passThroughTicks = 0;
    hWr.Reset();
  }

  void Close(uint64_t now, int diagLevel, const char *side) {
    double span = static_cast<double>(now - winStart);
    double rate = span > 0 ? reports * 1e6 / span : 0.0;
    bool seqOk = seqN > 0 && seqOnes >= 0.9 * seqN;
    uint64_t stale = lastLoopChange == 0 ? 0 : (now > lastLoopChange ? now - lastLoopChange : 0);
    int64_t echoGap = lastLoopChange == 0 ? -1 : static_cast<int64_t>(std::max<uint64_t>(echoGapMax, stale));

    uint32_t wOk, wFail, wSkip, wQ, wTo, wPt;
    int64_t wP50, wP95, wP99, wMax;
    {
      std::scoped_lock lock(wrMutex);
      wOk = wrOk;
      wFail = wrFail;
      wSkip = wrSkip;
      wQ = wrQueued;
      wTo = wrTimeouts;
      wPt = passThroughTicks;
      wP50 = hWr.Pct(0.5);
      wP95 = hWr.Pct(0.95);
      wP99 = hWr.Pct(0.99);
      wMax = hWr.Max();
      ResetWriteWindow();
    }

    LinkWindowResult r;
    r.valid = true;
    r.spanS = span / 1e6;
    r.reports = reports;
    r.reads = reads;
    r.maxBatch = maxBatch;
    r.rttP50 = hRtt.Pct(0.5);
    r.rttP95 = hRtt.Pct(0.95);
    r.echoGapMax = echoGap;
    r.hostGap100 = hostGap100;
    r.devGap100 = devGap100;
    r.clkResets = clkResets;
    r.wrOk = wOk;
    r.wrTimeouts = wTo;
    r.wrSkip = wSkip;
    r.wrQueued = wQ;
    r.passThroughTicks = wPt;

    // 2a-7 provisional 'healthy' thresholds (until the first profiled session): rtt p95 < 13 ms, echo gap < 100 ms,
    // no host read gap > 100 ms, no clock relocks, no write timeouts.
    std::string why;
    if (reports == 0) {
      why += "noInput,";
    }
    if (r.rttP95 >= 13000) {
      why += "rtt95,";
    }
    if (echoGap >= 100000) {
      why += "echoGap,";
    }
    if (hostGap100 > 0) {
      why += "hostGap,";
    }
    if (clkResets > 0) {
      why += "clk,";
    }
    if (wTo > 0) {
      why += "wrTimeout,";
    }
    if (!why.empty()) {
      why.pop_back();
    }
    r.healthy = why.empty();
    r.reasons = why;
    last = r;

    if (diagLevel >= 1) {
      std::string drift = "-";
      if (clkResets == 0 && hasEstStart && estEndT > estStartT + 1000000) {
        drift = std::format("{:+.1f}", (estEndV - estStartV) / static_cast<double>(estEndT - estStartT) * 1e6);
      }
      std::string wr;
      if (wOk == 0 && wFail == 0 && wPt > 0) {
        wr = std::format("wr n/a (libpad path, pt={})", wPt);
      } else {
        double echoPct = wOk > 0 ? 100.0 * hRtt.n / wOk : 0.0;
        // skip = lost PCM chunks (pending packet replaced), q = packets parked behind a busy write (not lost).
        wr = std::format("wr ok={} fail={} p50={} p95={} max={} skip={} to={} pt={} q={} p99={} echo%={:.0f}", wOk, wFail, LinkMs(wP50), LinkMs(wP95),
                         LinkMs(wMax), wSkip, wTo, wPt, wQ, LinkMs(wP99), echoPct);
      }
      std::string line = std::format(
          "[{}] link {:.0f}s: rep={} {:.1f}Hz rd={} batch<={} | ia_dev p50={} p95={} max={} gap>20={} >100={} lost={} | ia_host p95={} max={} gap>20={} >100={}"
          " | age p50={} p95={} max={} | rtt n={} min={} p50={} p95={} max={} echoGap={} bad={} | {} | clk resets={} maxStep={:.0f}us drift={}ppm | verdict={}",
          side, span / 1e6, reports, rate, reads, maxBatch, LinkMs(hIaDev.Pct(0.5)), LinkMs(hIaDev.Pct(0.95)), LinkMs(hIaDev.Max()), devGap20, devGap100,
          seqOk ? std::to_string(seqLost) : std::string("n/a"), LinkMs(hIaHost.Pct(0.95)), LinkMs(hIaHost.Max()), hostGap20, hostGap100, LinkMs(hAge.Pct(0.5)),
          LinkMs(hAge.Pct(0.95)), LinkMs(hAge.Max()), hRtt.n, LinkMs(hRtt.n ? static_cast<int64_t>(rttMin) : -1), LinkMs(hRtt.Pct(0.5)), LinkMs(hRtt.Pct(0.95)),
          LinkMs(hRtt.Max()), LinkMs(echoGap), rttBad, wr, clkResets, clkMaxStep, drift, r.healthy ? std::string("ok") : "warn(" + why + ")");
      Util::DriverLog("[PSVR2TK-DIAG] {}", line);
      if (diagLevel >= 2) {
        Util::DriverLog("[PSVR2TK-DIAG] [{}] link2 devTs-sensorTs p50={} p95={} max={} | batch p50={} p95={} max={}", side, hDevMinusSensor.Pct(0.5),
                        hDevMinusSensor.Pct(0.95), hDevMinusSensor.Max(), hBatch.Pct(0.5), hBatch.Pct(0.95), hBatch.Max());
      }
    }

    winStart = now;
    ResetWindow();
  }
};

} // namespace psvr2_toolkit
