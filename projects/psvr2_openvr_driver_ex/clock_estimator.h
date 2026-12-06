#pragma once

// Robust host<->controller clock-offset estimator (item 4; NEW-1, NEW-2, NEW-6, 5d-hold).
// Pure logic, no dependencies: mirrored line by line by toolkit-work\sim\clock_est_port.py and checked against it
// (toolkit-work\sim\cast_test\clockest_test.cpp, sim\clock_port_check.py).
//
// sample = device_us - host_us (mod M, centred) per input report. Bluetooth/queueing delays only make a sample
// SMALLER, so the least-delayed report (the maximum) is the best estimate:
//   * samples go into 250 ms buckets; each keeps its max sample and that sample's time (+ min, for the spread);
//   * envelope(now) = max over the last 32 buckets (16 until 128 exist) of max + drift*(now - tMax);
//   * drift = slope between the newest-16 and oldest-16 bucket maxima (>= 48 buckets, > 6 s apart), smoothed 0.2,
//     clamped to +-300 ppm;
//   * output follows the envelope with a 300 us/s slew limit (never jumps after acquisition); while the latency
//     calibration runs only the drift projection is applied (hold);
//   * relock (jump to the envelope) only if they disagree by > relockUs (5 ms, 20 ms while DEGRADED) for > 2 s.

#include <cmath>
#include <cstdint>

namespace psvr2_toolkit {

class ClockEstimator {
public:
  static constexpr int kRing = 128;
  static constexpr uint64_t kBucketUs = 250000;
  static constexpr uint32_t kMinCount = 8;
  static constexpr double kModulus = 1431655766.0; // k_unDeviceTimestampModulus
  static constexpr double kSlewUsPerS = 300.0;
  static constexpr double kMaxDrift = 300e-6;
  static constexpr uint64_t kRelockAfterUs = 2000000;

  struct Bucket {
    uint64_t tMax = 0;
    double maxSample = 0;
    double minSample = 0;
    uint32_t count = 0;
  };

  enum Event : uint32_t { kNone = 0, kAcquired = 1, kRelock = 2 };

  void Clear() {
    n = 0;
    head = 0;
    curIdx = UINT64_MAX;
    cur = Bucket{};
    drift = 0;
    out = 0;
    has = false;
    started = false;
    lastNow = 0;
    badSince = 0;
    lastRelockDiff = 0;
    corrAccum = 0;
    corrWindowStart = 0;
    stepWarn = false;
    spreadFlags = 0;
  }

  // Unwrap a centred sample against the current estimate.
  static double Centred(double v) {
    double r = std::fmod(v, kModulus);
    if (r < 0) {
      r += kModulus;
    }
    if (r > kModulus / 2) {
      r -= kModulus;
    }
    return r;
  }

  // Returns kAcquired / kRelock events (bit flags) for logging. relockUs: 5000 normally, 20000 while DEGRADED.
  uint32_t Add(double sample, uint64_t now, bool calibrating, double relockUs) {
    uint32_t ev = kNone;
    if (started) {
      sample = out + Centred(sample - out);
    }

    uint64_t idx = now / kBucketUs;
    if (curIdx != idx) {
      if (curIdx != UINT64_MAX) {
        CloseBucket();
      }
      curIdx = idx;
      cur = Bucket{now, sample, sample, 0};
    }
    cur.count++;
    if (sample >= cur.maxSample) {
      cur.tMax = now;
      cur.maxSample = sample;
    }
    if (sample < cur.minSample) {
      cur.minSample = sample;
    }

    double env = 0;
    bool hasEnv = Envelope(now, env);

    if (!started) {
      out = sample;
      started = true;
    } else if (n < 4) {
      if (hasEnv) {
        out = env;
      }
    } else {
      if (!has) {
        has = true;
        ev |= kAcquired;
      }
      double dtUs = now > lastNow ? static_cast<double>(now - lastNow) : 0.0;
      out += drift * dtUs;
      if (hasEnv) {
        double diff = env - out;
        if (std::fabs(diff) > relockUs) {
          if (badSince == 0) {
            badSince = now;
          }
          if (now - badSince > kRelockAfterUs) {
            lastRelockDiff = diff;
            out = env;
            KeepNewestBucketOnly();
            badSince = 0;
            ev |= kRelock;
          }
        } else {
          badSince = 0;
          if (!calibrating) {
            double step = kSlewUsPerS * dtUs / 1e6;
            double c = diff > step ? step : (diff < -step ? -step : diff);
            out += c;
            corrAccum += c;
          }
        }
      }
      // Output-step watch for the health monitor: more than 150 us of slew correction within one second.
      if (corrWindowStart == 0) {
        corrWindowStart = now;
      } else if (now - corrWindowStart >= 1000000) {
        if (std::fabs(corrAccum) > 150.0) {
          stepWarn = true;
        }
        corrAccum = 0;
        corrWindowStart = now;
      }
    }
    lastNow = now;
    return ev;
  }

  bool HasEstimate() const { return has; }
  bool Started() const { return started; }
  double Value() const { return out; }
  double Drift() const { return drift; }
  int Buckets() const { return n; }
  double LastRelockDiff() const { return lastRelockDiff; }
  bool EnvelopeNow(uint64_t now, double &env) const { return Envelope(now, env); }

  // Health-monitor signals (consumed by the device thread).
  bool ConsumeStepWarn() {
    bool w = stepWarn;
    stepWarn = false;
    return w;
  }
  // True if 2 of the last 4 closed buckets had a sample spread > 1500 us.
  bool SpreadWarn() const {
    int c = 0;
    for (int i = 0; i < 4; i++) {
      c += (spreadFlags >> i) & 1;
    }
    return c >= 2;
  }

private:
  Bucket ring[kRing];
  int n = 0;    // number of buckets in the ring
  int head = 0; // index of the next slot to write
  uint64_t curIdx = UINT64_MAX;
  Bucket cur;
  double drift = 0;
  double out = 0;
  bool has = false;
  bool started = false;
  uint64_t lastNow = 0;
  uint64_t badSince = 0;
  double lastRelockDiff = 0;
  double corrAccum = 0;
  uint64_t corrWindowStart = 0;
  bool stepWarn = false;
  uint32_t spreadFlags = 0;

  // i = 0 is the oldest bucket, i = n-1 the newest.
  const Bucket &At(int i) const { return ring[(head - n + i + kRing * 2) % kRing]; }

  void CloseBucket() {
    if (cur.count < kMinCount) {
      return;
    }
    spreadFlags = ((spreadFlags << 1) | ((cur.maxSample - cur.minSample) > 1500.0 ? 1u : 0u)) & 0xF;
    ring[head] = cur;
    head = (head + 1) % kRing;
    if (n < kRing) {
      n++;
    }
    if (n >= 48) {
      int ia = n - 16, ib = 0;
      const Bucket *a = &At(ia);
      for (int i = ia + 1; i < n; i++) {
        if (At(i).maxSample > a->maxSample) {
          a = &At(i);
        }
      }
      const Bucket *b = &At(ib);
      for (int i = 1; i < 16; i++) {
        if (At(i).maxSample > b->maxSample) {
          b = &At(i);
        }
      }
      if (a->tMax > b->tMax && a->tMax - b->tMax > 6000000) {
        double raw = (a->maxSample - b->maxSample) / static_cast<double>(a->tMax - b->tMax);
        drift += 0.2 * (raw - drift);
        if (drift > kMaxDrift) {
          drift = kMaxDrift;
        }
        if (drift < -kMaxDrift) {
          drift = -kMaxDrift;
        }
      }
    }
  }

  void KeepNewestBucketOnly() {
    if (n > 1) {
      n = 1;
    }
  }

  bool Envelope(uint64_t now, double &env) const {
    int w = n >= kRing ? 32 : 16;
    if (w > n) {
      w = n;
    }
    bool hasAny = false;
    double best = 0;
    for (int i = n - w; i < n; i++) {
      const Bucket &b = At(i);
      double v = b.maxSample + drift * (static_cast<double>(now) - static_cast<double>(b.tMax));
      if (!hasAny || v > best) {
        best = v;
        hasAny = true;
      }
    }
    if (cur.count >= kMinCount) {
      double v = cur.maxSample + drift * (static_cast<double>(now) - static_cast<double>(cur.tMax));
      if (!hasAny || v > best) {
        best = v;
        hasAny = true;
      }
    }
    env = best;
    return hasAny;
  }
};

// 2b-9 clock hold: at the DEGRADED edge freeze the estimate and only project it with the drift (max 30 s), then /
// afterwards slew it back to the live estimate at 300 us/s. adaptiveSyncMode=1 only measures it (shadow);
// adaptiveSyncMode=2 uses the held value for the LED and input timestamps while it is active.
class ClockHold {
public:
  static constexpr uint64_t kMaxHoldUs = 30000000;
  static constexpr double kSlewUsPerS = 300.0;

  // Returns true when a hold episode ended (outDurUs / outMaxDiff = its length and max |held - live|).
  bool Update(uint64_t now, bool degraded, double out, double drift, bool hasOut, uint64_t &outDurUs, double &outMaxDiff) {
    bool ended = false;
    if (!hasOut) {
      active = false;
      last = now;
      return false;
    }
    double dt = (last != 0 && now > last) ? static_cast<double>(now - last) : 0.0;
    if (degraded && !active) {
      active = true;
      held = out;
      start = now;
      maxDiff = 0;
      dt = 0;
    }
    if (active) {
      held += drift * dt;
      if (!degraded || now - start > kMaxHoldUs) {
        double step = kSlewUsPerS * dt / 1e6;
        double d = out - held;
        held += d > step ? step : (d < -step ? -step : d);
      }
      double diff = std::fabs(held - out);
      if (diff > maxDiff) {
        maxDiff = diff;
      }
      if (!degraded && diff < 1.0) {
        active = false;
        ended = true;
        outDurUs = now - start;
        outMaxDiff = maxDiff;
      }
    }
    last = now;
    return ended;
  }

  void Clear() {
    active = false;
    last = 0;
  }
  bool Active() const { return active; }
  double Value(double out) const { return active ? held : out; }
  double MaxDiff() const { return maxDiff; }

private:
  bool active = false;
  double held = 0;
  uint64_t start = 0, last = 0;
  double maxDiff = 0;
};

} // namespace psvr2_toolkit
