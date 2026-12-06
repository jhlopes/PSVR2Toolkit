#pragma once

// LED latency calibration measurement (5b + 5c), one attempt. Pure logic, frame driven; mirrored line by line by
// toolkit-work\sim\calib_port.py (which runs it in calib_sim.py's controller/tracker model and is replay-checked
// against this header by sim\cast_test\calport_test.cpp).
//
// An attempt starts from the current (known-on: the controller is tracked) offset, the 'anchor':
//   * every probe: set the offset, wait 6 optical frames, then take 3 frame counts; 'on' = at least 2 of 3 above the
//     threshold; exactly 1 of 3 -> one re-probe (3 more frames);
//   * after every 'off' probe the anchor is lit for 3 frames before the next probe so the tracker keeps the
//     controller booted; if the anchor then reads off for 1 s, the attempt aborts;
//   * left edge: bisection in [anchor - fullWindow, anchor];
//   * right edge: probe left + fullWindow/2 first (must be on), then bisection up to left + 1.3*fullWindow;
//   * width must be 0.8..1.15 x fullWindow; confirmations at left-150 (off), left+150 (on), right+150 (off),
//     right-150 (on);
//   * sweep mode (escape hatch): no anchor; probe 0, fullWindow, 2*fullWindow, ... for an on point first.
// Every failure is an abort: the caller restores the pre-attempt offset and backs off (no reset loops).

#include <cstdint>

namespace psvr2_toolkit {

class LatencyCalibrator {
public:
  static constexpr int32_t kThreshold = 3; // matched LEDs; the LEDs-off count is ~0 (log: threshold was always 3)
  static constexpr int kSettleFrames = 6;
  static constexpr int kSamples = 3;
  static constexpr int kRelightFrames = 3;
  static constexpr uint64_t kRelightTimeoutUs = 1000000;
  static constexpr uint64_t kAttemptTimeoutUs = 30000000;
  static constexpr int32_t kConfirmMargin = 150;
  static constexpr int32_t kSearchStop = 25;
  static constexpr int32_t kSweepLimit = 16666;

  enum class Sub { Idle, Settle, Sample, Relight };
  enum class Plan { Anchor, Sweep, Left, RightLower, Right, Confirm };

  struct Action {
    bool setOffset = false;
    int32_t offset = 0;
    int result = 0; // 0 = running, 1 = success (offset = final), -1 = aborted (offset = pre-attempt value)
    const char *reason = "";
  };

  bool Active() const { return active; }
  Plan GetPlan() const { return plan; }
  int32_t Left() const { return left; }
  int32_t Right() const { return right; }
  int32_t Anchor() const { return anchor; }
  int32_t Current() const { return cur; }
  int Probes() const { return probes; }
  int Reprobes() const { return reprobes; }
  uint32_t ConfirmVotes() const { return confirmVotes; } // 4 nibbles: votes (0..3) of the 4 confirmations
  uint64_t StartUs() const { return startUs; }
  int LastVotes() const { return lastVotes; }
  bool LastOn() const { return lastOn; }

  Action Start(int32_t anchorOffset, int32_t fullWindowUs, uint64_t now, bool sweep) {
    active = true;
    startUs = now;
    preOffset = anchorOffset;
    anchor = anchorOffset;
    fw = fullWindowUs;
    probes = reprobes = 0;
    confirmVotes = 0;
    left = right = 0;
    sweepK = 0;
    ci = 0;
    if (sweep) {
      plan = Plan::Sweep;
      return Probe(0);
    }
    plan = Plan::Anchor;
    return Probe(anchorOffset);
  }

  // Call once per new optical frame (frameDelta = frames since the previous call, >= 1) with that frame's count.
  Action OnFrame(int32_t count, uint64_t frameDelta, uint64_t now) {
    if (!active) {
      return Action{};
    }
    if (now - startUs > kAttemptTimeoutUs) {
      return Abort("timeout");
    }
    switch (sub) {
    case Sub::Idle:
      return Action{};
    case Sub::Settle:
      settleLeft -= static_cast<int>(frameDelta);
      if (settleLeft <= 0) {
        sub = Sub::Sample;
      }
      return Action{};
    case Sub::Sample: {
      samples++;
      if (count > kThreshold) {
        votes++;
      }
      if (samples < kSamples) {
        return Action{};
      }
      if (votes == 1 && !reprobed) {
        reprobed = true;
        reprobes++;
        samples = votes = 0;
        return Action{};
      }
      lastVotes = votes;
      lastOn = votes * 2 > kSamples;
      return HandleResult(lastOn, now);
    }
    case Sub::Relight:
      relightFrames += static_cast<int>(frameDelta);
      if (relightFrames < kRelightFrames) {
        return Action{};
      }
      if (count > kThreshold) {
        return Probe(pendingProbe);
      }
      if (now - relightStart > kRelightTimeoutUs) {
        return Abort("anchor lost");
      }
      return Action{};
    }
    return Action{};
  }

  // External abort (disconnect, standby, ...).
  Action Cancel(const char *reason) { return Abort(reason); }

private:
  bool active = false;
  Sub sub = Sub::Idle;
  Plan plan = Plan::Anchor;
  uint64_t startUs = 0;
  int32_t preOffset = 0, anchor = 0, fw = 2100, cur = 0;
  int32_t lo = 0, hi = 0, left = 0, right = 0;
  int settleLeft = 0, samples = 0, votes = 0;
  bool reprobed = false;
  int probes = 0, reprobes = 0;
  int relightFrames = 0;
  uint64_t relightStart = 0;
  int32_t pendingProbe = 0;
  int sweepK = 0;
  int ci = 0;
  uint32_t confirmVotes = 0;
  int lastVotes = 0;
  bool lastOn = false;

  Action Probe(int32_t o) {
    cur = o;
    sub = Sub::Settle;
    settleLeft = kSettleFrames;
    samples = votes = 0;
    reprobed = false;
    probes++;
    Action a;
    a.setOffset = true;
    a.offset = o;
    return a;
  }

  Action Go(int32_t next, bool relight, uint64_t now) {
    if (!relight) {
      return Probe(next);
    }
    sub = Sub::Relight;
    relightFrames = 0;
    relightStart = now;
    pendingProbe = next;
    cur = anchor;
    Action a;
    a.setOffset = true;
    a.offset = anchor;
    return a;
  }

  Action Abort(const char *reason) {
    active = false;
    sub = Sub::Idle;
    Action a;
    a.setOffset = true;
    a.offset = preOffset;
    a.result = -1;
    a.reason = reason;
    return a;
  }

  int32_t ConfirmOffset(int i) const {
    switch (i) {
    case 0:
      return left - kConfirmMargin;
    case 1:
      return left + kConfirmMargin;
    case 2:
      return right + kConfirmMargin;
    default:
      return right - kConfirmMargin;
    }
  }

  Action HandleResult(bool on, uint64_t now) {
    switch (plan) {
    case Plan::Anchor:
    case Plan::Sweep:
      if (on) {
        anchor = cur;
        lo = anchor - fw;
        hi = anchor;
        plan = Plan::Left;
        return Go((lo + hi) / 2, false, now);
      }
      if (plan == Plan::Anchor) {
        return Abort("anchor off");
      }
      sweepK++;
      if (sweepK * fw >= kSweepLimit) {
        return Abort("sweep found no on point");
      }
      return Probe(sweepK * fw);

    case Plan::Left: {
      bool relight = false;
      if (on) {
        hi = cur;
      } else {
        lo = cur;
        relight = true;
      }
      if (hi - lo < kSearchStop) {
        left = (lo + hi) / 2;
        plan = Plan::RightLower;
        return Go(left + fw / 2, relight, now);
      }
      return Go((lo + hi) / 2, relight, now);
    }

    case Plan::RightLower:
      if (!on) {
        return Abort("right lower bound off");
      }
      lo = cur;
      hi = left + static_cast<int32_t>(fw * 1.3);
      plan = Plan::Right;
      return Go((lo + hi) / 2, false, now);

    case Plan::Right: {
      bool relight = false;
      if (on) {
        lo = cur;
      } else {
        hi = cur;
        relight = true;
      }
      if (hi - lo < kSearchStop) {
        right = (lo + hi) / 2;
        int32_t width = right - left;
        if (width < 0.8 * fw || width > 1.15 * fw) {
          return Abort("width");
        }
        plan = Plan::Confirm;
        ci = 0;
        return Go(ConfirmOffset(0), relight, now);
      }
      return Go((lo + hi) / 2, relight, now);
    }

    case Plan::Confirm: {
      bool expected = (ci % 2) == 1; // outer (off), inner (on), outer (off), inner (on)
      confirmVotes |= static_cast<uint32_t>(lastVotes & 0xF) << (4 * ci);
      if (on != expected) {
        static const char *names[4] = {"confirm left outer", "confirm left inner", "confirm right outer", "confirm right inner"};
        return Abort(names[ci]);
      }
      ci++;
      if (ci == 4) {
        active = false;
        sub = Sub::Idle;
        Action a;
        a.setOffset = true;
        a.offset = left + (right - left) / 2;
        a.result = 1;
        a.reason = "ok";
        return a;
      }
      return Go(ConfirmOffset(ci), !expected, now);
    }
    }
    return Action{};
  }
};

} // namespace psvr2_toolkit
