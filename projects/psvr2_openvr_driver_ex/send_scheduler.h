#pragma once

// btWritePolicy=1 send scheduling (fix-up round 1). Pure logic; mirrored 1:1 by toolkit-work\sim\send_sched_sim.py.
//
// Sony's own 1+1 model: one write in flight + one PENDING packet per controller. A Sense tick that finds the previous
// write still in flight parks its packet in the pending slot (no PCM chunk lost); the pending packet is written as
// soon as the in-flight write completes (Sense thread wait loop, right after the completion APC). Only when the slot
// is already full is the older pending packet replaced (a 'drop': its 32-sample PCM chunk is lost, newest state
// wins). A health warning is raised only for >= kWarnConsecutive drops in a row (one write of >= ~32 ms) or
// >= kWarnPerSecond drops within a 1 s bucket (the link cannot keep up), never for a single busy tick.
//
// Sense thread only (ticks, flushes and write-completion APCs all run there): no locking.

#include <atomic>
#include <cstdint>

namespace psvr2_toolkit {

class SendScheduler {
public:
  static constexpr uint32_t kWarnConsecutive = 3;
  static constexpr uint32_t kWarnPerSecond = 10;

  enum class Action { SendNow, Queue, Replace };
  enum class Warn { None, Consecutive, Rate };

  // Caller must try to flush the pending packet first (TakePending) so ordering is kept.
  Action OnTick(bool writeInFlight, uint64_t nowUs, Warn &warn) {
    warn = Warn::None;
    if (!writeInFlight) {
      consecutive = 0;
      return Action::SendNow;
    }
    if (!hasPending) {
      hasPending = true;
      consecutive = 0;
      queued++;
      return Action::Queue;
    }
    drops++;
    consecutive++;
    if (nowUs - bucketStartUs >= 1000000) {
      bucketStartUs = nowUs;
      bucketDrops = 0;
      bucketWarned = false;
    }
    bucketDrops++;
    if (consecutive == kWarnConsecutive) {
      warn = Warn::Consecutive;
    } else if (bucketDrops >= kWarnPerSecond && !bucketWarned) {
      bucketWarned = true;
      warn = Warn::Rate;
    }
    return Action::Replace;
  }

  bool HasPending() const { return hasPending; }

  // The pending packet was written (or discarded). Returns whether there was one.
  bool TakePending() {
    bool had = hasPending;
    hasPending = false;
    return had;
  }

  uint32_t Consecutive() const { return consecutive; }

  // Totals since the scheduler was created (diagnostics; read by other threads).
  std::atomic<uint32_t> queued = 0;
  std::atomic<uint32_t> drops = 0;

private:
  bool hasPending = false;
  uint32_t consecutive = 0;
  uint64_t bucketStartUs = 0;
  uint32_t bucketDrops = 0;
  bool bucketWarned = false;
};

} // namespace psvr2_toolkit
