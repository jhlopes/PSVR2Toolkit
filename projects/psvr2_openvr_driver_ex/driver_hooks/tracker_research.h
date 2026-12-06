#pragma once

#include <cstdint>

namespace psvr2_toolkit {

// Per-controller tracker re-search helper (2b-6). Hooks Sony's per-controller LED-sync evaluation dispatcher
// (FUN_1801971f0) and, on Sony's own tracker thread, performs exactly what Sony's BG/STABLE timeout branch does
// (re-arm the per-controller timers and setSyncPhase(ctx, PRESCAN)) - for ONE controller, not both.
// Index convention of Sony's tracker: idx 0 = right, idx 1 = left (same as IrTrackerHooks / controllerCtx).
class TrackerResearch {
public:
  static void Install(uintptr_t baseAddress);
  static bool Enabled();

  // Ask for a re-search of one side (served on the next dispatcher call if the side is not already in PRESCAN and
  // Sony's LED detection mode byte is 0). Used after a latency calibration and after a display-frequency change.
  static void RequestRetrack(bool isLeft, const char *reason);

  // Feedback from libpad_SetSyncLedCommandHook (cross-check that a re-search reached the intended side).
  static void OnSetSyncPhase(bool isLeft, int phase, uint64_t nowUs);

  // Feedback from the tracking-state hook (lost/tracked edges): re-search -> tracked time, forced-count reset.
  static void OnTrackingEdge(bool isLeft, bool tracked, uint64_t nowUs);

  static uint32_t FastResearchCount(bool isLeft);
  static uint32_t RetrackCount(bool isLeft);
  // Failing episodes where Sony's stale eb0 alone would have triggered a fast re-search (blocked since fix-up 1).
  static uint32_t StaleBlockedCount(bool isLeft);
};

} // namespace psvr2_toolkit
