#include "tracker_research.h"

#include "libpad_hooks.h"
#include "sense_controller.h"
#include "util.h"
#include "utils/diag.h"
#include "utils/hook_lib.h"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>

namespace psvr2_toolkit {

namespace {

// RVAs in Sony's driver (checked against sim\sony_bin\sony_driver.dll, sha256 aa0e1202...).
constexpr uintptr_t k_rvaDispatcher = 0x1971F0;  // FUN_1801971f0(ctx, x, int64 *now)
constexpr uintptr_t k_rvaSetSyncPhase = 0x194AF0; // FUN_180194af0(ctx, phase, arg)
constexpr uintptr_t k_rvaPhase = 0x362EA0;        // int  phase[idx]
constexpr uintptr_t k_rvaDetected = 0x362EA8;     // int  detected[idx] (0 = failing)
constexpr uintptr_t k_rvaElapsed = 0x362EB0;      // u64  eb0[idx] = c0 - a8 + now, computed by the dispatcher BEFORE the
                                                  //      evaluator; STALE on the call where det flips 1 -> 0 (the
                                                  //      evaluator then sets a8=now, c0=0, ec0=eb0 but not eb0)
constexpr uintptr_t k_rvaTimerStart = 0x3630A8;   // i64  a8[idx]
constexpr uintptr_t k_rvaTimerAccum = 0x3630C0;   // i64  c0[idx]
constexpr uintptr_t k_rvaEc0 = 0x362EC0;          // i64  ec0[idx]
constexpr uintptr_t k_rvaDa0 = 0x350DA0;          // u64  da0[idx]
constexpr uintptr_t k_rvaReason = 0x363050;      // std::string reason[idx] (0x20 each): Sony's last detection-failure reason,
                                                  //      written by the BG (FUN_1801975e0) and STABLE (FUN_1801992b0) evaluators
                                                  //      on this (tracker) thread: ALL_NOTHING, NOT_DETECT_2LED, NO_SYNC_MARKER,
                                                  //      NO_HIT, NO_3MATCH, GRID_SKIP, NO_MAX_MIN, NO_DIF_MAX_MIN; "" when fine
constexpr uintptr_t k_rvaModeByte = 0x35B9F5;     // u8   LED detection mode setting (0 = normal); NOT a reset flag

const uint8_t k_dispatcherPrologue[16] = {0x48, 0x89, 0x5c, 0x24, 0x18, 0x48, 0x89, 0x6c, 0x24, 0x20, 0x56, 0x57, 0x41, 0x54, 0x41, 0x55};
const uint8_t k_setSyncPhasePrologue[16] = {0x48, 0x89, 0x5c, 0x24, 0x10, 0x48, 0x89, 0x74, 0x24, 0x18, 0x55, 0x57, 0x41, 0x56, 0x48, 0x8b};

uintptr_t g_base = 0;
std::atomic<bool> g_enabled = false;

uint64_t (*g_dispatcherOrig)(int64_t ctx, uint64_t a2, int64_t *nowPtr) = nullptr;
uint64_t (*g_setSyncPhase)(int64_t ctx, int32_t phase, int32_t arg) = nullptr;

struct SideState {
  std::atomic<bool> requested = false;
  const char *requestReason = "";
  uint32_t forced = 0;          // fast re-searches since the side was last tracked for 10 s (tracker thread)
  uint64_t lastForcedUs = 0;    // host us (tracker thread)
  std::atomic<uint64_t> lastRetrackUs = 0;
  std::atomic<bool> awaitingTrack = false;
  const char *lastReason = "";
  std::atomic<uint32_t> fastCount = 0;
  std::atomic<uint32_t> retrackCount = 0;
  // Fix-up round 1: own failing timer (tracker thread): host us of the first hook call with phase 3/4 and det 0.
  uint64_t failSinceUs = 0;
  // Failing episodes where the stale eb0 alone would have triggered a fast re-search (the pre-fix-up bug).
  std::atomic<uint32_t> staleBlocked = 0;
  uint32_t trackedBlocked = 0; // test-1 fix: det==0 while tracked (BG phase) -> no re-search
  int prevDet = -1;            // Sony detection flag last seen (tracker thread)
  uint64_t detLostUs = 0;      // host us of the last det 1 -> 0 flip
  char lastSonyReason[24] = {};
  // cross-check (H)
  std::atomic<uint64_t> checkSinceUs = 0;
  std::atomic<bool> foreignSeen = false; // a PRESCAN for the OTHER side arrived while this side's check was pending
  std::atomic<int> mismatches = 0;
};
SideState g_side[2];

template <typename T> T &At(uintptr_t rva, int idx) { return *reinterpret_cast<T *>(g_base + rva + static_cast<uintptr_t>(idx) * sizeof(T)); }

// Copies Sony's MSVC std::string reason[idx] (SSO buffer at +0, size at +0x10, capacity at +0x18). Same thread as the
// writer, read right after the evaluator ran. All known reasons are <= 15 chars (inline buffer).
void ReadSonyReason(int idx, char *out, size_t outSize) {
  out[0] = '\0';
  const uint8_t *str = reinterpret_cast<const uint8_t *>(g_base + k_rvaReason + static_cast<uintptr_t>(idx) * 0x20);
  const uint64_t size = *reinterpret_cast<const uint64_t *>(str + 0x10);
  const uint64_t cap = *reinterpret_cast<const uint64_t *>(str + 0x18);
  if (cap > 15 || size >= outSize || size > cap) {
    snprintf(out, outSize, "?");
    return;
  }
  for (uint64_t i = 0; i < size; i++) {
    char c = static_cast<char>(str[i]);
    out[i] = (c >= 0x20 && c < 0x7f) ? c : '?';
  }
  out[size] = '\0';
}

// Mirrors Sony's own BG/STABLE timeout branch for one controller (FUN_1801975e0 / FUN_1801992b0).
void Retrack(int64_t ctx, int idx, int64_t *nowPtr, const char *reason, int phase, uint64_t elapsed) {
  uint64_t hostNow = GetHostTimestamp();
  SideState &s = g_side[idx];
  s.lastRetrackUs = hostNow;
  s.awaitingTrack = true;
  s.lastReason = reason;
  s.retrackCount++;
  s.failSinceUs = 0;
  // Armed before setSyncPhase: its LED command may reach libpad_SetSyncLedCommandHook synchronously.
  s.foreignSeen = false;
  s.checkSinceUs = hostNow;

  At<int64_t>(k_rvaTimerStart, idx) = *nowPtr;
  At<int64_t>(k_rvaTimerAccum, idx) = 0;
  At<int64_t>(k_rvaEc0, idx) = 0;
  At<uint64_t>(k_rvaDa0, idx) = 1;
  g_setSyncPhase(ctx, 1, 0);

  PSVR2TK_DIAG(1, "[{}] retrack reason={} phase={} elapsed={}ms", idx == 1 ? "L" : "R", reason, phase, elapsed / 1000); // 'fast': failing time
}

uint64_t DispatcherHook(int64_t ctx, uint64_t a2, int64_t *nowPtr) {
  uint64_t ret = g_dispatcherOrig(ctx, a2, nowPtr);
  if (!g_enabled || ctx == 0 || nowPtr == nullptr) {
    return ret;
  }
  int idx = *reinterpret_cast<int32_t *>(ctx + 8);
  if (idx < 0 || idx > 1) {
    return ret;
  }
  const bool isLeft = idx == 1;
  const char *side = isLeft ? "L" : "R";
  SideState &s = g_side[idx];

  int phase = At<int32_t>(k_rvaPhase, idx);
  int det = At<int32_t>(k_rvaDetected, idx);
  uint64_t elapsed = At<uint64_t>(k_rvaElapsed, idx);
  uint8_t mode = *reinterpret_cast<uint8_t *>(g_base + k_rvaModeByte);
  uint64_t hostNow = GetHostTimestamp();

  // How long this side has really been failing. eb0 (elapsed) must not be used as it is: on the call where det flips
  // 1 -> 0 it still holds the time spent in BG/STABLE (up to 100 s). Recompute it from Sony's own fields after the
  // original call (0 right after the flip; equal to the eb0 Sony compares against 13 s / 15 s on later calls), and
  // keep an own per-side timer as a second guard; both must reach fastResearchMs.
  // Sony's reason for losing LED detection (test 3: tells occlusion, ALL_NOTHING, from LED timing trouble).
  if (det != s.prevDet) {
    if ((phase == 3 || phase == 4) && s.prevDet == 1 && det == 0) {
      ReadSonyReason(idx, s.lastSonyReason, sizeof(s.lastSonyReason));
      s.detLostUs = hostNow;
      PSVR2TK_DIAG(1, "[{}] sony detect lost phase={} reason={}", side, phase, s.lastSonyReason[0] ? s.lastSonyReason : "-");
    } else if ((phase == 3 || phase == 4) && s.prevDet == 0 && det == 1 && s.detLostUs != 0) {
      PSVR2TK_DIAG(1, "[{}] sony detect back phase={} after {}ms (reason was {})", side, phase, (hostNow - s.detLostUs) / 1000,
                   s.lastSonyReason[0] ? s.lastSonyReason : "-");
      s.detLostUs = 0;
    }
    s.prevDet = det;
  }
  const bool failing = (phase == 3 || phase == 4) && det == 0;
  int64_t sonyFailUs = At<int64_t>(k_rvaTimerAccum, idx) - At<int64_t>(k_rvaTimerStart, idx) + *nowPtr;
  if (sonyFailUs < 0) {
    sonyFailUs = 0;
  }
  uint64_t ownFailUs = 0;
  if (failing) {
    if (s.failSinceUs == 0) {
      s.failSinceUs = hostNow;
      if (g_cfg.fastResearchMs > 0 && elapsed >= static_cast<uint64_t>(g_cfg.fastResearchMs) * 1000) {
        // This call is the 1 -> 0 flip (or the first failing call): the old code would have re-searched right here.
        uint32_t n = ++s.staleBlocked;
        PSVR2TK_DIAG_RL(2, 1000, isLeft, "[{}] fast re-search guard: det=0 phase={} stale eb0={}ms but failing for {}ms (n={})", side, phase,
                        elapsed / 1000, static_cast<uint64_t>(sonyFailUs) / 1000, n);
      }
    }
    ownFailUs = hostNow > s.failSinceUs ? hostNow - s.failSinceUs : 0;
  } else {
    s.failSinceUs = 0;
  }
  const uint64_t failUs = std::min<uint64_t>(static_cast<uint64_t>(sonyFailUs), ownFailUs);

  // Cross-check timeout (H): nothing seen within 100 ms is only logged (setSyncPhase sends no command in some modes).
  uint64_t since = s.checkSinceUs;
  if (since != 0 && hostNow > since && hostNow - since > 100000) {
    s.checkSinceUs = 0;
    if (s.foreignSeen.exchange(false)) {
      // Our re-search of this side produced a PRESCAN for the OTHER side only: index mapping looks wrong.
      int n = ++s.mismatches;
      PSVR2TK_DIAG(1, "retrack cross-check: re-search of {} produced a PRESCAN for the other side only ({}/2)", side, n);
      if (n >= 2) {
        g_enabled = false;
        PSVR2TK_DIAG(1, "retrack helper DISABLED (index mismatch); Sony's own re-search timing is used");
        return ret;
      }
    } else {
      PSVR2TK_DIAG(2, "[{}] retrack cross-check: no PRESCAN command seen within 100ms", side);
    }
  }

  // (E) explicit requests (calibration finished, display frequency changed).
  if (s.requested) {
    if (phase == 1) {
      s.requested = false;
      PSVR2TK_DIAG(2, "[{}] retrack request ({}) dropped: already in PRESCAN", side, s.requestReason);
    } else if (mode == 0) {
      s.requested = false;
      Retrack(ctx, idx, nowPtr, s.requestReason, phase, elapsed);
      return ret;
    }
  }

  SenseController &sc = SenseController::GetControllerByIsLeft(isLeft);

  // Reset the forced-re-search budget once the side has been tracked continuously for 10 s.
  uint64_t trackedSince = sc.GetTrackedSince();
  if (s.forced != 0 && trackedSince != 0 && hostNow > trackedSince && hostNow - trackedSince >= 10000000) {
    s.forced = 0;
  }

  // (D) fast re-search: BG/STABLE failing for fastResearchMs (Sony waits 13 s / 15 s).
  // Test 1 (20:32-20:42): Sony's det flag is 0 for the whole BG phase until BG converges (30-60 s is normal), while the
  // controller is tracked. So det==0 alone re-searched tracked controllers every 3.5 s and kept L out of STABLE for 6 min.
  // Now the controller must also be really lost (tracking hook) for fastResearchMs.
  // Test 3 (21:29:31): the strict flag (state == 9) dropped for 104 s while Sony and SteamVR still tracked the controller
  // (state 4..8, no [CONT_L] Lost, user saw nothing); the forced PRESCAN then took 105 s to lock. Use Sony's own lost rule.
  const uint64_t lostSince0 = sc.GetSonyLostSince();
  const bool trackedNow = lostSince0 == 0;
  const uint64_t reallyLostUs = (lostSince0 != 0 && hostNow > lostSince0) ? hostNow - lostSince0 : 0;
  if (failing && trackedNow && failUs >= static_cast<uint64_t>(g_cfg.fastResearchMs) * 1000 && g_cfg.fastResearchMs > 0) {
    s.trackedBlocked++;
    PSVR2TK_DIAG_RL(1, 30000, isLeft, "[{}] fast re-search skipped: det=0 in phase={} for {}ms but controller is tracked (n={})", side, phase,
                    failUs / 1000, s.trackedBlocked);
  }
  if (g_cfg.fastResearchMs > 0 && failing && failUs >= static_cast<uint64_t>(g_cfg.fastResearchMs) * 1000 && mode == 0 &&
      reallyLostUs >= static_cast<uint64_t>(g_cfg.fastResearchMs) * 1000 &&
      !LibpadHooks::IsCalibrating(isLeft) && sc.IsConnected() && !SenseController::PassThroughActive(hostNow) && s.forced < 3 &&
      (s.lastForcedUs == 0 || hostNow - s.lastForcedUs > 6000000)) {
    s.forced++;
    s.lastForcedUs = hostNow;
    s.fastCount++;
    if (g_diagLevel >= 1) {
      // Own evidence for the report (fix-up 2): Sony's det flag can drop before SteamVR logs "[CONT_x] Lost", so the
      // report judges from the tracking-hook state (same host clock as hostNow), not from the Lost log line.
      // tracking/lostFor now use Sony's own lost rule (state < 4 or pose invalid), the same one SteamVR logs.
      const int64_t lostForMs = static_cast<int64_t>(reallyLostUs / 1000);
      PSVR2TK_DIAG(1, "[{}] fast re-search phase={} after {}ms (sonyFail={}ms ownFail={}ms eb0={}ms) tracking=0 lostFor={}ms state={} reason={} ({}/3)", side,
                   phase, failUs / 1000, static_cast<uint64_t>(sonyFailUs) / 1000, ownFailUs / 1000, elapsed / 1000, lostForMs, sc.GetLastTrackState(),
                   s.lastSonyReason[0] ? s.lastSonyReason : "-", s.forced);
    }
    Retrack(ctx, idx, nowPtr, "fast", phase, failUs);
  }
  return ret;
}

} // namespace

void TrackerResearch::Install(uintptr_t baseAddress) {
  g_base = baseAddress;
  const uint8_t *d = reinterpret_cast<const uint8_t *>(baseAddress + k_rvaDispatcher);
  const uint8_t *p = reinterpret_cast<const uint8_t *>(baseAddress + k_rvaSetSyncPhase);
  if (memcmp(d, k_dispatcherPrologue, sizeof(k_dispatcherPrologue)) != 0 || memcmp(p, k_setSyncPhasePrologue, sizeof(k_setSyncPhasePrologue)) != 0) {
    Util::DriverLog("[PSVR2TK-DIAG] retrack helper disabled: Sony driver bytes differ from the analysed version (fast re-search off)");
    return;
  }
  g_setSyncPhase = reinterpret_cast<decltype(g_setSyncPhase)>(baseAddress + k_rvaSetSyncPhase);
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + k_rvaDispatcher), reinterpret_cast<void *>(DispatcherHook),
                       reinterpret_cast<void **>(&g_dispatcherOrig));
  g_enabled = true;
  PSVR2TK_DIAG(1, "retrack helper installed (fastResearchMs={})", g_cfg.fastResearchMs);
}

bool TrackerResearch::Enabled() { return g_enabled; }

void TrackerResearch::RequestRetrack(bool isLeft, const char *reason) {
  if (!g_enabled) {
    PSVR2TK_DIAG(1, "[{}] retrack request ({}) ignored: helper disabled", isLeft ? "L" : "R", reason);
    return;
  }
  SideState &s = g_side[isLeft ? 1 : 0];
  s.requestReason = reason;
  s.requested = true;
}

void TrackerResearch::OnSetSyncPhase(bool isLeft, int phase, uint64_t nowUs) {
  if (!g_enabled || phase != 1) {
    return;
  }
  int idx = isLeft ? 1 : 0;
  SideState &mine = g_side[idx];
  SideState &other = g_side[1 - idx];
  // A PRESCAN for this side right after our re-search of this side: the mapping is right.
  uint64_t m = mine.checkSinceUs;
  if (m != 0 && nowUs >= m && nowUs - m <= 100000) {
    mine.checkSinceUs = 0;
    PSVR2TK_DIAG(2, "[{}] retrack cross-check ok: PRESCAN for {} after {}ms", isLeft ? "L" : "R", isLeft ? "L" : "R", (nowUs - m) / 1000);
    return;
  }
  // A PRESCAN for this side while the OTHER side's check is pending: remembered; judged when that check times out
  // without a PRESCAN for the re-searched side (both sides can legitimately re-search at the same time).
  uint64_t o = other.checkSinceUs;
  if (o != 0 && nowUs >= o && nowUs - o <= 100000) {
    other.foreignSeen = true;
  }
}

void TrackerResearch::OnTrackingEdge(bool isLeft, bool tracked, uint64_t nowUs) {
  SideState &s = g_side[isLeft ? 1 : 0];
  if (tracked && s.awaitingTrack.exchange(false)) {
    uint64_t t = s.lastRetrackUs;
    PSVR2TK_DIAG(1, "[{}] retrack ({}) -> tracked after {}ms", isLeft ? "L" : "R", s.lastReason, nowUs > t ? (nowUs - t) / 1000 : 0);
  }
}

uint32_t TrackerResearch::FastResearchCount(bool isLeft) { return g_side[isLeft ? 1 : 0].fastCount; }
uint32_t TrackerResearch::RetrackCount(bool isLeft) { return g_side[isLeft ? 1 : 0].retrackCount; }
uint32_t TrackerResearch::StaleBlockedCount(bool isLeft) { return g_side[isLeft ? 1 : 0].staleBlocked; }

} // namespace psvr2_toolkit
