#pragma once

// Toolkit diagnostics + feature switches (local reliability build).
//
// All lines are prefixed with "[PSVR2TK-DIAG]" so they can be grepped out of vrserver.txt
// (toolkit-work\sim\diag_report.py turns them into a per-controller health report).
//
// vrsettings section "playstation_vr2_ex":
//   diagnosticsLevel   int  0 = off, 1 = summary (default), 2 = verbose
//   useSonyLedPeriods  bool true = pass Sony's LED periods/offsets through (default), false = old Toolkit 32/32/20/9
//   btWritePolicy      int  0 = legacy v2 (4 in flight, disconnect on 3 s stall), 1 = new policy (default)
//   clockEstimator     int  0 = legacy EMA, 1 = robust (default)
//   latencyCalibration int  0 = off (fallback/last good offset), 1 = gated once per side (default), 2 = legacy
//   fastResearchMs     int  0 = off, else re-search after this many ms of a failing BG/STABLE (default 3500)
//   adaptiveSyncMode   int  0 = off, 1 = shadow/log only (default), 2 = hold the clock while DEGRADED
//   ledWindowMode      int  0 = always Sony-wide, 1 = adaptive, 2 = shadow (Sony-wide + 'would narrow' logs, default)
//                           3 = boost: never narrower than Sony; STABLE widened by 4 subgrids after a loss (test 4)

#include "util.h"
#include "utils/driver_settings.h"

#include <atomic>
#include <cstdint>

#include <windows.h>

namespace psvr2_toolkit {

struct ToolkitConfig {
  int diagnosticsLevel = 1;
  bool useSonyLedPeriods = true;
  int btWritePolicy = 1;
  int clockEstimator = 1;
  int latencyCalibration = 1;
  int fastResearchMs = 3500;
  int adaptiveSyncMode = 1;
  int ledWindowMode = 2;
  bool useToolkitSync = true;
  bool useEnhancedHaptics = true;
};

// Read once at startup (DeviceProviderProxy::InitOnce, before any hook is installed); read-only afterwards.
inline ToolkitConfig g_cfg;
inline int g_diagLevel = 1;

inline int DiagClampInt(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

inline void LoadToolkitConfig() {
  ToolkitConfig c;
  c.diagnosticsLevel = DiagClampInt(DriverSettings::GetInt32(STEAMVR_SETTINGS_DIAGNOSTICS_LEVEL, 1), 0, 2);
  c.useSonyLedPeriods = DriverSettings::GetBool(STEAMVR_SETTINGS_USE_SONY_LED_PERIODS, true);
  c.btWritePolicy = DiagClampInt(DriverSettings::GetInt32(STEAMVR_SETTINGS_BT_WRITE_POLICY, 1), 0, 1);
  c.clockEstimator = DiagClampInt(DriverSettings::GetInt32(STEAMVR_SETTINGS_CLOCK_ESTIMATOR, 1), 0, 1);
  c.latencyCalibration = DiagClampInt(DriverSettings::GetInt32(STEAMVR_SETTINGS_LATENCY_CALIBRATION, 1), 0, 2);
  c.fastResearchMs = DiagClampInt(DriverSettings::GetInt32(STEAMVR_SETTINGS_FAST_RESEARCH_MS, 3500), 0, 600000);
  c.adaptiveSyncMode = DiagClampInt(DriverSettings::GetInt32(STEAMVR_SETTINGS_ADAPTIVE_SYNC_MODE, 1), 0, 2);
  c.ledWindowMode = DiagClampInt(DriverSettings::GetInt32(STEAMVR_SETTINGS_LED_WINDOW_MODE, 2), 0, 3);
  c.useToolkitSync = DriverSettings::GetBool(STEAMVR_SETTINGS_USE_TOOLKIT_SYNC, SETTING_USE_TOOLKIT_SYNC_DEFAULT_VALUE);
  c.useEnhancedHaptics = DriverSettings::GetBool(STEAMVR_SETTINGS_USE_ENHANCED_HAPTICS, SETTING_USE_TOOLKIT_SYNC_DEFAULT_VALUE);
  g_cfg = c;
  g_diagLevel = c.diagnosticsLevel;

  // Always logged (once), even at level 0, so a log always says which build/settings produced it.
  Util::DriverLog("[PSVR2TK-DIAG] cfg diagnosticsLevel={}", c.diagnosticsLevel);
  Util::DriverLog("[PSVR2TK-DIAG] cfg useSonyLedPeriods={}", c.useSonyLedPeriods);
  Util::DriverLog("[PSVR2TK-DIAG] cfg btWritePolicy={}", c.btWritePolicy);
  Util::DriverLog("[PSVR2TK-DIAG] cfg clockEstimator={}", c.clockEstimator);
  Util::DriverLog("[PSVR2TK-DIAG] cfg latencyCalibration={}", c.latencyCalibration);
  Util::DriverLog("[PSVR2TK-DIAG] cfg fastResearchMs={}", c.fastResearchMs);
  Util::DriverLog("[PSVR2TK-DIAG] cfg adaptiveSyncMode={}", c.adaptiveSyncMode);
  Util::DriverLog("[PSVR2TK-DIAG] cfg ledWindowMode={}", c.ledWindowMode);
  Util::DriverLog("[PSVR2TK-DIAG] cfg useToolkitSync={}", c.useToolkitSync);
  Util::DriverLog("[PSVR2TK-DIAG] cfg useEnhancedHaptics={}", c.useEnhancedHaptics);
}

// Per-call-site rate limiter (one slot per side). Allow() is lock-free; a race can at worst let two lines through.
struct DiagRateLimit {
  std::atomic<uint64_t> lastMs{0};
  std::atomic<uint32_t> suppressed{0};

  bool Allow(uint64_t minIntervalMs, uint32_t &outSuppressed) {
    uint64_t now = GetTickCount64();
    uint64_t last = lastMs.load(std::memory_order_relaxed);
    if (last != 0 && now - last < minIntervalMs) {
      suppressed.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    lastMs.store(now, std::memory_order_relaxed);
    outSuppressed = suppressed.exchange(0, std::memory_order_relaxed);
    return true;
  }
};

inline const char *DiagSide(bool isLeft) { return isLeft ? "L" : "R"; }

} // namespace psvr2_toolkit

// Log only if diagnosticsLevel >= level. Arguments are not evaluated when the level is off.
#define PSVR2TK_DIAG(level, fmt, ...)                                                                                                                         \
  do {                                                                                                                                                        \
    if (::psvr2_toolkit::g_diagLevel >= (level)) {                                                                                                            \
      ::psvr2_toolkit::Util::DriverLog("[PSVR2TK-DIAG] " fmt, ##__VA_ARGS__);                                                                                 \
    }                                                                                                                                                         \
  } while (0)

// Same, but at most one line per minIntervalMs per call site and per slot (slot 0/1, e.g. the side), with a count of
// suppressed lines appended to the next one that gets through.
#define PSVR2TK_DIAG_RL(level, minIntervalMs, slot, fmt, ...)                                                                                                 \
  do {                                                                                                                                                        \
    if (::psvr2_toolkit::g_diagLevel >= (level)) {                                                                                                            \
      static ::psvr2_toolkit::DiagRateLimit _psvr2tk_rl[2];                                                                                                   \
      uint32_t _psvr2tk_sup = 0;                                                                                                                              \
      if (_psvr2tk_rl[(slot) ? 1 : 0].Allow((minIntervalMs), _psvr2tk_sup)) {                                                                                 \
        if (_psvr2tk_sup != 0) {                                                                                                                              \
          ::psvr2_toolkit::Util::DriverLog("[PSVR2TK-DIAG] " fmt " (+{} similar suppressed)", ##__VA_ARGS__, _psvr2tk_sup);                                   \
        } else {                                                                                                                                              \
          ::psvr2_toolkit::Util::DriverLog("[PSVR2TK-DIAG] " fmt, ##__VA_ARGS__);                                                                             \
        }                                                                                                                                                     \
      }                                                                                                                                                       \
    }                                                                                                                                                         \
  } while (0)
