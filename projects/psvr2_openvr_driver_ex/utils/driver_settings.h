#pragma once

#include <openvr_driver.h>

#define STEAMVR_SETTINGS_SECTION_PLAYSTATION_VR2_EX "playstation_vr2_ex"

#define STEAMVR_SETTINGS_DISABLE_CHAPERONE "disableChaperone"
#define STEAMVR_SETTINGS_DISABLE_SENSE "disableSense"
#define STEAMVR_SETTINGS_DISABLE_GAZE "disableGaze"
#define STEAMVR_SETTINGS_USE_TOOLKIT_SYNC "useToolkitSync"
#define STEAMVR_SETTINGS_USE_ENHANCED_HAPTICS "useEnhancedHaptics"
#define STEAMVR_SETTINGS_DISABLE_HIDDEN_AREA_MESH "disableHiddenAreaMesh"

// Local reliability build switches (see utils/diag.h).
#define STEAMVR_SETTINGS_DIAGNOSTICS_LEVEL "diagnosticsLevel"
#define STEAMVR_SETTINGS_USE_SONY_LED_PERIODS "useSonyLedPeriods"
#define STEAMVR_SETTINGS_BT_WRITE_POLICY "btWritePolicy"
#define STEAMVR_SETTINGS_CLOCK_ESTIMATOR "clockEstimator"
#define STEAMVR_SETTINGS_LATENCY_CALIBRATION "latencyCalibration"
#define STEAMVR_SETTINGS_FAST_RESEARCH_MS "fastResearchMs"
#define STEAMVR_SETTINGS_ADAPTIVE_SYNC_MODE "adaptiveSyncMode"
#define STEAMVR_SETTINGS_LED_WINDOW_MODE "ledWindowMode"

#define SETTING_DISABLE_CHAPERONE_DEFAULT_VALUE false
#define SETTING_DISABLE_SENSE_DEFAULT_VALUE false
#define SETTING_DISABLE_GAZE_DEFAULT_VALUE false
#define SETTING_USE_TOOLKIT_SYNC_DEFAULT_VALUE true
#define SETTING_USE_ENHANCED_HAPTICS_DEFAULT_VALUE true
#define SETTING_DISABLE_HIDDEN_AREA_MESH_DEFAULT_VALUE false

namespace psvr2_toolkit {

class DriverSettings {
public:
  static bool GetBool(const char *pchSettingsKey, bool defaultValue) {
    vr::EVRSettingsError error;
    bool value = vr::VRSettings()->GetBool(STEAMVR_SETTINGS_SECTION_PLAYSTATION_VR2_EX, pchSettingsKey, &error);
    if (error != vr::EVRSettingsError::VRSettingsError_None) {
      value = defaultValue;
    }
    return value;
  }

  static int GetInt32(const char *pchSettingsKey, int defaultValue) {
    vr::EVRSettingsError error;
    int value = vr::VRSettings()->GetInt32(STEAMVR_SETTINGS_SECTION_PLAYSTATION_VR2_EX, pchSettingsKey, &error);
    if (error != vr::EVRSettingsError::VRSettingsError_None) {
      value = defaultValue;
    }
    return value;
  }
};

} // namespace psvr2_toolkit
