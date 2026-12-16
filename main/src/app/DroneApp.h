#pragma once
#include "../drivers/RcReceiver.h"
#include "../drivers/McpwmActuators.h"
#include "../drivers/BatteryAdc.h"
#include "../drivers/GpsUart.h"
#include "../drivers/GpsSimulator.h"
#include "../drivers/LoRaRadio.h"
#include "../config/DebugConfig.h"
#include "../comm/LoRaComm.h"
#include "../control/ModeManager.h"
#include "../control/ManualController.h"
#include "../control/AutoController.h"
#include "../navigation/MissionManager.h"
#include "../navigation/WindEstimator.h"
#include "../core/Types.h"

class DroneApp {
public:
    void begin();
    void update();

    // --- Mission interface (called by the LoRa command handler) ---
    void loadMission(const MissionPlan& plan) {
        mission_.loadMission(plan);
#if SIMULATE_GPS
        simGps_.onMissionLoaded(plan);
#endif
    }
    void clearMission()                        { mission_.clearMission(); }
    void setHome(double lat, double lon)       { mission_.setHome(lat, lon); }
    void startMission()                        { windObsActive_ = false; windEst_.reset(); mission_.start(); }
    void stopMission()                         { windObsActive_ = false; windEst_.reset(); mission_.stop(); }
    void emergencyReturn()                     { windObsActive_ = false; windEst_.reset(); mission_.emergencyReturn(); }

    // Wind: set manually (wind-command) or estimated from the GPS track (wind-observation).
    void setWindDirection(float deg)           { windDeg_ = deg; windValid_ = true; windEst_.reset(); }
    void startWindObservation()                { windEst_.reset(); autoCtrl_.beginWindObservation(); windObsActive_ = true; }

    // Vent météo simulé (commande externe "sim-wind" pour banc HIL intérieur).
    // Modifie uniquement GpsSimulator sans jamais informer windDeg_.
    void setSimWind(float deg) {
#if SIMULATE_GPS
        simGps_.setTrueWind(deg);
#else
        (void)deg;
#endif
    }

private:
    RcReceiver       rc_;
    McpwmActuators   actuators_;
    BatteryAdc       battery_;
    GpsUart          gps_;
#if SIMULATE_GPS
    GpsSimulator     simGps_;
#endif
    LoRaRadio        loraRadio_;
    LoRaComm         lora_;
    ModeManager      modeManager_;
    ManualController manual_;
    AutoController   autoCtrl_;
    MissionManager   mission_;
    WindEstimator    windEst_;

    RcFrame         lastFrame_;
    ActuatorCommand lastCommand_;
    Waypoint        lastTarget_;
    bool            lastTargetActive_ = false;
    ControlMode     activeMode_       = ControlMode::Failsafe;
    ControlMode     prevMode_         = ControlMode::Failsafe;
    float           lastBatVolts_     = 0.0f;
    float           windDeg_          = 0.0f;
    bool            windValid_        = false;  // true once wind is set or estimated
    bool            windObsActive_    = false;  // wind-observation maneuver in progress
    uint32_t        lastGpsChars_     = 0;
    uint32_t        lastControlMs_    = 0;
    uint32_t        lastBatMs_        = 0;
    uint32_t        lastDebugMs_      = 0;
    uint32_t        lastLoraMs_       = 0;
    uint32_t        lastWindEstMs_    = 0;

    static constexpr uint32_t CONTROL_PERIOD_MS  = 20;    // 50 Hz
    static constexpr uint32_t BAT_PERIOD_MS      = 250;   // 4 Hz
    static constexpr uint32_t DEBUG_PERIOD_MS    = 200;   // 5 Hz
    static constexpr uint32_t LORA_PERIOD_MS     = 1000;  // 1 Hz heartbeat
    static constexpr uint32_t WIND_EST_PERIOD_MS = 1000;  // 1 Hz estimation passive du vent

    const GpsPosition& currentGps() const {
#if SIMULATE_GPS
        return simGps_.position();
#else
        return gps_.position();
#endif
    }

    void controlTick(uint32_t nowMs);
    void debugTick();
    void loraHbTick();
};
