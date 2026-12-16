#include "LoRaComm.h"
#include "../drivers/LoRaRadio.h"
#include "../app/DroneApp.h"
#include "../navigation/MissionPlan.h"
#include "../config/DebugConfig.h"
#include "../config/Calibration.h"
#include <math.h>

void LoRaComm::begin(LoRaRadio& radio, DroneApp& app) {
    radio_ = &radio;
    app_   = &app;
    DBG_RADIO("begin OK");
}

void LoRaComm::update() {
    if (!radio_) return;
    if (!radio_->poll(rxBuf_, sizeof(rxBuf_))) return;
    lastRxRssi_ = radio_->rssi();
    DBG_RADIO("RX rssi=%d  %s", lastRxRssi_, rxBuf_);
    dispatch(rxBuf_);
}

void LoRaComm::sendHeartbeat(ControlMode mode, MissionState mState,
                              double lat, double lon, float heading,
                              float batVolts, uint8_t wptCur, uint8_t wptTotal,
                              float windDeg, uint16_t sailUs, uint16_t rotorUs,
                              bool gpsFix, uint8_t sats, float hdop, bool rcOk,
                              bool windObs, uint8_t windObsPct) {
    const char* modeStr;

    if (mode == ControlMode::Automatic || mode == ControlMode::Failsafe) {
        modeStr  = (mState == MissionState::Running || mState == MissionState::Returning)
                   ? "navigate" : "route-ready";
    } else {
        modeStr  = "standby";
    }

    // control_mode supprimé du heartbeat : 100 % redondant avec "mode"
    // (standby ⟺ radio, route-ready/navigate ⟺ autonomous). L'IHM le déduit.
    // Cela libère ~28 octets pour rester sous la limite LoRa de 255 octets.

    // Sail: binaire ±10° selon position par rapport au centre
    const int8_t sailDeg = (sailUs >= Calibration::SAIL_CENTER_US) ? 10 : -10;

    // Rotor: interpolation linéaire ROTOR_MIN/MAX (1417/1583 µs) → ±90°,
    // signée selon ROTOR_AUTO_SIGN pour correspondre à la convention navigation.h.
    const float rawRotorDeg =
        -Calibration::ROTOR_RANGE_DEG + (float)(rotorUs - Calibration::ROTOR_MIN_US)
        / (float)(Calibration::ROTOR_MAX_US - Calibration::ROTOR_MIN_US)
        * (2.0f * Calibration::ROTOR_RANGE_DEG);
    const int16_t rotorDeg = (int16_t)lroundf(Calibration::ROTOR_AUTO_SIGN * rawRotorDeg);

    // Fragment optionnel : progression de la mesure de vent (présent seulement
    // pendant la mesure, pour économiser des octets le reste du temps).
    char wobsFrag[16] = "";
    if (windObs) {
        snprintf(wobsFrag, sizeof(wobsFrag), ",\"wobs\":%u", (unsigned)windObsPct);
    }

    // Évite l'affichage "360" lors de l'arrondi de 359.6° → normalise en [0, 359].
    const int windInt = (((int)lroundf(windDeg) % 360) + 360) % 360;

    // Réductions de taille : heading entier, location 5 décimales (~1.1 m),
    // waypoints aplati en "wt"/"wc". L'IHM lit ces clés.
    char buf[320];
    snprintf(buf, sizeof(buf),
        "{\"origin\":\"boat\",\"type\":\"info\",\"message\":{"
        "\"mode\":\"%s\","
        "\"location\":[%.5f,%.5f],"
        "\"servos\":{\"sail\":%d,\"rudder\":%d},"
        "\"heading\":%.0f,"
        "\"wind\":%d,"
        "\"bat\":%.2f,"
        "\"fix\":%d,\"sat\":%u,\"hdop\":%.1f,\"rc\":%d,"
        "\"wt\":%u,\"wc\":%u"
        "%s"
        "}}",
        modeStr, lat, lon, (int)sailDeg, (int)rotorDeg,
        heading, windInt, batVolts,
        gpsFix ? 1 : 0, (unsigned)sats, hdop, rcOk ? 1 : 0,
        (unsigned)wptTotal, (unsigned)wptCur, wobsFrag);

    if (!radio_) return;
    if (radio_->send(buf)) {
        txCount_++;
        DBG_RADIO("HB TX #%lu mode=%s bat=%.2fV loc=(%.4f,%.4f)",
            (unsigned long)txCount_, modeStr, batVolts, lat, lon);
    }
}

void LoRaComm::dispatch(const char* json) {
    DBG_RADIO("dispatch: %.120s", json);
    if (!strstr(json, "\"origin\":\"server\"")) {
        DBG_RADIO("REJECTED: no origin:server");
        return;
    }
    if (!strstr(json, "\"type\":\"command\"")) {
        DBG_RADIO("REJECTED: no type:command");
        return;
    }
    const char* msg = strstr(json, "\"message\":");
    if (!msg) {
        DBG_RADIO("REJECTED: no message field");
        return;
    }

    if (strstr(msg, "\"waypoints\"")) {
        handleWaypoints(msg);
    } else if (strstr(msg, "\"wind-command\"")) {
        handleWindCommand(msg);
    } else if (strstr(msg, "\"sim-wind\"")) {
        handleSimWind(msg);
    } else if (strstr(msg, "\"navigate\"")) {
        app_->startMission();
        DBG_RADIO("CMD: navigate → startMission");
    } else if (strstr(msg, "\"stop\"")) {
        app_->stopMission();
        DBG_RADIO("CMD: stop → stopMission");
    } else if (strstr(msg, "\"home\"")) {
        handleHome(msg);
    } else if (strstr(msg, "\"wind-observation\"")) {
        app_->startWindObservation();
        DBG_RADIO("CMD: wind-observation → start GPS-track wind estimation");
    } else if (strstr(msg, "\"restart\"")) {
        DBG_RADIO("CMD: restart");
        delay(100);
        ESP.restart();
    }
}

void LoRaComm::handleWaypoints(const char* msg) {
    const char* numPtr = strstr(msg, "\"number\":");
    if (!numPtr) return;
    int count = atoi(numPtr + 9);
    if (count <= 0 || count > (int)MissionPlan::MAX_WAYPOINTS) return;

    const char* ptsPtr = strstr(msg, "\"points\":\"");
    if (!ptsPtr) return;
    ptsPtr += 10;
    const char* endQ = strchr(ptsPtr, '"');
    if (!endQ) return;
    size_t ptsLen = (size_t)(endQ - ptsPtr);
    if (ptsLen >= 200) return;

    char pts[200];
    memcpy(pts, ptsPtr, ptsLen);
    pts[ptsLen] = '\0';

    MissionPlan plan{};
    plan.mode = MissionMode::Linear;
    char* p   = pts;
    for (int i = 0; i < count && plan.count < MissionPlan::MAX_WAYPOINTS; i++) {
        double lat = atof(p);
        char* c1 = strchr(p, ',');
        if (!c1) break;
        p = c1 + 1;
        double lon = atof(p);
        Waypoint w; w.lat = lat; w.lon = lon; w.radiusM = 10.0f;
        plan.waypoints[plan.count++] = w;
        char* c2 = strchr(p, ',');
        if (c2) p = c2 + 1; else break;
    }
    if (plan.count > 0) {
        app_->loadMission(plan);
        DBG_RADIO("CMD: waypoints loaded (%u points)", plan.count);
    }
}

void LoRaComm::handleWindCommand(const char* msg) {
    const char* valPtr = strstr(msg, "\"value\":");
    if (!valPtr) return;
    float windDeg = (float)atoi(valPtr + 8);
    app_->setWindDirection(windDeg);
    DBG_RADIO("CMD: wind-command %.0f deg", windDeg);
}

void LoRaComm::handleSimWind(const char* msg) {
    const char* valPtr = strstr(msg, "\"value\":");
    if (!valPtr) return;
    float windDeg = (float)atoi(valPtr + 8);
    app_->setSimWind(windDeg);
    DBG_RADIO("CMD: sim-wind %.0f deg", windDeg);
}

void LoRaComm::handleHome(const char* msg) {
    const char* latPtr = strstr(msg, "\"lat\":");
    const char* lonPtr = strstr(msg, "\"lon\":");
    if (!latPtr || !lonPtr) return;
    double lat = atof(latPtr + 6);
    double lon = atof(lonPtr + 6);
    app_->setHome(lat, lon);
    DBG_RADIO("CMD: home (%.6f, %.6f)", lat, lon);
}
