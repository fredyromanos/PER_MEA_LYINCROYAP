#include "GpsSimulator.h"
#include "../navigation/Navigator.h"
#include "../config/Calibration.h"
#include "../config/DebugConfig.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static constexpr double SIM_EARTH_R_M = 6371000.0;
static constexpr double SIM_DEG2RAD   = M_PI / 180.0;
static constexpr double SIM_RAD2DEG   = 180.0 / M_PI;

static float simWrap360(float deg) {
    float a = fmodf(deg, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a;
}

static float simWrap180(float deg) {
    float a = fmodf(deg + 180.0f, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a - 180.0f;
}

static float simResp(float dtS, float tauS) {
    if (tauS <= 0.0f) return 1.0f;
    return 1.0f - expf(-dtS / tauS);
}

void GpsSimulator::begin(double startLat, double startLon) {
    pos_.valid      = true;
    pos_.lat        = startLat;
    pos_.lon        = startLon;
    pos_.speedKmph  = 0.0f;
    pos_.courseDeg  = 0.0f;
    pos_.satellites = 8;
    pos_.hdop       = 1.0f;
    pos_.ageMs      = 0;

    headingDeg_      = 0.0f;
    speedMps_        = 0.0f;
    physRudderDeg_   = 0.0f;
    yawRateDps_      = 0.0f;
    trueWindDeg_     = 90.0f;  // Vent d'Est par défaut (perpendiculaire tribord au cap Nord)
    windManuallySet_ = false;
}

void GpsSimulator::onMissionLoaded(const MissionPlan& plan) {
    if (plan.count == 0) return;

    if (plan.count >= 2) {
        pos_.lat    = plan.waypoints[0].lat;
        pos_.lon    = plan.waypoints[0].lon;
        headingDeg_ = Navigator::bearingDeg(
            plan.waypoints[0].lat, plan.waypoints[0].lon,
            plan.waypoints[1].lat, plan.waypoints[1].lon
        );
    } else {
        // Un seul waypoint : place le bateau 80 m au sud, cap au nord.
        pos_.lat    = plan.waypoints[0].lat - (80.0 / SIM_EARTH_R_M) * SIM_RAD2DEG;
        pos_.lon    = plan.waypoints[0].lon;
        headingDeg_ = 0.0f;
    }

    // Si aucun vent externe n'a encore été envoyé par le CLI, place le vent
    // simulé perpendiculaire à tribord du premier bord.
    if (!windManuallySet_) {
        trueWindDeg_ = simWrap360(headingDeg_ + 90.0f);
    }

    speedMps_      = 0.0f;
    physRudderDeg_ = 0.0f;
    yawRateDps_    = 0.0f;

    pos_.courseDeg  = headingDeg_;
    pos_.speedKmph  = 0.0f;
    pos_.valid      = true;
    pos_.satellites = 8;
    pos_.hdop       = 1.0f;
    pos_.ageMs      = 0;

    DBG_GPS("SIM start pos=(%.6f, %.6f) hdg=%.0f° trueWind=%.0f°",
        pos_.lat, pos_.lon, headingDeg_, trueWindDeg_);
}

void GpsSimulator::setTrueWind(float deg) {
    trueWindDeg_     = simWrap360(deg);
    windManuallySet_ = true;
    DBG_GPS("SIM trueWind set -> %.0f°", trueWindDeg_);
}

void GpsSimulator::advanceBy(float courseDeg, float distM, float speedMps) {
    const float hdg     = simWrap360(courseDeg);
    const double rad    = (double)hdg * SIM_DEG2RAD;
    const double dNorth = (double)distM * cos(rad);
    const double dEast  = (double)distM * sin(rad);

    double cosLat = cos(pos_.lat * SIM_DEG2RAD);
    if (fabs(cosLat) < 1e-6) cosLat = 1e-6;

    pos_.lat       += (dNorth / SIM_EARTH_R_M) * SIM_RAD2DEG;
    pos_.lon       += (dEast  / (SIM_EARTH_R_M * cosLat)) * SIM_RAD2DEG;
    pos_.courseDeg  = hdg;
    pos_.speedKmph  = speedMps * 3.6f;
    pos_.valid      = true;
    pos_.satellites = 8;
    pos_.hdop       = 1.0f;
    pos_.ageMs      = 0;
}

void GpsSimulator::stepWindObs(float dtS, float maxSpeedMps) {
    if (dtS <= 0.0f || maxSpeedMps <= 0.0f) {
        holdPosition();
        return;
    }

    // Asservissement mécanique au neutre (treuil = 0°) :
    // quand la voile est à +90° tribord, le safran est à 0° et le bateau file droit.
    // S'il y a un écart, le safran vaut (90° - relWind)/2 et ramène le cap à trueWind - 90°.
    const float relWind          = simWrap180(trueWindDeg_ - headingDeg_);
    const float targetPhysRudder = (90.0f - relWind) * 0.5f;
    physRudderDeg_ += (targetPhysRudder - physRudderDeg_) * simResp(dtS, 0.7f);

    const float targetSpeed = maxSpeedMps;
    speedMps_ += (targetSpeed - speedMps_) * simResp(dtS, 2.0f);

    const float cmdYawRate = -physRudderDeg_ * 0.30f;
    yawRateDps_ += (cmdYawRate - yawRateDps_) * simResp(dtS, 1.0f);
    headingDeg_  = simWrap360(headingDeg_ + yawRateDps_ * dtS);

    advanceBy(headingDeg_, speedMps_ * dtS, speedMps_);
}

void GpsSimulator::stepPhysics(float sailDeg, float navRudderDeg, uint16_t esc1Us,
                               float dtS, float maxSpeedMps) {
    if (dtS <= 0.0f) return;

    // 1. Vent relatif entre la proue et la voile alignée sur le vent météo simulé
    const float relWind    = simWrap180(trueWindDeg_ - headingDeg_);
    const float absRelWind = fabsf(relWind);

    // 2. Polaire de vitesse (aile rigide + cohérence d'amure de l'aileron ±10°)
    bool aileronCoherent = false;
    if (fabsf(sailDeg) >= 1.0f) {
        aileronCoherent = (sailDeg > 0.0f && relWind > 0.0f) ||
                          (sailDeg < 0.0f && relWind < 0.0f);
    }

    float polarCoeff = 0.0f;
    if (absRelWind < 30.0f) {
        polarCoeff = 0.0f;
    } else if (absRelWind < 60.0f) {
        polarCoeff = 0.2f + 0.8f * (absRelWind - 30.0f) / 30.0f;
    } else if (absRelWind < 110.0f) {
        polarCoeff = 1.0f;
    } else if (absRelWind < 150.0f) {
        polarCoeff = 1.0f - 0.3f * (absRelWind - 110.0f) / 40.0f;
    } else {
        polarCoeff = 0.7f - 0.3f * (absRelWind - 150.0f) / 30.0f;
    }

    float targetSpeed = aileronCoherent ? (maxSpeedMps * polarCoeff) : 0.0f;

    // Appoint moteur éventuel si la propulsion auto s'active à basse vitesse
    if (esc1Us > Calibration::ESC_NEUTRAL_US + 20) {
        float motorRatio = (float)(esc1Us - Calibration::ESC_NEUTRAL_US) /
                           (float)(Calibration::ESC_MAX_US - Calibration::ESC_NEUTRAL_US);
        float motorSpeed = 0.8f * motorRatio;
        if (motorSpeed > targetSpeed) targetSpeed = motorSpeed;
    }

    const float speedTau = (targetSpeed < speedMps_) ? 6.0f : 2.0f;
    speedMps_ += (targetSpeed - speedMps_) * simResp(dtS, speedTau);
    if (speedMps_ < 0.01f) speedMps_ = 0.0f;

    // 3. Couplage mécanique voile–safran (-voile / 2) + commande treuil :
    //    avec l'angle d'attaque de l'aileron (±10°), la voile se cale à
    //    (relWind - sailDeg) → ex. +80° pour relWind=+90° et aileron=+10° →
    //    safran méca = -40° compensé exactement par navRudderDeg = +40°.
    const float wingAngleDeg     = relWind - sailDeg;
    const float targetPhysRudder = -wingAngleDeg * 0.5f + navRudderDeg;
    physRudderDeg_ += (targetPhysRudder - physRudderDeg_) * simResp(dtS, 0.7f);

    float steerEff = speedMps_ / 0.75f;
    if (steerEff < 0.22f) steerEff = 0.22f;
    if (steerEff > 1.0f)  steerEff = 1.0f;

    const float cmdYawRate = -physRudderDeg_ * 0.30f * steerEff;
    yawRateDps_ += (cmdYawRate - yawRateDps_) * simResp(dtS, 1.0f);
    headingDeg_  = simWrap360(headingDeg_ + yawRateDps_ * dtS);

    // 4. Mise à jour de la trace GPS simulée
    advanceBy(headingDeg_, speedMps_ * dtS, speedMps_);
}

void GpsSimulator::holdPosition() {
    speedMps_       = 0.0f;
    yawRateDps_     = 0.0f;
    pos_.speedKmph  = 0.0f;
    pos_.valid      = true;
    pos_.satellites = 8;
    pos_.hdop       = 1.0f;
    pos_.ageMs      = 0;
}
