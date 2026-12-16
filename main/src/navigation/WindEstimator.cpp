#include "WindEstimator.h"
#include "../config/Calibration.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static constexpr float WE_DEG2RAD = (float)(M_PI / 180.0);
static constexpr float WE_RAD2DEG = (float)(180.0 / M_PI);

static float wrap360(float deg) {
    float a = fmodf(deg, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a;
}

static float wrap180(float deg) {
    float a = fmodf(deg + 180.0f, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a - 180.0f;
}

static bool isNavModeEligible(const char* navMode) {
    if (!navMode || navMode[0] == '\0') return false;
    // Exclure uniquement les états hors navigation active.
    // Les vrais virages (vdb / avoid-gybe) sont automatiquement filtrés par
    // la contrainte d'équilibre de cap sur la fenêtre de 8 s ; cela permet en
    // revanche de débloquer le bateau s'il reste bloqué en ligne droite dans
    // avoid-gybe à cause d'une bascule de vent.
    if (strcmp(navMode, "wind-observation") == 0) return false;
    if (strcmp(navMode, "wind-acquired") == 0)    return false;
    if (strcmp(navMode, "reached") == 0)          return false;
    if (strcmp(navMode, "idle") == 0)             return false;
    return true;
}

void WindEstimator::reset() {
    tickRudderSum_  = 0.0f;
    tickSailSum_    = 0.0f;
    tickCount_      = 0;
    lastObsWindDeg_ = 0.0f;
    lastDeltaDeg_   = 0.0f;
    resetWindow();
}

void WindEstimator::resetWindow() {
    winSec_         = 0;
    winStartCourse_ = 0.0f;
    prevCourseDeg_  = 0.0f;
    winCosSum_      = 0.0f;
    winSinSum_      = 0.0f;
    winRudderSum_   = 0.0f;
    winSailSum_     = 0.0f;
}

void WindEstimator::accumulateTick(float navRudderDeg, float sailDeg) {
    tickRudderSum_ += navRudderDeg;
    tickSailSum_   += sailDeg;
    tickCount_++;
}

bool WindEstimator::update1Hz(const GpsPosition& pos,
                              const char* navMode,
                              uint16_t esc1Us,
                              float& windDeg) {
    if (tickCount_ == 0) {
        resetWindow();
        return false;
    }

    const float secRudderDeg = tickRudderSum_ / (float)tickCount_;
    const float secSailDeg   = tickSailSum_   / (float)tickCount_;
    tickRudderSum_ = 0.0f;
    tickSailSum_   = 0.0f;
    tickCount_     = 0;

    // 1. Garde-fous : GPS valide, vitesse suffisante, moteur coupé,
    //    hors états inactifs, treuil non collé en butée.
    if (!pos.valid ||
        pos.speedKmph < Calibration::WIND_EST_MIN_SPEED_KMPH ||
        esc1Us != Calibration::ESC_STOP_US ||
        !isNavModeEligible(navMode) ||
        fabsf(secRudderDeg) > Calibration::WIND_EST_MAX_RUDDER_DEG) {
        resetWindow();
        return false;
    }

    // 2. Détection de virage franc (instantané) : réinitialise la fenêtre.
    if (winSec_ == 0) {
        winStartCourse_ = pos.courseDeg;
        prevCourseDeg_  = pos.courseDeg;
    } else {
        const float dHdg = wrap180(pos.courseDeg - prevCourseDeg_);
        prevCourseDeg_ = pos.courseDeg;
        if (fabsf(dHdg) > Calibration::WIND_EST_MAX_YAW_RATE_DPS) {
            resetWindow();
            return false;
        }
    }

    // 3. Intégration du cap (moyenne circulaire), du treuil et de l'aileron.
    const float rad = pos.courseDeg * WE_DEG2RAD;
    winCosSum_    += cosf(rad);
    winSinSum_    += sinf(rad);
    winRudderSum_ += secRudderDeg;
    winSailSum_   += secSailDeg;
    winSec_++;

    if (winSec_ < Calibration::WIND_EST_WINDOW_SEC) {
        return false;
    }

    // 4. Vérification de l'équilibre global sur la fenêtre :
    //    le cap net entrée/sortie doit être quasiment nul (→ safran moyen ≈ 0).
    const float netTurnDeg  = wrap180(pos.courseDeg - winStartCourse_);
    const float meanHdgDeg  = wrap360(atan2f(winSinSum_, winCosSum_) * WE_RAD2DEG);
    const float meanRudDeg  = winRudderSum_ / (float)winSec_;
    const float meanSailDeg = winSailSum_   / (float)winSec_;

    // Fenêtre consommée : on repart proprement sur une fenêtre fraîche pour
    // laisser le temps au bateau de réagir au nouvel estimé.
    resetWindow();

    if (fabsf(netTurnDeg) > Calibration::WIND_EST_MAX_NET_TURN_DEG) {
        return false;
    }

    // 5. Estimation passive par couplage mécanique voile–safran (avec angle
    //    d'attaque aileron ±10°) :
    //    -(relWind - aileron) / 2 + treuil = 0
    //    => W_obs = cap_moyen + 2 * treuil_moyen + aileron_moyen + offset_méca
    const float wObs = wrap360(
        meanHdgDeg + 2.0f * meanRudDeg + meanSailDeg + Calibration::WIND_EST_MECH_OFFSET_DEG
    );
    const float deltaW = wrap180(wObs - windDeg);

    float step = Calibration::WIND_EST_ALPHA * deltaW;
    if (step >  Calibration::WIND_EST_MAX_STEP_DEG) step =  Calibration::WIND_EST_MAX_STEP_DEG;
    if (step < -Calibration::WIND_EST_MAX_STEP_DEG) step = -Calibration::WIND_EST_MAX_STEP_DEG;

    windDeg         = wrap360(windDeg + step);
    lastObsWindDeg_ = wObs;
    lastDeltaDeg_   = deltaW;
    return true;
}
