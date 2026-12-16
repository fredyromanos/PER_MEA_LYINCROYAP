#pragma once
#include <Arduino.h>
#include "../core/Types.h"

// Estimateur passif continu de la direction du vent (Piste 1).
// Exploite le couplage mécanique voile–safran (rapport -1/2) avec angle
// d'attaque de l'aileron (±10°) :
//   voile = relWind - aileron  =>  safran_méca = -(relWind - aileron) / 2
// Sur une fenêtre de WIND_EST_WINDOW_SEC secondes où le cap net est stable,
// le safran physique moyen est nul et :
//   W_obs = normalize(cap_moyen + 2 * angle_treuil_moyen + aileron_moyen + offset_meca)
class WindEstimator {
public:
    void reset();

    // Accumule l'angle treuil (navigation.h) et l'angle aileron (±10°) à 50 Hz.
    void accumulateTick(float navRudderDeg, float sailDeg);

    // Appelé à 1 Hz. Renvoie true lorsqu'une fenêtre valide de WIND_EST_WINDOW_SEC
    // s'achève et met à jour windDeg (en degrés [0, 360)).
    bool update1Hz(const GpsPosition& pos,
                   const char* navMode,
                   uint16_t esc1Us,
                   float& windDeg);

    uint8_t stableSeconds()  const { return winSec_; }
    float   lastObsWindDeg() const { return lastObsWindDeg_; }
    float   lastDeltaDeg()   const { return lastDeltaDeg_; }

private:
    // Accumulateur 50 Hz (1 seconde courante)
    float    tickRudderSum_   = 0.0f;
    float    tickSailSum_     = 0.0f;
    uint16_t tickCount_       = 0;

    // Accumulateur de fenêtre (WIND_EST_WINDOW_SEC secondes)
    uint8_t  winSec_          = 0;
    float    winStartCourse_  = 0.0f;
    float    prevCourseDeg_   = 0.0f;
    float    winCosSum_       = 0.0f;
    float    winSinSum_       = 0.0f;
    float    winRudderSum_    = 0.0f;
    float    winSailSum_      = 0.0f;

    float    lastObsWindDeg_  = 0.0f;
    float    lastDeltaDeg_    = 0.0f;

    void resetWindow();
};
