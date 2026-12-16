#include "HeadingGate.h"
#include "../config/Calibration.h"

void HeadingGate::reset() {
    state_        = State{};
    confirmCount_ = 0;
    confirmed_    = false;
    lastGoodMs_   = 0;
    lastGoodDeg_  = 0.0f;
    lastSampleMs_ = 0;

    // On garde lastSeq_ :
    // un échantillon GPS déjà utilisé ne doit pas être compté une seconde fois.
}

const HeadingGate::State& HeadingGate::update(const GpsPosition& pos,
                                               uint32_t nowMs) {
    // Si le fix GPS n'est plus valide, le cap devient immédiatement invalide.
    if (!pos.valid) {
        reset();
        lastSeq_ = pos.courseSeq;
        return state_;
    }

    // Nouveau cap uniquement si courseSeq a changé.
    const bool newSample =
        pos.courseValid &&
        pos.courseSeq != lastSeq_;

    if (newSample) {
        lastSeq_ = pos.courseSeq;

        // Tant que le cap n'est pas encore confirmé,
        // on demande plusieurs bons échantillons consécutifs.
        if (!confirmed_) {
            const bool gap =
                confirmCount_ > 0 &&
                (uint32_t)(nowMs - lastSampleMs_) >
                    Calibration::HEADING_SAMPLE_GAP_MS;

            // Si les échantillons sont trop espacés
            // ou si la vitesse est trop faible,
            // on recommence la confirmation.
            if (gap ||
                pos.speedKmph < Calibration::HEADING_SPEED_ON_KMPH) {
                confirmCount_ = 0;
            }

            if (pos.speedKmph >= Calibration::HEADING_SPEED_ON_KMPH) {
                confirmCount_++;
            }

            if (confirmCount_ >=
                Calibration::HEADING_CONFIRM_SAMPLES) {
                confirmed_ = true;
            }
        }

        lastSampleMs_ = nowMs;

        // Une fois confirmé, on mémorise le dernier bon cap.
        if (confirmed_) {
            lastGoodMs_  = nowMs;
            lastGoodDeg_ = pos.courseDeg;
        }
    }

    // Pas encore assez de bons échantillons.
    if (!confirmed_) {
        state_ = State{};
        return state_;
    }

    const uint32_t age =
        (uint32_t)(nowMs - lastGoodMs_);

    // Cap GPS récent.
    if (age <= Calibration::HEADING_SAMPLE_GAP_MS) {
        state_.valid  = true;
        state_.deg    = lastGoodDeg_;
        state_.source = Gps;
    }

    // Plus de nouvelle mesure depuis un court instant :
    // on garde temporairement le dernier bon cap.
    else if (age <=
             Calibration::HEADING_SAMPLE_GAP_MS +
             Calibration::HEADING_HOLD_MS) {
        state_.valid  = true;
        state_.deg    = lastGoodDeg_;
        state_.source = Held;
    }

    // Le cap est maintenant trop ancien.
    else {
        const uint32_t seq = lastSeq_;

        reset();

        // On garde le numéro de la dernière mesure déjà consommée.
        lastSeq_ = seq;
    }

    return state_;
}