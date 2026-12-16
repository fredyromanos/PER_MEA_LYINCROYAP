#include "BatteryAdc.h"
#include "../config/BoardConfig.h"
#include "../config/Calibration.h"
#include "../config/DebugConfig.h"

// R5=562kΩ (high side, battery to ADC pin), R6=120kΩ (low side to GND)
// V_bat = V_pin × (R5+R6)/R6
static constexpr float DIVIDER_RATIO = (562000.0f + 120000.0f) / 120000.0f;

// 2.5 dB instead of 11 dB: the real divider (ratio ≈ 11.39 measured on the bench)
// keeps the pin below ~0.9 V for a full 2S pack, where 11 dB read 75–135 mV
// too high and drifted. 2.5 dB is calibrated/linear from ~100 to ~1250 mV
// (≈ 13 V battery with the real divider). Above that the reading saturates.
static constexpr uint32_t PIN_LINEAR_MAX_MV = 1250;

void BatteryAdc::begin() {
    // Global + per-pin attenuation: on Arduino Core 3.0.x analogReadMilliVolts()
    // builds its calibration curve from the GLOBAL attenuation, so both must match.
    analogSetAttenuation(ADC_2_5db);
    analogSetPinAttenuation(BoardConfig::BATTERY_ADC_PIN, ADC_2_5db);

    // First conversion after init is unreliable — discard it, then prime the filter
    (void)analogReadMilliVolts(BoardConfig::BATTERY_ADC_PIN);
    readVolts();

    DBG_BAT("ADC init GPIO%d attn=2.5dB divider=%.3fx gain=%.4f offset=%.3fV -> %.2fV (pin %lumV)",
        BoardConfig::BATTERY_ADC_PIN, DIVIDER_RATIO,
        Calibration::BAT_CAL_GAIN, Calibration::BAT_CAL_OFFSET_V,
        filtered_, (unsigned long)lastPinMv_);
}

uint32_t BatteryAdc::samplePinMv() {
    uint16_t s[SAMPLES];
    for (uint8_t i = 0; i < SAMPLES; i++) {
        s[i] = static_cast<uint16_t>(analogReadMilliVolts(BoardConfig::BATTERY_ADC_PIN));
    }

    // Insertion sort (16 values — cheap) then average the middle part
    for (uint8_t i = 1; i < SAMPLES; i++) {
        const uint16_t v = s[i];
        int8_t j = i - 1;
        while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
        s[j + 1] = v;
    }

    uint32_t sum = 0;
    for (uint8_t i = TRIM; i < SAMPLES - TRIM; i++) sum += s[i];
    return sum / (SAMPLES - 2 * TRIM);
}

float BatteryAdc::readVolts() {
    // ADC never reads 0: at 2.5 dB, 0 V on the pin reads ~100 mV (floor)
    lastPinMv_    = samplePinMv();
    lastRawVolts_ = (lastPinMv_ * DIVIDER_RATIO / 1000.0f) * Calibration::BAT_CAL_GAIN
                  + Calibration::BAT_CAL_OFFSET_V;
    if (lastRawVolts_ < 0.0f) lastRawVolts_ = 0.0f;

    if (!primed_) {
        filtered_ = lastRawVolts_;
        primed_   = true;
    } else {
        filtered_ += Calibration::BAT_FILTER_ALPHA * (lastRawVolts_ - filtered_);
    }

    // Log raw pin voltage every ~5 s (at 4 Hz) — used for the bench calibration
    if (++logCount_ >= 20) {
        logCount_ = 0;
        DBG_BAT("pin=%lumV raw=%.2fV filt=%.2fV%s",
            (unsigned long)lastPinMv_, lastRawVolts_, filtered_,
            lastPinMv_ > PIN_LINEAR_MAX_MV ? "  WARN: pin > 1250mV, ADC saturated at 2.5dB" :
            lastPinMv_ < 120               ? "  WARN: pin ~0V, divider disconnected?" : "");
    }

    return filtered_;
}
