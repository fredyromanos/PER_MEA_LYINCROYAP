#pragma once
#include <Arduino.h>

// Reads battery voltage via GPIO36 (SVP, ADC1_CH0) through the external
// divider R5=562kΩ (high side) / R6=120kΩ (low side).
// Call begin() once in setup, then readVolts() at any rate (4 Hz in DroneApp).
//
// Each readVolts() takes a burst of samples, drops the extremes (ESC/servo
// noise spikes), averages the rest, applies the bench calibration from
// Calibration.h and smooths the result with a low-pass filter.
class BatteryAdc {
public:
    void  begin();
    float readVolts();                         // filtered battery voltage (V)

    uint32_t lastPinMv()   const { return lastPinMv_; }    // trimmed-mean pin voltage (mV), for calibration
    float    lastRawVolts() const { return lastRawVolts_; } // unfiltered battery voltage (V)

private:
    static constexpr uint8_t SAMPLES = 16;   // burst size per readVolts()
    static constexpr uint8_t TRIM    = 4;    // samples dropped at each end after sorting

    uint32_t samplePinMv();                   // burst + sort + trimmed mean

    uint32_t lastPinMv_    = 0;
    float    lastRawVolts_ = 0.0f;
    float    filtered_     = 0.0f;
    bool     primed_       = false;
    uint8_t  logCount_     = 0;
};
