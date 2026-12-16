#pragma once
#include <Arduino.h>

namespace Calibration {

static constexpr uint32_t PWM_FREQ_HZ = 50;

// Futaba S3003 — sail aileron servo
// Futaba center standard is 1520 µs, not 1500.
// ±10° physical range: approximately ±55 µs from center (1520 ± 55).
// THESE VALUES MUST BE VERIFIED ON THE BENCH before water use.
static constexpr uint16_t SAIL_CENTER_US = 1520;
static constexpr uint16_t SAIL_PLUS_US   = 1575;  // +10° (aileron deflection, one tack)
static constexpr uint16_t SAIL_MINUS_US  = 1465;  // -10° (aileron deflection, other tack)

// Graupner REGATTA ECO II 5176 — winch servo on Safran linkage
// Positional multi-turn servo: PWM maps to shaft position, not speed.
// Full hardware range: 1000–2000 µs = ±3 turns = ±1080° → 500 µs / 1080° ≈ 0.463 µs/°.
// Vérifié au banc : +42 µs (1542 µs) fait tourner le safran d'environ +85..90°.
//   1458 µs = -90° | 1500 µs = 0° | 1542 µs = +90°  (±42 µs from center)
static constexpr uint16_t ROTOR_CENTER_US = 1500;
static constexpr uint16_t ROTOR_STOP_US   = ROTOR_CENTER_US;
static constexpr uint16_t ROTOR_MIN_US    = 1458;  // -90°
static constexpr uint16_t ROTOR_MAX_US    = 1542;  // +90°
static constexpr float    ROTOR_RANGE_DEG = 90.0f; // physical half-travel for ROTOR_MIN/MAX

// Autonomous navigation uses the FULL navigation command range
// (±NAV_RUDDER_COMMAND_LIMIT_DEG = ±110°, defined in navigation.h), mapped 1:1
// onto physical winch degrees at 42 µs / 90° ≈ 0.467 µs/°.
//   1500 ± 110° × (42 µs / 90°) ≈ 1449 / 1551 µs
static constexpr uint16_t ROTOR_AUTO_MIN_US = 1449;  // -110°
static constexpr uint16_t ROTOR_AUTO_MAX_US = 1551;  // +110°

// Sens de rotation du treuil de safran en mode autonome :
//   +1.0f : > 1500 µs compense un vent de tribord (+80° voile, -40° safran méca)
//           et ramène le safran physique à 0° (1519 µs pour +40°).
static constexpr float    ROTOR_AUTO_SIGN   = +1.0f;

// Pro-Tronik Black Fet ESCs — BIDIRECTIONAL throttle (avant / arrière).
//   1000 µs = pleine marche ARRIÈRE | 1500 µs = neutre/arrêt | 2000 µs = pleine marche AVANT
// IMPORTANT : la marche arrière n'existe que si l'ESC est programmé en mode
// bidirectionnel via la carte EPRG-3. Sinon < 1500 µs est ignoré (reste à l'arrêt).
static constexpr uint16_t ESC_REVERSE_MIN_US = 1000;  // -100 % (pleine marche arrière)
static constexpr uint16_t ESC_NEUTRAL_US     = 1500;  //    0 % (neutre / arrêt)
static constexpr uint16_t ESC_MAX_US         = 2000;  // +100 % (pleine marche avant)
// "Stop" canonique = neutre : utilisé au boot, en failsafe, mode Sail et arrêt auto.
static constexpr uint16_t ESC_STOP_US        = ESC_NEUTRAL_US;

// Manette de gaz à crans : largeur (en µs de CH3 autour de son centre) traitée
// comme neutre, pour avoir un vrai point d'arrêt franc au milieu de la course.
static constexpr uint16_t ESC_CENTER_DEADBAND_US = 40;

// ESC slew rate (µs per control tick) — protects drivetrain from brutal throttle jumps
static constexpr uint16_t ESC_SLEW_US = 30;

// ---- Wind estimation from GPS track (Phase 5) ----
// During a wind-observation maneuver the boat sails on a fixed tack and the
// wind direction is inferred from the smoothed GPS course once it has travelled
// far enough for the track to be meaningful.
static constexpr float WIND_OBS_DISTANCE_M  = 30.0f;  // min travel before estimate is valid
static constexpr float WIND_OBS_SMOOTH_ALPHA = 0.1f;  // circular EMA factor for GPS course

// ---- Mise à jour continue du vent en navigation (Piste 1 — couplage mécanique) ----
// Sur une fenêtre de WIND_EST_WINDOW_SEC secondes où le cap net ne change pas
// (|cap_fin - cap_début| ≤ WIND_EST_MAX_NET_TURN_DEG), l'intégrale du safran
// physique s'annule (même avec de petites oscillations dans les vagues) :
//   vent_observé = cap_moyen + 2 * angle_treuil_moyen + WIND_EST_MECH_OFFSET_DEG
static constexpr float   WIND_EST_MIN_SPEED_KMPH    = 2.0f;   // vitesse GPS min pour un cap fiable
static constexpr float   WIND_EST_MAX_YAW_RATE_DPS  = 12.0f;  // variation instantanée max (°/s) hors virage franc
static constexpr float   WIND_EST_MAX_NET_TURN_DEG  = 10.0f;  // écart de cap net max (°) sur toute la fenêtre
static constexpr uint8_t WIND_EST_WINDOW_SEC        = 8;      // durée de la fenêtre d'intégration (s)
static constexpr float   WIND_EST_ALPHA             = 0.35f;  // lissage circulaire EMA par fenêtre de 8 s
static constexpr float   WIND_EST_MAX_STEP_DEG      = 12.0f;  // pas max par fenêtre de 8 s (~1.5°/s)
static constexpr float   WIND_EST_MAX_RUDDER_DEG    = 105.0f; // ignore si treuil saturé (butée ±110°)
static constexpr float   WIND_EST_MECH_OFFSET_DEG   = 0.0f;   // décalage d'origine mécanique éventuel (°)

// Rejet d'un saut de cap GPS trop important
static constexpr float WIND_OBS_OUTLIER_REJECT_DEG = 60.0f;

// Lissage adaptatif : rapide au début, plus lent ensuite
static constexpr float   WIND_OBS_ALPHA_FAST   = 0.3f;
static constexpr float   WIND_OBS_ALPHA_SLOW   = WIND_OBS_SMOOTH_ALPHA;
static constexpr uint8_t WIND_OBS_FAST_SAMPLES = 5;

// Stabilité du cap avant validation du vent
static constexpr float   WIND_OBS_COURSE_STABILITY_DEG = 10.0f;
static constexpr uint8_t WIND_OBS_MIN_STABLE_SAMPLES   = 5;

// Si plusieurs valeurs aberrantes arrivent à la suite,
// on considère que le bateau a réellement changé de trajectoire
static constexpr uint8_t WIND_OBS_RESEED_OUTLIERS = 3;

// Nombre minimum de vrais échantillons GPS avant validation
static constexpr uint8_t WIND_OBS_MIN_SAMPLES = 10;

// Temps maximum autorisé pour réussir l'observation du vent
static constexpr uint32_t WIND_OBS_TIMEOUT_MS = 180000;
// ---- GPS course / heading validation ----

// En dessous de cette vitesse, le courseDeg GPS est considéré trop bruité.
static constexpr float GPS_COURSE_MIN_SPEED_KMPH = 1.0f;

// Pour commencer à faire confiance au cap GPS,
// on demande une vitesse un peu plus élevée.
static constexpr float HEADING_SPEED_ON_KMPH = 1.5f;

// Nombre de nouveaux échantillons GPS consécutifs nécessaires
// avant de déclarer le cap comme fiable.
static constexpr uint8_t HEADING_CONFIRM_SAMPLES = 3;

// Le GPS fonctionne environ à 1 Hz.
// Au-delà de 1.5 s sans nouvelle mesure, l'échantillon est considéré en retard.
static constexpr uint32_t HEADING_SAMPLE_GAP_MS = 1500;

// Si les échantillons disparaissent momentanément,
// on conserve le dernier bon cap pendant 2 secondes.
static constexpr uint32_t HEADING_HOLD_MS = 2000;

// Temps maximal pour essayer d'acquérir un cap GPS fiable.
static constexpr uint32_t HEADING_ACQUIRE_TIMEOUT_MS = 60000;  // circular EMA factor for GPS course
static constexpr float AUTO_PROP_MIN_SPEED_KMPH = 0.8f;
static constexpr float AUTO_PROP_TARGET_SPEED_KMPH = 2.0f;
static constexpr float AUTO_PROP_STOP_RADIUS_M = 15.0f;
static constexpr float AUTO_PROP_HEADING_MAX_DEG = 70.0f;

// Marche AVANT uniquement en mode auto (neutre = 1500 µs depuis le passage en
// bidirectionnel) : ces seuils restent au-dessus du neutre.
static constexpr uint16_t AUTO_ESC_MIN_US    = 1600;
static constexpr uint16_t AUTO_ESC_CRUISE_US = 1700;
static constexpr uint16_t AUTO_ESC_MAX_US    = 1850;


// --- Lecture batterie (Samya) ---
// For a two-point calibration (two pack voltages A and B):
//   GAIN = (Vm_A - Vm_B) / (Vraw_A - Vraw_B) ; OFFSET = Vm_A - GAIN × Vraw_A
// Bench 2026-10-14: at 11 dB the ADC read 745–785 mV for the same ~7.47 V pack
// while the multimeter read ~0.65 V on the pin → ADC moved to 2.5 dB.
// At 2.5 dB: 7.46 V multimeter -> pin=654.8mV (avg, matches multimeter on pin)
// raw (gain 1) = 3.7212 V → GAIN = 7.46 / 3.7212 = 2.0047.
// Real divider ratio ≈ 11.39 instead of 5.68 (R6 probably 56k instead of 120k).
// Recalibrate with  GAIN_new = GAIN_old × (V_multimeter / V_raw)
// Offset kept at 0: the value read with the battery unplugged is the ADC floor.
static constexpr float BAT_CAL_GAIN     = 2.0047f;
static constexpr float BAT_CAL_OFFSET_V = 0.0f;
// Low-pass filter on the battery reading (sampled at 4 Hz):
// 0.1 → time constant ≈ 2.5 s. Lower = smoother but slower.
// (0.25 let ±0.1 V noise spikes through at 2.5 dB attenuation)
static constexpr float BAT_FILTER_ALPHA = 0.1f;

} // namespace Calibration
