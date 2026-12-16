#pragma once
#include "../core/Types.h"
#include "../navigation/MissionPlan.h"

// Simulateur GPS physique boucle fermée (banc HIL) pour les tests en intérieur.
// Activé uniquement lorsque SIMULATE_GPS == 1 dans DebugConfig.h.
//
// Le vent météo réel simulé (trueWindDeg_) est piloté de l'extérieur via la
// commande LoRa "sim-wind" (script CLI sim_wind_cli.py), sans jamais prévenir
// l'algorithme de navigation ni WindEstimator :
//   - La voile s'aligne sur trueWindDeg_ (vent relatif = trueWindDeg - cap) ;
//   - Le couplage mécanique (-1/2) + la commande treuil déterminent le safran
//     physique dans l'eau, qui fait tourner le cap GPS simulé ;
//   - Le firmware embarqué ne voit QUE GpsPosition, comme sur l'eau.
class GpsSimulator {
public:
    // Initialise la position par défaut (rade de Brest) avec un fix valide.
    void begin(double startLat = 48.35120, double startLon = -4.56230);

    // Appelé à la réception d'une route LoRa : place le bateau au départ de la
    // mission. Si aucun vent CLI n'a encore été fixé, place le vent simulé
    // perpendiculaire à tribord du premier bord.
    void onMissionLoaded(const MissionPlan& plan);

    // Fixe le vent météo réel simulé (commande externe "sim-wind").
    // Ne modifie JAMAIS windDeg_ côté navigation !
    void setTrueWind(float deg);

    // Avance pendant wind-observation (treuil au neutre : le bateau s'équilibre
    // naturellement à +90° tribord du vent simulé, safran réel = 0°).
    void stepWindObs(float dtS, float maxSpeedMps);

    // Fait évoluer la trace GPS selon le vent météo simulé, le couplage -1/2
    // et les commandes voile / treuil / moteur calculées par AutoController.
    void stepPhysics(float sailDeg, float navRudderDeg, uint16_t esc1Us,
                     float dtS, float maxSpeedMps);

    // Maintient le bateau immobile tout en conservant un fix GPS valide.
    void holdPosition();

    const GpsPosition& position()    const { return pos_; }
    float              trueWindDeg() const { return trueWindDeg_; }

private:
    GpsPosition pos_{};
    float headingDeg_      = 0.0f;
    float speedMps_        = 0.0f;
    float physRudderDeg_   = 0.0f;
    float yawRateDps_      = 0.0f;
    float trueWindDeg_     = 90.0f;
    bool  windManuallySet_ = false;

    void advanceBy(float courseDeg, float distM, float speedMps);
};
