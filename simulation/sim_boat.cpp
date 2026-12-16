#include "sim_boat.hpp"
#include "mocks/Arduino.h"

// ═══════════════════════════════════════════════════════════════
// INCLUSION DE LA LOGIQUE DE NAVIGATION RÉELLE (boat/navigation.h)
// C'est le MÊME code que celui qui tourne sur l'ESP32.
// Modifier navigation.h = modifier le comportement réel ET simulé.
// ═══════════════════════════════════════════════════════════════
#include "../main/src/navigation/navigation.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>

namespace {
constexpr double SIM_EARTH_RADIUS_M = 6371000.0;

void computePathFromPosition(double fromLat, double fromLng, double toLat,
                             double toLng, double &distanceM,
                             double &headingDeg) {
  const double meanLatRad = (fromLat + toLat) * 0.5 * M_PI / 180.0;
  const double northM =
      (toLat - fromLat) * M_PI / 180.0 * SIM_EARTH_RADIUS_M;
  const double eastM = (toLng - fromLng) * M_PI / 180.0 *
                       SIM_EARTH_RADIUS_M * std::cos(meanLatRad);
  distanceM = std::hypot(eastM, northM);
  headingDeg = std::atan2(eastM, northM) * 180.0 / M_PI;
  if (headingDeg < 0.0)
    headingDeg += 360.0;
}
}

SimulatedBoat::SimulatedBoat()
    : currentWaypointId(-1), boatMode("standby"), windDirection(0),
      initialWindDirection(0), sailAngle(-10), rudderAngle(20),
      windObsStartLat(0), windObsStartLng(0) {
  nav_resetState(navState);
}

void SimulatedBoat::init(double startLat, double startLng, double windDir,
                         double windSpeed, double initialHeading) {
  environment.init(startLat, startLng, windDir, windSpeed, initialHeading);
  boatMode = "setup-ready";
  windDirection = windDir;
  initialWindDirection = windDir;
  estimatedWindDir = windDir;
  windAcquired = false;
  obsStarted = false;
  currentWaypointId = -1;

  // Placer l'aileron du bon côté selon le vent relatif initial
  // relativeWind > 0 → vent de tribord → aileron +10 (voile à bâbord)
  // relativeWind < 0 → vent de bâbord  → aileron -10 (voile à tribord)
  double relWind = windDir - initialHeading;
  while (relWind > 180)
    relWind -= 360;
  while (relWind < -180)
    relWind += 360;
  sailAngle = (relWind >= 0) ? 10.0f : -10.0f;
  rudderAngle = static_cast<float>(relWind / 2.0); // compensation mécanique initiale

  windObsStartLat = startLat;
  windObsStartLng = startLng;
  nav_resetState(navState);

  environment.setServoAngles(sailAngle, rudderAngle);

  std::cout << "\n======================================================"
            << std::endl;
  std::cout << "  AutoBoat Simulation  (REAL NAVIGATION CODE)" << std::endl;
  std::cout << "  Logic from: boat/navigation.h" << std::endl;
  std::cout << "======================================================\n"
            << std::endl;
}

void SimulatedBoat::addWaypoint(double lat, double lng) {
  Waypoint wpt = {lat, lng};
  waypoints.push_back(wpt);
  environment.addWaypoint(lat, lng);
  std::cout << "[BOAT] Waypoint " << (waypoints.size() - 1) << ": " << lat
            << ", " << lng << std::endl;
}

void SimulatedBoat::startWindObservation() {
  if (boatMode == "setup-ready") {
    boatMode = "wind-observation";
    obsStarted = false;
    windAcquired = false;
    const SimSensorState &sensor = environment.getSensorState();
    windObsStartLat = sensor.latitude;
    windObsStartLng = sensor.longitude;

    // Conserve l'amure initiale (+10 ou -10) et applique la compensation ±45°
    // pour que le safran physique reste à 0° au travers du vent (±90°).
    sailAngle = (sailAngle >= 0.0f) ? 10.0f : -10.0f;
    rudderAngle = (sailAngle >= 0.0f) ? 45.0f : -45.0f;
    environment.setServoAngles(sailAngle, rudderAngle);
    std::cout << "[BOAT] Starting wind observation (REAL CODE)..."
              << " aileron=" << sailAngle << " rudder=" << rudderAngle << std::endl;
  }
}

void SimulatedBoat::startNavigation() {
  if ((boatMode == "wind-ready" || boatMode == "wind-observation" ||
       boatMode == "setup-ready" || boatMode == "navigate") &&
      !waypoints.empty()) {
    currentWaypointId = 0;
    boatMode = "navigate";
    const SimSensorState &sensor = environment.getSensorState();
    double relativeWind = estimatedWindDir - sensor.heading;
    while (relativeWind > 180)
      relativeWind -= 360;
    while (relativeWind < -180)
      relativeWind += 360;
    rudderAngle = static_cast<float>(relativeWind / 2.0);
    nav_resetState(navState);
    std::cout << "[BOAT] Navigation started (REAL CODE), heading to waypoint 0"
              << " (estimatedWind=" << estimatedWindDir << " deg)" << std::endl;
  } else {
    std::cout << "[BOAT] ERROR: Cannot navigate (mode=" << boatMode
              << ", waypoints=" << waypoints.size() << ")" << std::endl;
  }
}

void SimulatedBoat::stopNavigation() {
  boatMode = "standby";
  std::cout << "[BOAT] Navigation stopped" << std::endl;
}

void SimulatedBoat::updateNavigationLogic(unsigned long dt_ms) {
  const SimBoatState &state = environment.getState();
  const SimSensorState &sensor = environment.getSensorState();

  if (boatMode == "wind-observation") {
    environment.setNavMode(0);

    if (!obsStarted) {
      obsStartLat = sensor.latitude;
      obsStartLon = sensor.longitude;
      smoothHeading = sensor.heading;
      obsStarted = true;
      std::cout << "[SIM] Début de l'estimation du vent..." << std::endl;
    } else if (state.speed > 0.2) {
      // Lissage du cap uniquement lorsque le bateau a un sillage significatif
      double d = nav_relativeAngle(smoothHeading, sensor.heading);
      smoothHeading = nav_normalizeAngle(smoothHeading + 0.1 * d);
    }

    double distToStart, headingToStart;
    computePathFromPosition(obsStartLat, obsStartLon, sensor.latitude,
                            sensor.longitude, distToStart, headingToStart);

    float obsRudder = (sailAngle >= 0.0f) ? 45.0f : -45.0f;
    NavResult r = nav_handleWindObservation(
        sensor.latitude, sensor.longitude, obsStartLat, obsStartLon,
        smoothHeading, distToStart, WIND_DISTANCE_SIM, sailAngle, obsRudder);

    sailAngle = r.sailAngle;
    rudderAngle = r.rudderAngle;
    environment.setServoAngles(sailAngle, rudderAngle);

    if (r.windAcquired) {
      boatMode = "wind-ready"; // Attend startNavigation() sans lire waypoints[-1]
      estimatedWindDir = r.acquiredWindDir;
      windAcquired = true;

      std::cout << "\n=======================================================" << std::endl;
      std::cout << ">>> [CRITIQUE] Vent estimé et VERROUILLÉ à : " << estimatedWindDir << "° <<<" << std::endl;
      std::cout << ">>> (Vent réel actuel : " << windDirection << "°) <<<" << std::endl;
      std::cout << "=======================================================\n" << std::endl;
    }
  } else if (boatMode == "navigate" && !waypoints.empty() &&
             currentWaypointId >= 0 && currentWaypointId < (int)waypoints.size()) {
    Waypoint &wpt = waypoints[currentWaypointId];

    double distance, wptHeading;
    computePathFromPosition(sensor.latitude, sensor.longitude, wpt.lat, wpt.lng,
                            distance, wptHeading);

    NavResult r = nav_handleNavigationWithState(
        navState,
        sensor.heading,
        wptHeading,
        distance,
        estimatedWindDir,
        sailAngle,
        rudderAngle,
        WAYPOINT_DISTANCE_SIM,
        sensor.latitude,
        sensor.longitude,
        wpt.lat,
        wpt.lng,
        corridorWidth,
        static_cast<double>(dt_ms) / 1000.0);

    sailAngle = r.sailAngle;
    rudderAngle = r.rudderAngle;

    float clampedSail = std::max(-10.0f, std::min(10.0f, sailAngle));
    float clampedRudder = std::max(-110.0f, std::min(110.0f, rudderAngle));
    environment.setServoAngles(clampedSail, clampedRudder);

    if (strcmp(r.mode, "vdb") == 0) {
      environment.setNavMode(1);
    } else if (strcmp(r.mode, "upwind-zigzag") == 0) {
      environment.setNavMode(6);
    } else if (strcmp(r.mode, "downwind-zigzag") == 0) {
      environment.setNavMode(7);
    } else if (strcmp(r.mode, "avoid-gybe") == 0) {
      environment.setNavMode(8);
    } else if (strcmp(r.mode, "lofer") == 0) {
      environment.setNavMode(3);
    } else if (strcmp(r.mode, "abattre") == 0) {
      environment.setNavMode(4);
    } else {
      environment.setNavMode(2);
    }

    if (r.logMessage && state.time % 3600000 < 100) {
      double debugEffectiveWind =
       nav_normalizeAngle(windDirection + navState.windOffsetDeg);

      double debugTargetPhase1 =
        nav_normalizeAngle(
        windDirection -
        navState.downwindSide * NAV_UPWIND_FORBIDDEN_ANGLE_DEG);
      
      double debugPhaseError =
         std::abs(nav_relativeAngle(sensor.heading, debugTargetPhase1));
      std::cout << "[NAV-REAL] " << r.logMessage << " | dist=" << (int)distance
                << "m | sail=" << clampedSail << " | rudder=" << clampedRudder
                << " (raw=" << r.rudderAngle << ")"
                << " | windOffset=" << navState.windOffsetDeg
                << " | trim=" << navState.rudderTrimDeg
                << " | effectiveWind=" << debugEffectiveWind
                << nav_normalizeAngle(windDirection + navState.windOffsetDeg)
                << " | phase=" << navState.empannagePhase
                << " | downwindSide=" << navState.downwindSide
                << " | targetPhase1=" << debugTargetPhase1
                << " | empannageWind=" << windDirection
                << " | targetPhase1=" << debugTargetPhase1
                << " | phaseError=" << debugPhaseError
                << std::endl; 
    }

    if (r.waypointReached) {
      if (currentWaypointId < (int)waypoints.size() - 1) {
        currentWaypointId++;
        const Waypoint &nextWpt = waypoints[currentWaypointId];

double nextDistance, nextHeading;
computePathFromPosition(
    sensor.latitude,
    sensor.longitude,
    nextWpt.lat,
    nextWpt.lng,
    nextDistance,
    nextHeading);

std::cout << "\n[DEBUG WP TRANSITION]"
          << " newWP=" << currentWaypointId
          << " | boatHeading=" << sensor.heading
          << " deg"
          << " | nextWptHeading=" << nextHeading
          << " deg"
          << " | distance=" << nextDistance
          << " m"
          << " | wind=" << windDirection
          << " deg"
          << std::endl;
        std::cout << "[NAV-REAL] Waypoint " << (currentWaypointId - 1)
                  << " reached! Moving to waypoint " << currentWaypointId
                  << std::endl;
      } else {
        std::cout << "[NAV-REAL] All waypoints reached!" << std::endl;
        boatMode = "standby";
      }
    }
  }
}

void SimulatedBoat::applyServoOutput() {}

void SimulatedBoat::stepSimulation(unsigned long dt_ms) {
  if (windChaos > 0.0 && boatMode == "navigate") {
    unsigned long currentTime = environment.getState().time;

    if (currentTime - lastWindChangeTime > 7200000 || lastWindChangeTime == 0) {
      double maxShift = 100.0 * windChaos;
      double shift = ((std::rand() % 2000) / 1000.0 - 1.0) * maxShift;

      targetWindDir = nav_normalizeAngle(initialWindDirection + shift);
      lastWindChangeTime = currentTime == 0 ? 1 : currentTime;
      std::cout << "[METEO] Nouvelle bascule en approche ! Cible: "
                << targetWindDir << "°" << std::endl;
    }

    double diff = nav_relativeAngle(windDirection, targetWindDir);
    double newWindDir = nav_normalizeAngle(windDirection + (diff * (dt_ms / 7200000.0)));

    double gust = ((std::rand() % 100) / 100.0 - 0.5) * 4.0 * windChaos;
    double newWindSpd = std::max(2.0, 5.0 + gust);

    // Change UNIQUEMENT le vent physique de l'environnement (le bateau reste aveugle)
    windDirection = newWindDir;
    environment.setWind(newWindDir, newWindSpd);

    corridorWidth = 100.0 + (5900.0 * windChaos * (std::abs(diff) / 100.0));
  }

  updateNavigationLogic(dt_ms);
  environment.update(dt_ms);
}

void SimulatedBoat::runSimulation(unsigned long duration_ms,
                                  unsigned long timeStep_ms) {
  unsigned long elapsedTime = 0;
  int stepCount = 0;

  while (elapsedTime < duration_ms) {
    stepSimulation(timeStep_ms);
    elapsedTime += timeStep_ms;
    stepCount++;

    // Afficher le statut toutes les 10 secondes simulées
    if (stepCount % (3600000 / timeStep_ms) == 0) {
      printStatus();
    }

    // Arrêter tôt si tous les waypoints sont atteints
    if (boatMode == "standby" && currentWaypointId >= 0) {
      break;
    }
  }

  std::cout << "\n[SIM] Simulation finished!" << std::endl;
  printStatus();
}

void SimulatedBoat::printStatus() const {
  const SimBoatState &state = environment.getState();

  std::cout << std::fixed << std::setprecision(6);
  std::cout << "[" << std::setw(6) << (state.time / 1000) << "s] "
            << "Pos: " << state.latitude << "°, " << state.longitude << "° | "
            << "Heading: " << std::setw(6) << std::setprecision(1)
            << state.heading << "° | "
            << "Speed: " << std::setw(4) << std::setprecision(2) << state.speed
            << "m/s | "
            << "Mode: " << boatMode << " | "
            << "Sail: " << std::setw(6) << std::setprecision(1)
            << state.sailAngle << "° | "
            << "Rudder: " << std::setw(6) << state.rudderAngle << "°"
            << std::endl;

  if (!waypoints.empty() && currentWaypointId >= 0 &&
      currentWaypointId < (int)waypoints.size()) {
    const Waypoint &wpt = waypoints[currentWaypointId];
    double distance, heading;
    environment.computeDistanceToWaypoint(wpt.lat, wpt.lng, distance, heading);
    std::cout << "         → Waypoint " << currentWaypointId << ": "
              << std::setprecision(0) << distance << "m away, bearing "
              << std::setprecision(1) << heading << "°" << std::endl;
  }
}
