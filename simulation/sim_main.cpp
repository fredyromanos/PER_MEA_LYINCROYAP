#include "export/sim_html_export.hpp"
#include "mocks/Arduino.h"
#include "sim_boat.hpp"
#include <cmath>
#include <iostream>
#include <filesystem>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <fstream>
#include "export/sim_vv_archive.hpp"


ScenarioData runScenario1() {
  std::cout << "\n========== SCENARIO 1: Simple  ==========" << std::endl;
  SimTime::init();

  SimulatedBoat boat;
  boat.init(48.340, -4.520, 0, 4.0, 90);
  boat.addWaypoint(48.34, -4.510);
  boat.startWindObservation();
  boat.runSimulation(60, 100);
  boat.setWindDirection(0);
  boat.startNavigation();
  boat.runSimulation(6400000, 100);

  return {"S1 SIMPLE", boat.getHistory(), boat.getWaypointPairs(),
          boat.getInitialWindDir(), boat.getWindSpeed()};
}
ScenarioData runScenario2() {
  std::cout << "\n========== SCENARIO 2: Navigation VDB  =========="
            << std::endl;
  SimTime::init();

  SimulatedBoat boat;
  boat.init(48.340, -4.520, 90, 4.0, 45);
  boat.addWaypoint(48.34, -4.510);
  boat.startWindObservation();
  boat.runSimulation(0, 100);
  boat.setWindDirection(90);
  boat.startNavigation();
  boat.runSimulation(64000000, 100);

  return {"S2 VDB", boat.getHistory(), boat.getWaypointPairs(),
          boat.getInitialWindDir(), boat.getWindSpeed()};
}

ScenarioData runScenario3() {
  std::cout << "\n========== SCENARIO 3: Navigation LOFER  =========="
            << std::endl;
  SimTime::init();

  SimulatedBoat boat;
  boat.init(48.340, -4.520, 220.0, 4.0, 0);
  boat.addWaypoint(48.3405, -4.5280);
  boat.startWindObservation();
  boat.runSimulation(60000, 100);
  boat.setWindDirection(220);
  boat.startNavigation();
  boat.runSimulation(6400000, 100);

  return {"S3 Lofer", boat.getHistory(), boat.getWaypointPairs(),
          boat.getInitialWindDir(), boat.getWindSpeed()};
}

ScenarioData runScenario4() {
  std::cout << "\n========== SCENARIO 4: Navigation ABATTRE  "
               "=========="
            << std::endl;
  SimTime::init();

  SimulatedBoat boat;
  boat.init(48.340, -4.520, 90, 4.0, 315);
  boat.addWaypoint(48.349, -4.528);
  boat.startWindObservation();
  boat.runSimulation(60000, 100);
  boat.setWindDirection(90);
  boat.startNavigation();
  boat.runSimulation(9900000, 100);

  return {"S4 Abattre", boat.getHistory(), boat.getWaypointPairs(),
          boat.getInitialWindDir(), boat.getWindSpeed()};
}

ScenarioData runScenario5() {
  std::cout << "\n========== SCENARIO 5: Test Reel 2 WPT  =========="
            << std::endl;
  SimTime::init();

  SimulatedBoat boat;
  boat.init(48.340, -4.520, 315, 3.0, 225);
  boat.addWaypoint(48.3350, -4.5280);
  boat.addWaypoint(48.3440, -4.5150);
  boat.startWindObservation();
  boat.runSimulation(60000, 100);
  boat.setWind(315, 3.0);
  boat.startNavigation();
  boat.runSimulation(800000, 100);
  boat.setWind(90, 3.8);
  boat.runSimulation(1200000, 100);

  return {"S5 Complex", boat.getHistory(), boat.getWaypointPairs(),
          boat.getInitialWindDir(), boat.getWindSpeed()};
}

ScenarioData runScenario6() {
  std::cout << "\n========== SCENARIO 6: Navigation DOWNWIND  =========="
            << std::endl;
  SimTime::init();

  SimulatedBoat boat;
  boat.init(48.340, -4.520, 270, 4.0, 45);
  boat.addWaypoint(48.34, -4.51);
  boat.startWindObservation();
  boat.runSimulation(60000, 100);
  boat.setWindDirection(270);
  boat.startNavigation();
  boat.runSimulation(6400000, 100);

  return {"S6 Downwind", boat.getHistory(), boat.getWaypointPairs(),
          boat.getInitialWindDir(), boat.getWindSpeed()};
}

ScenarioData runScenario7() {
  std::cout << "\n========== SCENARIO 7: Grand Test Autonomie Océanique (7 Jours) ==========" << std::endl;
  SimTime::init();

  SimulatedBoat boat;
  // Départ au milieu de l'océan (Lat 45.0, Lon -5.0) pour éviter la terre
  // Vent constant du Nord (0°) à 5 m/s
  boat.init(45.000, -5.000, 0, 5.0, 90);

  boat.setCorridorWidth(100.0);

  // Parcours carré géant (~110 km de côté) pour laisser le temps à l'algo de se stabiliser
  boat.addWaypoint(45.000, -4.000); // WP 1: Cap à l'Est (Travers)
  boat.addWaypoint(46.000, -4.000); // WP 2: Cap au Nord (Remontée au vent / Zigzag)
  boat.addWaypoint(46.000, -5.000); // WP 3: Cap à l'Ouest (Travers)
  boat.addWaypoint(45.000, -5.000); // WP 4: Cap au Sud (Descente vent arrière / Zigzag)

  boat.startWindObservation();
  boat.runSimulation(60000, 50); // 1 minute d'observation
  
  boat.setWindDirection(0); // Le vent reste fixe au Nord
  boat.startNavigation();
  
  // Simulation sur 7 JOURS complets
  constexpr unsigned long SEVEN_DAYS_MS = 7UL * 24UL * 60UL * 60UL * 1000UL;
  // On passe le pas de temps à 1000ms (1 sec) pour simuler 7 jours sans faire exploser la RAM
  boat.runSimulation(SEVEN_DAYS_MS, 1000);

  return {"S7 Autonomie Océanique", boat.getHistory(), boat.getWaypointPairs(),
          boat.getInitialWindDir(), boat.getWindSpeed()};
}

ScenarioData runScenario8() {
  std::cout << "\n========== SCENARIO 8: HIGH INTENSITY CHAOS ==========" << std::endl;
  SimTime::init();

  std::srand(12345);

  SimulatedBoat boat;
  boat.init(45.000, -5.000, 0, 5.0, 90);
  
  boat.setWindChaos(0.7);

  // Le grand carré océanique
  boat.addWaypoint(45.000, -4.000); 
  boat.addWaypoint(46.000, -4.000); 
  boat.addWaypoint(46.000, -5.000); 
  boat.addWaypoint(45.000, -5.000); 

  boat.startWindObservation();
  boat.runSimulation(60000, 50); 
  
  boat.startNavigation();
  constexpr unsigned long SEVEN_DAYS_MS = 7UL * 24UL * 60UL * 60UL * 1000UL;
  boat.runSimulation(SEVEN_DAYS_MS, 1000);

  return {"S8 Chaos Aleatoire", boat.getHistory(), boat.getWaypointPairs(),
          boat.getInitialWindDir(), boat.getWindSpeed()};
}

int main(int argc, char *argv[]) {
  std::cout << "╔═══════════════════════════════════════╗" << std::endl;
  std::cout << "║   AutoBoat - V&V Simulation System    ║" << std::endl;
  std::cout << "╚═══════════════════════════════════════╝" << std::endl;

  std::vector<ScenarioData> allScenarios;

  // Lancement de tes tests
  //allScenarios.push_back(runScenario1());
  //allScenarios.push_back(runScenario2());
  //allScenarios.push_back(runScenario3());
  //allScenarios.push_back(runScenario4());
 // allScenarios.push_back(runScenario5());
  //allScenarios.push_back(runScenario6());
 // allScenarios.push_back(runScenario7());
  allScenarios.push_back(runScenario8());

  if (allScenarios.empty()) {
    std::cout << "Aucun scénario implémenté." << std::endl;
    return 1;
  }

  // Un seul appel ultra-propre à la classe de sauvegarde
  VVArchive::generateArchive(allScenarios);

  return 0;
}
