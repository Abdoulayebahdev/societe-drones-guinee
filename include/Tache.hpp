#pragma once
// =============================================================================
//  Tache.hpp - Taches a repartir entre les agents (TD7, exercice 3).
//
//  Trois types de taches, un par specialite de l'equipe :
//    - Observation   : observer une zone agricole (A)        -> Alpha ;
//    - Cartographie  : relever un point de la parcelle       -> Beta ;
//    - Verification  : verifier une zone difficile d'acces   -> Gamma.
//  Delta ne prend pas de tache : il coordonne.
//
//  Surveillance continue : une tache realisee redevient "a faire"
//  apres un delai (Simulation::DELAI_REOBSERVATION).
// =============================================================================
#include <string>

#include "Types.hpp"

enum class TypeTache
{
    Observation,
    Cartographie,
    Verification
};

struct Tache
{
    int identifiant = 0;
    TypeTache type = TypeTache::Observation;
    Case zone;
    float derniereRealisation = -1.0f;   // -1 : jamais realisee
    std::string agentAttribue;           // identifiant du drone, vide si libre
    std::string mission;                 // TD9 : mission enregistree ("M012"), vide si libre
};

// Trace d'une tache accomplie (historique, rapports).
struct Realisation
{
    int tache = 0;
    TypeTache type = TypeTache::Observation;
    Case zone;
    std::string identifiantDrone;
    float instant = 0.0f;
};

std::string nomTache(TypeTache type);          // "observation", "cartographie", ...
float dureeTache(TypeTache type);              // s de vol stationnaire sur place
std::string decrireTache(const Tache& tache);  // "observation zone (5, 4)"
