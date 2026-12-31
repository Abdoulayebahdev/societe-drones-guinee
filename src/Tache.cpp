// =============================================================================
//  Tache.cpp - Nom, duree et description des taches.
// =============================================================================
#include "Tache.hpp"

std::string nomTache(TypeTache type)
{
    switch (type)
    {
    case TypeTache::Observation:  return "observation";
    case TypeTache::Cartographie: return "cartographie";
    case TypeTache::Verification: return "verification";
    }
    return "?";
}

float dureeTache(TypeTache type)
{
    switch (type)
    {
    case TypeTache::Observation:  return 4.0f;
    case TypeTache::Cartographie: return 3.0f;
    case TypeTache::Verification: return 5.0f;
    }
    return 4.0f;
}

std::string decrireTache(const Tache& tache)
{
    const char* lieu = tache.type == TypeTache::Observation    ? " zone ("
                       : tache.type == TypeTache::Cartographie ? " point ("
                                                               : " zone difficile (";
    return nomTache(tache.type) + lieu + std::to_string(tache.zone.x) + ", "
           + std::to_string(tache.zone.y) + ")";
}
