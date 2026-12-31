// =============================================================================
//  CapteurBatterie.cpp - Mesure du niveau de batterie.
// =============================================================================
#include "CapteurBatterie.hpp"

CapteurBatterie::CapteurBatterie(const Drone& droneSurveille)
    : drone(droneSurveille)
{
}

double CapteurBatterie::mesurer()
{
    return static_cast<double>(drone.getBatterie());
}
