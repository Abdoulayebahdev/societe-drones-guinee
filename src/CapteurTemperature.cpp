// =============================================================================
//  CapteurTemperature.cpp - Mesure (bruitee) de la temperature des moteurs.
// =============================================================================
#include "CapteurTemperature.hpp"

CapteurTemperature::CapteurTemperature(const Drone& droneSurveille, unsigned graine)
    : drone(droneSurveille), generateur(graine), bruit(0.0, BRUIT)
{
}

double CapteurTemperature::mesurer()
{
    return static_cast<double>(drone.getTemperatureMoteurs()) + bruit(generateur);
}
