#include "Drone.hpp"

Drone::Drone()
    : altitude(0.0f), enVol(false)
{
}

void Drone::decoller()
{
    enVol = true;
}

void Drone::atterrir()
{
    enVol = false;
}

void Drone::mettreAJour(float deltaTemps)
{
    const float vitesseVerticale = 45.0f;

    if (enVol && altitude < 100.0f)
    {
        altitude += vitesseVerticale * deltaTemps;

        if (altitude > 100.0f)
        {
            altitude = 100.0f;
        }
    }
    else if (!enVol && altitude > 0.0f)
    {
        altitude -= vitesseVerticale * deltaTemps;

        if (altitude < 0.0f)
        {
            altitude = 0.0f;
        }
    }
}

float Drone::getAltitude() const
{
    return altitude;
}

bool Drone::estEnVol() const
{
    return enVol;
}
