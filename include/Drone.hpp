#pragma once

class Drone
{
private:
    float altitude;
    bool enVol;

public:
    Drone();

    void decoller();
    void atterrir();
    void mettreAJour(float deltaTemps);

    float getAltitude() const;
    bool estEnVol() const;
};
