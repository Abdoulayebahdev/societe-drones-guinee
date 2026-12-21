#pragma once
 
#include <string>
 
enum class EtatDrone
{
    Eteint,
    Repos,
    Preparation,
    EnVol,
    EnMission,
    Retour,
    Atterrissage,
    Recharge,
    Defaut
};
 
class Drone
{
private:
    EtatDrone etat;
    float batterie;
    float altitude;
 
    static constexpr float SEUIL_BATTERIE_FAIBLE = 25.0f;
    void consommerEnergie(float quantite);
 
public:
    Drone();
 
    bool demarrer();
    bool preparer();
    bool decoller();
    bool commencerMission();
    bool commencerRetour();
    bool atterrir();
    bool commencerRecharge();
    bool simulerDefaut();
    bool reinitialiserDefaut();
 
    void mettreAJour(float deltaTemps);
 
    EtatDrone getEtat() const;
    float getBatterie() const;
    float getAltitude() const;
    std::string getNomEtat() const;
};
