#include "Drone.hpp"
 
#include <algorithm>
 
Drone::Drone()
    : etat(EtatDrone::Eteint), batterie(100.0f), altitude(0.0f)
{
}
 
void Drone::consommerEnergie(float quantite)
{
    batterie = std::max(0.0f, batterie - quantite);
    if (batterie <= 0.0f)
        etat = EtatDrone::Defaut;
}
 
bool Drone::demarrer()
{
    if (etat != EtatDrone::Eteint)
        return false;
    etat = EtatDrone::Repos;
    return true;
}
 
bool Drone::preparer()
{
    if (etat != EtatDrone::Repos || batterie < 10.0f)
        return false;
    consommerEnergie(2.0f);
    if (etat == EtatDrone::Defaut)
        return false;
    etat = EtatDrone::Preparation;
    return true;
}
 
bool Drone::decoller()
{
    if (etat != EtatDrone::Preparation || batterie < 15.0f)
        return false;
    consommerEnergie(5.0f);
    if (etat == EtatDrone::Defaut)
        return false;
    altitude = 10.0f;
    etat = EtatDrone::EnVol;
    return true;
}
 
bool Drone::commencerMission()
{
    if (etat != EtatDrone::EnVol || batterie <= SEUIL_BATTERIE_FAIBLE)
        return false;
    etat = EtatDrone::EnMission;
    return true;
}
 
bool Drone::commencerRetour()
{
    if (etat != EtatDrone::EnMission && etat != EtatDrone::EnVol)
        return false;
    etat = EtatDrone::Retour;
    return true;
}
 
bool Drone::atterrir()
{
    if (etat != EtatDrone::Retour && etat != EtatDrone::EnVol)
        return false;
    consommerEnergie(2.0f);
    if (etat == EtatDrone::Defaut)
        return false;
    etat = EtatDrone::Atterrissage;
    altitude = 0.0f;
    etat = EtatDrone::Repos;
    return true;
}
 
bool Drone::commencerRecharge()
{
    if (etat != EtatDrone::Repos || batterie >= 100.0f)
        return false;
    etat = EtatDrone::Recharge;
    return true;
}
 
bool Drone::simulerDefaut()
{
    if (etat != EtatDrone::Repos || altitude > 0.0f)
        return false;
    etat = EtatDrone::Defaut;
    return true;
}
 
bool Drone::reinitialiserDefaut()
{
    if (etat != EtatDrone::Defaut || altitude > 0.0f)
        return false;
    etat = EtatDrone::Eteint;
    return true;
}
 
void Drone::mettreAJour(float deltaTemps)
{
    if (deltaTemps <= 0.0f)
        return;
 
    switch (etat)
    {
    case EtatDrone::EnVol:
        consommerEnergie(1.0f * deltaTemps);
        altitude = std::min(100.0f, altitude + 20.0f * deltaTemps);
        break;
 
    case EtatDrone::EnMission:
        consommerEnergie(3.0f * deltaTemps);
        altitude = std::min(100.0f, altitude + 5.0f * deltaTemps);
        if (batterie <= SEUIL_BATTERIE_FAIBLE && etat != EtatDrone::Defaut)
            etat = EtatDrone::Retour;
        break;
 
    case EtatDrone::Retour:
        consommerEnergie(2.0f * deltaTemps);
        if (etat == EtatDrone::Defaut)
            break;
        altitude = std::max(0.0f, altitude - 20.0f * deltaTemps);
        if (altitude <= 0.0f)
            etat = EtatDrone::Repos;
        break;
 
    case EtatDrone::Recharge:
        batterie = std::min(100.0f, batterie + 15.0f * deltaTemps);
        if (batterie >= 100.0f)
            etat = EtatDrone::Repos;
        break;
 
    default:
        break;
    }
}
 
EtatDrone Drone::getEtat() const
{
    return etat;
}
 
float Drone::getBatterie() const
{
    return batterie;
}
 
float Drone::getAltitude() const
{
    return altitude;
}
 
std::string Drone::getNomEtat() const
{
    switch (etat)
    {
    case EtatDrone::Eteint:       return "ETEINT";
    case EtatDrone::Repos:        return "AU REPOS";
    case EtatDrone::Preparation:  return "EN PREPARATION";
    case EtatDrone::EnVol:        return "EN VOL";
    case EtatDrone::EnMission:    return "EN MISSION";
    case EtatDrone::Retour:       return "EN RETOUR";
    case EtatDrone::Atterrissage: return "ATTERRISSAGE";
    case EtatDrone::Recharge:     return "EN RECHARGE";
    case EtatDrone::Defaut:       return "EN DEFAUT";
    }
    return "ETAT INCONNU";
}
