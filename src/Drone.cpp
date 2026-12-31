// =============================================================================
//  Drone.cpp - Etats, energie et mouvements progressifs du drone.
// =============================================================================
#include "Drone.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <utility>

namespace
{
// Plus petit ecart signe (en degres, entre -180 et 180) pour passer de "de" a "vers".
float ecartAngle(float de, float vers)
{
    return std::fmod(vers - de + 540.0f, 360.0f) - 180.0f;
}

float normaliserAngle(float angle)
{
    angle = std::fmod(angle, 360.0f);
    return angle < 0.0f ? angle + 360.0f : angle;
}

bool estEtatDeVol(EtatDrone etat)
{
    return etat == EtatDrone::EnVol || etat == EtatDrone::EnMission
           || etat == EtatDrone::Retour;
}
} // namespace

Drone::Drone(std::string n, std::string id, std::string m, Case depart)
    : nom(std::move(n)), identifiant(std::move(id)), modele(std::move(m)),
      positionX(depart.x), positionY(depart.y),
      positionAffichee{static_cast<float>(depart.x), static_cast<float>(depart.y)}
{
}

// -----------------------------------------------------------------------------
// TD1 : informations et commandes de base
// -----------------------------------------------------------------------------
void Drone::afficherInformations() const
{
    std::cout << "--- INFORMATIONS DU DRONE ---\n"
              << "Nom         : " << nom << '\n'
              << "Identifiant : " << identifiant << '\n'
              << "Modele      : " << modele << '\n'
              << "Position    : (" << positionX << ", " << positionY << ")\n"
              << "Altitude    : " << static_cast<int>(std::round(altitude)) << " m\n"
              << "Batterie    : " << static_cast<int>(std::round(batterie)) << " %\n"
              << "Etat        : " << getNomEtat() << '\n';
}

bool Drone::demarrer()
{
    if (etat != EtatDrone::Eteint)
        return false;
    etat = EtatDrone::Repos;
    return true;
}

bool Drone::arreter()
{
    if (etat == EtatDrone::Repos)
    {
        etat = EtatDrone::Eteint;
        return true;
    }
    if (etat == EtatDrone::Preparation)   // annulation de la preparation
    {
        etat = EtatDrone::Repos;
        return true;
    }
    return false;
}

bool Drone::preparer()
{
    if (etat != EtatDrone::Repos || batterie < BATTERIE_MIN_DECOLLAGE)
        return false;
    batterie = std::max(0.0f, batterie - COUT_PREPARATION);
    etat = EtatDrone::Preparation;
    return true;
}

bool Drone::decoller()
{
    // Pas de decollage en defaut (question 3 du TD2) : seul PREPARATION est accepte.
    if (etat != EtatDrone::Preparation || batterie < BATTERIE_MIN_DECOLLAGE)
        return false;
    etat = EtatDrone::EnVol;
    altitudeCible = ALTITUDE_SECURITE;     // la montee se fait dans mettreAJour
    atterrissageSurBase = false;
    return true;
}

bool Drone::atterrir()
{
    if (etat != EtatDrone::EnVol || estEnDeplacement())
        return false;
    etat = EtatDrone::Atterrissage;
    altitudeCible = 0.0f;                  // la descente se fait dans mettreAJour
    atterrissageSurBase = false;
    return true;
}

bool Drone::recharger()
{
    if (etat != EtatDrone::Repos || batterie >= 100.0f)
        return false;
    etat = EtatDrone::Recharge;
    return true;
}

// -----------------------------------------------------------------------------
// TD2 : mission, retour, defaut
// -----------------------------------------------------------------------------
bool Drone::commencerMission()
{
    if (etat != EtatDrone::EnVol || !estStabilise() || estEnDeplacement())
        return false;
    etat = EtatDrone::EnMission;
    return true;
}

bool Drone::commencerRetour(const std::vector<Case>& cheminBase)
{
    if (etat != EtatDrone::EnVol && etat != EtatDrone::EnMission)
        return false;
    // Le segment en cours se termine, puis le drone suit le chemin case par case.
    chemin.assign(cheminBase.begin(), cheminBase.end());
    etat = EtatDrone::Retour;
    atterrissageSurBase = true;
    return true;
}

bool Drone::ajouterEtape(Case destination)
{
    if (etat != EtatDrone::EnVol)
        return false;
    chemin.push_back(destination);
    return true;
}

bool Drone::definirChemin(const std::vector<Case>& nouveauChemin)
{
    // En mission (trajet vers une zone) ou en retour (detour autour d'un autre drone).
    if (etat != EtatDrone::EnMission && etat != EtatDrone::Retour)
        return false;
    chemin.assign(nouveauChemin.begin(), nouveauChemin.end());
    return true;
}

void Drone::viderChemin()
{
    chemin.clear();   // le segment en cours, lui, se termine normalement
}

// -----------------------------------------------------------------------------
// Plusieurs drones : cases occupees et cases bloquees (evitement des collisions)
// -----------------------------------------------------------------------------
std::vector<Case> Drone::getCasesOccupees() const
{
    // Pendant un segment, le drone occupe encore sa case de depart ET deja sa
    // case d'arrivee (reservee).
    std::vector<Case> cases{getCase()};
    if (enSegment)
        cases.push_back(caseDepart);
    return cases;
}

void Drone::definirCasesBloquees(std::vector<Case> cases)
{
    casesBloquees = std::move(cases);
}

bool Drone::estBloquee(Case c) const
{
    return std::find(casesBloquees.begin(), casesBloquees.end(), c) != casesBloquees.end();
}

bool Drone::estEnAttente() const
{
    // Un trajet est prevu mais la case suivante est occupee par un autre drone.
    return !enSegment && !chemin.empty() && estEtatDeVol(etat) && estBloquee(chemin.front());
}

bool Drone::simulerDefaut()
{
    if (etat == EtatDrone::Eteint || etat == EtatDrone::Defaut)
        return false;
    declencherDefaut();
    return true;
}

void Drone::declencherDefaut()
{
    // Le trajet est abandonne ; le segment en cours se termine en freinant,
    // pendant que le drone descend. Cette descente ne depend pas de la
    // batterie : elle reste possible a 0 %.
    etat = EtatDrone::Defaut;
    chemin.clear();
    altitudeCible = 0.0f;
    descenteUrgence = altitude > 0.0f;
}

bool Drone::reinitialiserDefaut(Case base)
{
    // Recuperation LOGICIELLE : le drone est replace sur la base et eteint.
    // Elle n'est possible qu'une fois le drone posé.
    if (etat != EtatDrone::Defaut || altitude > 0.0f || enSegment)
        return false;

    etat = EtatDrone::Eteint;
    positionX = base.x;
    positionY = base.y;
    positionAffichee = {static_cast<float>(base.x), static_cast<float>(base.y)};
    cap = capCible = 0.0f;
    vitesse = 0.0f;
    vitesseVerticale = 0.0f;
    progression = 0.0f;
    descenteUrgence = false;
    return true;
}

bool Drone::estStabilise() const
{
    // Altitude de securite atteinte ET montee terminee.
    return estEtatDeVol(etat) && altitude >= ALTITUDE_SECURITE - 0.05f
           && vitesseVerticale == 0.0f;
}

// -----------------------------------------------------------------------------
// Simulation physique
// -----------------------------------------------------------------------------
void Drone::mettreAJour(float deltaTemps)
{
    if (deltaTemps <= 0.0f)
        return;

    mettreAJourAltitude(deltaTemps);
    mettreAJourTranslation(deltaTemps);
    mettreAJourRotation(deltaTemps);
    mettreAJourEnergie(deltaTemps);
    mettreAJourTemperature(deltaTemps);
    mettreAJourTransitions();
}

void Drone::mettreAJourAltitude(float dt)
{
    const float ecart = altitudeCible - altitude;
    if (std::fabs(ecart) < 0.01f)
    {
        altitude = altitudeCible;
        vitesseVerticale = 0.0f;
        return;
    }

    const float sens = ecart > 0.0f ? 1.0f : -1.0f;
    const float vitesseMax = descenteUrgence ? VITESSE_DESCENTE_URGENCE
                                             : VITESSE_VERTICALE_MAX;
    // Vitesse permettant encore de s'arreter pile a l'altitude visee.
    const float vitesseFreinage = std::sqrt(2.0f * ACCELERATION_VERTICALE * std::fabs(ecart));

    float module = std::fabs(vitesseVerticale) * (vitesseVerticale * sens >= 0.0f ? 1.0f : 0.0f);
    module = std::min({module + ACCELERATION_VERTICALE * dt, vitesseMax, vitesseFreinage});
    module = std::max(module, 0.3f);

    vitesseVerticale = sens * module;
    altitude += vitesseVerticale * dt;

    if ((sens > 0.0f && altitude >= altitudeCible) || (sens < 0.0f && altitude <= altitudeCible))
    {
        altitude = altitudeCible;
        vitesseVerticale = 0.0f;
    }
}

bool Drone::peutCommencerSegment() const
{
    return estEtatDeVol(etat) && altitude >= ALTITUDE_SECURITE - 0.5f
           && !estBloquee(chemin.front());
}

void Drone::commencerSegment(float progressionInitiale)
{
    caseDepart = {positionX, positionY};
    caseArrivee = chemin.front();
    chemin.pop_front();

    // La position logique devient tout de suite la destination (case reservee).
    positionX = caseArrivee.x;
    positionY = caseArrivee.y;

    progression = progressionInitiale;
    enSegment = true;
    capCible = capVers(caseArrivee.x - caseDepart.x, caseArrivee.y - caseDepart.y);
}

// Distance (en cases) jusqu'au prochain changement de direction ou a la fin
// du trajet. continueApres = true s'il y a un virage ensuite.
float Drone::distanceAvantVirage(bool& continueApres) const
{
    const int dx = caseArrivee.x - caseDepart.x;
    const int dy = caseArrivee.y - caseDepart.y;

    float distanceRestante = 1.0f - progression;
    Case precedente = caseArrivee;
    continueApres = false;

    for (const Case& c : chemin)
    {
        // Case occupee par un autre drone : il faudra s'arreter avant.
        if (estBloquee(c))
            break;
        if (c.x - precedente.x == dx && c.y - precedente.y == dy)
        {
            distanceRestante += 1.0f;
            precedente = c;
        }
        else
        {
            continueApres = true;
            break;
        }
    }
    return distanceRestante;
}

void Drone::mettreAJourTranslation(float dt)
{
    if (!enSegment && !chemin.empty() && peutCommencerSegment())
        commencerSegment(0.0f);

    if (!enSegment)
    {
        vitesse = 0.0f;
        return;
    }

    // Au depart d'un arret, le drone pivote d'abord vers sa direction.
    if (vitesse < 0.05f && std::fabs(ecartAngle(cap, capCible)) > 15.0f)
        return;

    bool virageEnsuite = false;
    const float distance = distanceAvantVirage(virageEnsuite);
    const float vitesseFin = virageEnsuite ? VITESSE_VIRAGE : 0.0f;
    const float vitesseFreinage = std::sqrt(vitesseFin * vitesseFin + 2.0f * DECELERATION * distance);

    vitesse = std::min({vitesse + ACCELERATION * dt, VITESSE_MAX, vitesseFreinage});
    vitesse = std::max(vitesse, VITESSE_MIN);
    progression += vitesse * dt;

    if (progression >= 1.0f)
    {
        const float surplus = progression - 1.0f;
        enSegment = false;
        positionAffichee = {static_cast<float>(caseArrivee.x), static_cast<float>(caseArrivee.y)};

        if (!chemin.empty() && peutCommencerSegment())
        {
            commencerSegment(surplus);   // on enchaine sans s'arreter
        }
        else
        {
            progression = 0.0f;
            vitesse = 0.0f;
            return;
        }
    }

    positionAffichee.x = caseDepart.x + (caseArrivee.x - caseDepart.x) * progression;
    positionAffichee.y = caseDepart.y + (caseArrivee.y - caseDepart.y) * progression;
}

void Drone::mettreAJourRotation(float dt)
{
    const float ecart = ecartAngle(cap, capCible);
    const float pas = VITESSE_ROTATION * dt;
    if (std::fabs(ecart) <= pas)
        cap = capCible;
    else
        cap = normaliserAngle(cap + (ecart > 0.0f ? pas : -pas));
}

void Drone::mettreAJourEnergie(float dt)
{
    switch (etat)
    {
    case EtatDrone::EnVol:
    case EtatDrone::EnMission:
    case EtatDrone::Retour:
    case EtatDrone::Atterrissage:
    {
        float consommation = CONSO_STATIONNAIRE + CONSO_DEPLACEMENT * (vitesse / VITESSE_MAX);
        if (vitesseVerticale > 0.0f)
            consommation += CONSO_MONTEE * (vitesseVerticale / VITESSE_VERTICALE_MAX);
        batterie = std::max(0.0f, batterie - consommation * dt);   // jamais negative
        break;
    }
    case EtatDrone::Recharge:
        batterie = std::min(100.0f, batterie + VITESSE_RECHARGE * dt);
        break;
    default:
        break;
    }
}

// Temperature des moteurs (TD5) : elle tend progressivement vers une valeur
// qui depend de l'effort demande (vol, vitesse, montee), puis redescend vers
// la temperature ambiante quand les moteurs s'arretent.
void Drone::mettreAJourTemperature(float dt)
{
    float cible = TEMPERATURE_AMBIANTE;
    if (altitude > 0.0f)
    {
        cible += ECHAUFFEMENT_VOL + ECHAUFFEMENT_VITESSE * (vitesse / VITESSE_MAX);
        if (vitesseVerticale > 0.0f)
            cible += ECHAUFFEMENT_MONTEE * (vitesseVerticale / VITESSE_VERTICALE_MAX);
    }
    else if (etat == EtatDrone::Preparation)
    {
        cible += ECHAUFFEMENT_RALENTI;   // moteurs armes au ralenti
    }
    const float facteur = std::min(1.0f, dt / CONSTANTE_THERMIQUE);
    temperatureMoteurs += (cible - temperatureMoteurs) * facteur;
}

void Drone::mettreAJourTransitions()
{
    // Reflexe de securite : batterie vide en l'air -> defaut et descente d'urgence.
    if (batterie <= 0.0f && altitude > 0.0f && etat != EtatDrone::Defaut)
    {
        declencherDefaut();
        return;
    }

    switch (etat)
    {
    case EtatDrone::Retour:
        // Arrive sur la base (trajet termine) : atterrissage automatique.
        if (!estEnDeplacement() && altitude >= ALTITUDE_SECURITE - 0.5f)
        {
            etat = EtatDrone::Atterrissage;
            altitudeCible = 0.0f;
        }
        break;

    case EtatDrone::Atterrissage:
        if (altitude <= 0.0f)
        {
            altitude = 0.0f;
            vitesseVerticale = 0.0f;
            // RETOUR -> ATTERRISSAGE -> RECHARGE (enchainement du sujet).
            etat = (atterrissageSurBase && batterie < 100.0f) ? EtatDrone::Recharge
                                                              : EtatDrone::Repos;
            atterrissageSurBase = false;
        }
        break;

    case EtatDrone::Recharge:
        if (batterie >= 100.0f)
            etat = EtatDrone::Repos;
        break;

    case EtatDrone::Defaut:
        if (altitude <= 0.0f)
            descenteUrgence = false;
        break;

    default:
        break;
    }
}

std::string Drone::nomEtat(EtatDrone etat)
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
