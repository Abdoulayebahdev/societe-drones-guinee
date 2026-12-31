// =============================================================================
//  Simulation.cpp - Regles liees a la carte, mission agricole, decisions.
// =============================================================================
#include "Simulation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace
{
std::string texteCase(Case c)
{
    return "(" + std::to_string(c.x) + ", " + std::to_string(c.y) + ")";
}
} // namespace

Simulation::Simulation(unsigned graine)
    : carte(),
      drone("Alpha", "D001", "AgriScan X4", carte.getBase()),
      generateur(graine),
      etatPrecedent(drone.getEtat())
{
    journaliser("Drone Alpha (D001) pose sur la base. Appuyez sur D pour demarrer.");
}

// -----------------------------------------------------------------------------
// Boucle de simulation
// -----------------------------------------------------------------------------
void Simulation::mettreAJour(float deltaTemps)
{
    if (deltaTemps <= 0.0f)
        return;
    temps += deltaTemps;

    drone.mettreAJour(deltaTemps);

    if (drone.getEtat() == EtatDrone::EnMission)
        gererMission(deltaTemps);

    verifierBatterie();

    // Chaque changement d'etat est inscrit au journal (transitions visibles).
    const EtatDrone etat = drone.getEtat();
    if (etat != etatPrecedent)
    {
        if (etat == EtatDrone::Defaut && drone.getBatterie() <= 0.0f)
            journaliser("Batterie vide : descente d'urgence automatique.");
        journaliser("Etat : " + Drone::nomEtat(etatPrecedent) + " -> "
                    + Drone::nomEtat(etat));
        etatPrecedent = etat;
    }
}

// -----------------------------------------------------------------------------
// Energie et decisions (TD2 exercice 3, TD8 niveau 1)
// -----------------------------------------------------------------------------
float Simulation::coutTrajet(int nombreCases) const
{
    const float duree = static_cast<float>(nombreCases) / Drone::VITESSE_MAX;
    return duree * (Drone::CONSO_STATIONNAIRE + Drone::CONSO_DEPLACEMENT);
}

float Simulation::besoinRetourDepuis(Case depart) const
{
    const int distance = carte.distance(depart, carte.getBase());
    if (distance < 0)
        return 100.0f;
    // Descente depuis l'altitude de securite (vitesse moyenne prudente).
    const float coutAtterrissage = Drone::ALTITUDE_SECURITE
                                   / (Drone::VITESSE_VERTICALE_MAX * 0.6f)
                                   * Drone::CONSO_STATIONNAIRE;
    return coutTrajet(distance) + coutAtterrissage + MARGE_RETOUR;
}

float Simulation::getBesoinRetour() const
{
    return besoinRetourDepuis(drone.getCase());
}

void Simulation::verifierBatterie()
{
    const EtatDrone etat = drone.getEtat();
    if (etat != EtatDrone::EnMission && !(etat == EtatDrone::EnVol && drone.estStabilise()))
        return;

    const float batterie = drone.getBatterie();
    if (batterie <= getBesoinRetour() || batterie <= Drone::SEUIL_BATTERIE_FAIBLE)
    {
        char message[96];
        std::snprintf(message, sizeof(message),
                      "Batterie faible (%d %%) : retour anticipe vers la base.",
                      static_cast<int>(std::round(batterie)));
        lancerRetour(message);
    }
}

void Simulation::lancerRetour(const std::string& raison)
{
    const auto chemin = carte.cheminBFS(drone.getCase(), carte.getBase());
    const std::vector<Case> trajet = chemin ? *chemin : std::vector<Case>{};
    if (drone.commencerRetour(trajet))
    {
        zoneCible.reset();
        minuterieObservation = -1.0f;
        journaliser(raison + " (" + std::to_string(trajet.size()) + " cases)");
    }
}

// -----------------------------------------------------------------------------
// Mission agricole (TD3 exercice 3)
// -----------------------------------------------------------------------------
bool Simulation::trouverZoneSuivante(Case& zone, std::vector<Case>& chemin,
                                     bool& resteDesZones) const
{
    resteDesZones = false;
    int meilleureDistance = -1;

    for (const Case& candidate : carte.getZonesAgricoles())
    {
        if (estObservee(candidate))
            continue;
        const auto trajet = carte.cheminBFS(drone.getCase(), candidate);
        if (!trajet)
            continue;
        resteDesZones = true;

        // Aller + observation + retour doivent tenir dans la batterie restante.
        const float besoin = coutTrajet(static_cast<int>(trajet->size()))
                             + DUREE_OBSERVATION * Drone::CONSO_STATIONNAIRE
                             + besoinRetourDepuis(candidate);
        if (besoin > drone.getBatterie())
            continue;

        const int distance = static_cast<int>(trajet->size());
        if (meilleureDistance < 0 || distance < meilleureDistance)
        {
            meilleureDistance = distance;
            zone = candidate;
            chemin = *trajet;
        }
    }
    return meilleureDistance >= 0;
}

void Simulation::gererMission(float deltaTemps)
{
    if (drone.estEnDeplacement())
        return;

    // Arrive sur la zone visee : vol stationnaire et observation simulee.
    if (zoneCible && drone.getCase() == *zoneCible)
    {
        if (minuterieObservation < 0.0f)
        {
            minuterieObservation = 0.0f;
            journaliser("Observation de la zone " + texteCase(*zoneCible) + "...");
        }
        minuterieObservation += deltaTemps;
        if (minuterieObservation < DUREE_OBSERVATION)
            return;

        std::uniform_int_distribution<int> tirage(0, 99);
        const bool anomalie = tirage(generateur) < 25;
        observations.push_back({*zoneCible, anomalie, temps});
        journaliser("Zone " + texteCase(*zoneCible)
                    + (anomalie ? " : ANOMALIE visuelle detectee." : " : culture saine."));
        zoneCible.reset();
        minuterieObservation = -1.0f;
    }

    // Choix de la zone suivante.
    Case zone;
    std::vector<Case> chemin;
    bool resteDesZones = false;
    if (trouverZoneSuivante(zone, chemin, resteDesZones))
    {
        zoneCible = zone;
        drone.definirChemin(chemin);
        journaliser("Cap sur la zone agricole " + texteCase(zone) + ".");
    }
    else if (resteDesZones)
    {
        lancerRetour("Batterie insuffisante pour la zone suivante : retour anticipe");
    }
    else
    {
        lancerRetour("Mission terminee : " + std::to_string(observations.size())
                     + " zones observees. Retour a la base");
    }
}

bool Simulation::estObservee(Case zone) const
{
    return std::any_of(observations.begin(), observations.end(),
                       [zone](const Observation& o) { return o.zone == zone; });
}

float Simulation::getProgressionObservation() const
{
    if (minuterieObservation < 0.0f)
        return -1.0f;
    return std::min(1.0f, minuterieObservation / DUREE_OBSERVATION);
}

int Simulation::getNombreZones() const
{
    return static_cast<int>(carte.getZonesAgricoles().size());
}

// -----------------------------------------------------------------------------
// Commandes de l'operateur
// -----------------------------------------------------------------------------
bool Simulation::demarrer()
{
    if (drone.demarrer())
        return true;
    refuser("demarrage possible uniquement quand le drone est eteint.");
    return false;
}

bool Simulation::arreter()
{
    if (drone.arreter())
        return true;
    refuser("arret possible au repos (ou annulation pendant la preparation).");
    return false;
}

bool Simulation::preparer()
{
    if (drone.getEtat() == EtatDrone::Repos
        && drone.getBatterie() < Drone::BATTERIE_MIN_DECOLLAGE)
    {
        refuser("batterie insuffisante pour preparer un vol (recharger avec C).");
        return false;
    }
    if (drone.preparer())
        return true;
    refuser("preparation possible uniquement au repos.");
    return false;
}

bool Simulation::decoller()
{
    if (drone.getEtat() != EtatDrone::Preparation)
    {
        refuser(drone.getEtat() == EtatDrone::Defaut
                    ? "decollage interdit : drone en defaut."
                    : "decollage possible apres la preparation (P).");
        return false;
    }
    const float besoin = std::max(Drone::BATTERIE_MIN_DECOLLAGE, getBesoinRetour());
    if (drone.getBatterie() < besoin)
    {
        refuser("batterie insuffisante pour voler puis rentrer a la base.");
        return false;
    }
    return drone.decoller();
}

bool Simulation::atterrir()
{
    if (drone.getEtat() != EtatDrone::EnVol)
    {
        refuser("atterrissage manuel possible en vol libre (R pendant une mission).");
        return false;
    }
    if (drone.estEnDeplacement())
    {
        refuser("attendre la fin du deplacement avant d'atterrir.");
        return false;
    }
    if (!carte.peutAtterrir(drone.getCase()))
    {
        refuser("atterrissage impossible sur cette case.");
        return false;
    }
    return drone.atterrir();
}

bool Simulation::deplacer(Direction direction, bool journaliserRefus)
{
    auto refus = [&](const std::string& message) {
        if (journaliserRefus)
            refuser(message);
        return false;
    };

    if (drone.getEtat() != EtatDrone::EnVol)
        return refus("deplacement manuel possible uniquement en vol libre.");
    if (!drone.estStabilise())
        return refus("montee en cours, patienter jusqu'a 30 m.");
    if (!drone.getChemin().empty())
        return false;   // une etape est deja en attente

    const Case cible = caseVoisine(drone.getCase(), direction);
    if (!carte.estDansLimites(cible))
        return refus("limite de la carte atteinte.");
    if (carte.getType(cible) == TypeCase::Obstacle)
        return refus("obstacle sur la case " + texteCase(cible) + ".");
    if (carte.getType(cible) == TypeCase::Interdite)
        return refus("zone interdite " + texteCase(cible) + ".");

    return drone.ajouterEtape(cible);
}

bool Simulation::lancerMission()
{
    if (drone.getEtat() != EtatDrone::EnVol || !drone.estStabilise()
        || drone.estEnDeplacement())
    {
        refuser("mission possible en vol stabilise, drone immobile.");
        return false;
    }

    if (static_cast<int>(observations.size()) >= getNombreZones())
    {
        observations.clear();
        journaliser("Nouvelle mission : toutes les zones sont a observer.");
    }

    Case zone;
    std::vector<Case> chemin;
    bool resteDesZones = false;
    if (!trouverZoneSuivante(zone, chemin, resteDesZones))
    {
        refuser("batterie insuffisante pour atteindre une zone et revenir.");
        return false;
    }

    drone.commencerMission();
    zoneCible = zone;
    drone.definirChemin(chemin);
    journaliser("Mission agricole lancee. Cap sur la zone " + texteCase(zone) + ".");
    return true;
}

bool Simulation::demanderRetour()
{
    const EtatDrone etat = drone.getEtat();
    if (etat != EtatDrone::EnVol && etat != EtatDrone::EnMission)
    {
        refuser("retour possible en vol ou en mission.");
        return false;
    }
    lancerRetour("Retour a la base demande par l'operateur");
    return true;
}

bool Simulation::recharger()
{
    if (drone.getCase() != carte.getBase())
    {
        refuser("recharge possible uniquement sur la base.");
        return false;
    }
    if (drone.recharger())
        return true;
    refuser(drone.getBatterie() >= 100.0f ? "batterie deja pleine."
                                          : "recharge possible au repos, sur la base.");
    return false;
}

bool Simulation::simulerDefaut()
{
    const bool enVol = drone.getAltitude() > 0.0f;
    if (!drone.simulerDefaut())
    {
        refuser("defaut impossible : drone eteint ou deja en defaut.");
        return false;
    }
    zoneCible.reset();
    minuterieObservation = -1.0f;
    journaliser(enVol ? "DEFAUT simule : descente d'urgence en cours."
                      : "DEFAUT simule au sol.");
    return true;
}

bool Simulation::recupererDrone()
{
    if (drone.getEtat() != EtatDrone::Defaut)
    {
        refuser("la recuperation logicielle concerne un drone en defaut.");
        return false;
    }
    if (!drone.reinitialiserDefaut(carte.getBase()))
    {
        refuser("attendre la fin de la descente d'urgence.");
        return false;
    }
    instantRecuperation = temps;
    journaliser("RECUPERATION LOGICIELLE : drone replace sur la base, eteint.");
    return true;
}

// -----------------------------------------------------------------------------
// Journal
// -----------------------------------------------------------------------------
void Simulation::journaliser(const std::string& message)
{
    const int secondes = static_cast<int>(temps);
    char horodatage[16];
    std::snprintf(horodatage, sizeof(horodatage), "[%02d:%02d] ",
                  secondes / 60, secondes % 60);
    journal.push_back(horodatage + message);
    while (journal.size() > TAILLE_JOURNAL)
        journal.pop_front();
}

void Simulation::refuser(const std::string& message)
{
    journaliser("Refuse : " + message);
}
