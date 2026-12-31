#pragma once
// =============================================================================
//  Simulation.hpp - Coordonne le drone et la carte (TD2, TD3, TD8 niveau 1).
//
//  - verifie les commandes qui dependent de la carte (limites, obstacles,
//    zones interdites, base) ;
//  - calcule les chemins (BFS) : deplacements, mission, retour a la base ;
//  - decide (regles simples) : batterie faible -> retour anticipe ;
//  - tient un journal des evenements.
//  Aucune dependance a SFML : testable en console.
// =============================================================================
#include <deque>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "Carte.hpp"
#include "Drone.hpp"

// Observation simulee d'une zone agricole (TD3, exercice 3).
struct Observation
{
    Case zone;
    bool anomalie = false;
    float instant = 0.0f;
};

class Simulation
{
public:
    static constexpr float DUREE_OBSERVATION = 1.2f;   // s de vol stationnaire
    static constexpr float MARGE_RETOUR = 5.0f;        // % de securite
    static constexpr std::size_t TAILLE_JOURNAL = 6;

    explicit Simulation(unsigned graine = 2026);

    void mettreAJour(float deltaTemps);

    // --- Commandes de l'operateur (renvoient false si refusees) -------------
    bool demarrer();
    bool arreter();
    bool preparer();
    bool decoller();
    bool atterrir();
    bool deplacer(Direction direction, bool journaliserRefus = true);
    bool lancerMission();
    bool demanderRetour();
    bool recharger();
    bool simulerDefaut();
    bool recupererDrone();   // recuperation logicielle (touche T)

    // --- Consultation -------------------------------------------------------
    const Drone& getDrone() const { return drone; }
    const Carte& getCarte() const { return carte; }
    const std::deque<std::string>& getJournal() const { return journal; }
    const std::vector<Observation>& getObservations() const { return observations; }
    bool estObservee(Case zone) const;
    std::optional<Case> getZoneCible() const { return zoneCible; }
    float getProgressionObservation() const;   // 0..1, ou -1 hors observation
    float getBesoinRetour() const;             // % necessaire pour rentrer
    int getNombreZones() const;
    float getTemps() const { return temps; }
    float getInstantRecuperation() const { return instantRecuperation; }

private:
    float coutTrajet(int nombreCases) const;
    float besoinRetourDepuis(Case depart) const;
    bool trouverZoneSuivante(Case& zone, std::vector<Case>& chemin, bool& resteDesZones) const;
    void gererMission(float deltaTemps);
    void verifierBatterie();
    void lancerRetour(const std::string& raison);
    void journaliser(const std::string& message);
    void refuser(const std::string& message);

    Carte carte;
    Drone drone;
    std::deque<std::string> journal;
    std::vector<Observation> observations;
    std::optional<Case> zoneCible;
    float minuterieObservation = -1.0f;
    std::mt19937 generateur;
    float temps = 0.0f;
    float instantRecuperation = -100.0f;
    EtatDrone etatPrecedent = EtatDrone::Eteint;
};
