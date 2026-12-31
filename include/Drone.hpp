#pragma once
// =============================================================================
//  Drone.hpp - Modele du drone (TD1 + TD2). Aucune dependance a SFML.
//
//  Le drone possede :
//    - une identite (nom, identifiant, modele) ;
//    - une position LOGIQUE entiere (positionX/positionY, comme dans le TD1),
//      qui designe la case ou il se trouve ou vers laquelle il se dirige ;
//    - une position AFFICHEE continue, qui avance progressivement
//      (acceleration, vitesse de croisiere, freinage) : c'est elle qu'on dessine ;
//    - une altitude qui monte et descend progressivement ;
//    - un cap (orientation) qui tourne progressivement vers la direction suivie ;
//    - une batterie et un etat (machine a 9 etats du TD2).
//
//  Le drone ne connait pas la carte : c'est la Simulation qui lui fournit
//  les chemins a suivre (deplacement manuel, mission, retour a la base).
// =============================================================================
#include <deque>
#include <string>
#include <vector>

#include "Types.hpp"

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
public:
    // --- Parametres de vol --------------------------------------------------
    static constexpr float ALTITUDE_SECURITE      = 30.0f;  // m
    static constexpr float SEUIL_BATTERIE_FAIBLE  = 25.0f;  // %
    static constexpr float BATTERIE_MIN_DECOLLAGE = 15.0f;  // %

    static constexpr float VITESSE_MAX       = 2.0f;    // cases / s (1 case = 10 m)
    static constexpr float ACCELERATION      = 2.5f;    // cases / s^2
    static constexpr float DECELERATION      = 2.5f;    // cases / s^2
    static constexpr float VITESSE_VIRAGE    = 0.8f;    // cases / s dans un virage
    static constexpr float VITESSE_MIN       = 0.2f;    // pour finir un segment
    static constexpr float VITESSE_ROTATION  = 300.0f;  // degres / s

    static constexpr float VITESSE_VERTICALE_MAX = 7.0f;  // m / s
    static constexpr float ACCELERATION_VERTICALE = 5.0f; // m / s^2
    static constexpr float VITESSE_DESCENTE_URGENCE = 4.0f; // m / s

    // --- Consommation d'energie (en % par seconde) --------------------------
    static constexpr float CONSO_STATIONNAIRE = 0.5f;  // maintien en vol
    static constexpr float CONSO_DEPLACEMENT  = 0.6f;  // en plus, a vitesse max
    static constexpr float CONSO_MONTEE       = 0.8f;  // en plus, en montee
    static constexpr float COUT_PREPARATION   = 1.0f;  // % (une seule fois)
    static constexpr float VITESSE_RECHARGE   = 12.0f; // % / s

    // --- Temperature des moteurs (TD5, mesuree par CapteurTemperature) -------
    static constexpr float TEMPERATURE_AMBIANTE = 28.0f; // degres C (Guinee)
    static constexpr float ECHAUFFEMENT_RALENTI = 4.0f;  // moteurs armes au sol
    static constexpr float ECHAUFFEMENT_VOL     = 14.0f; // vol stationnaire
    static constexpr float ECHAUFFEMENT_VITESSE = 10.0f; // en plus, a vitesse max
    static constexpr float ECHAUFFEMENT_MONTEE  = 6.0f;  // en plus, en montee
    static constexpr float CONSTANTE_THERMIQUE  = 20.0f; // s (inertie thermique)

    explicit Drone(std::string nom = "Alpha",
                   std::string identifiant = "D001",
                   std::string modele = "AgriScan X4",
                   Case depart = {0, 0});

    // --- TD1 ----------------------------------------------------------------
    void afficherInformations() const;
    bool demarrer();      // ETEINT -> REPOS
    bool arreter();       // REPOS -> ETEINT, ou PREPARATION -> REPOS (annulation)
    bool preparer();      // REPOS -> PREPARATION
    bool decoller();      // PREPARATION -> EN VOL (montee progressive)
    bool atterrir();      // EN VOL -> ATTERRISSAGE (descente progressive)
    bool recharger();     // REPOS -> RECHARGE

    // --- TD2 ----------------------------------------------------------------
    bool commencerMission();                               // EN VOL -> EN MISSION
    bool commencerRetour(const std::vector<Case>& chemin); // -> RETOUR
    bool ajouterEtape(Case destination);                   // vol manuel
    bool definirChemin(const std::vector<Case>& chemin);   // mission ou detour
    void viderChemin();                                    // abandonne le trajet prevu
    bool simulerDefaut();                                  // -> DEFAUT
    bool reinitialiserDefaut(Case base);                   // recuperation logicielle

    // Fait avancer la simulation physique de dt secondes.
    void mettreAJour(float deltaTemps);

    // --- Plusieurs drones (evitement des collisions) ------------------------
    // Cases occupees par ce drone (case actuelle et, en deplacement, case de depart).
    std::vector<Case> getCasesOccupees() const;
    // Cases ou le drone n'a pas le droit d'entrer (occupees par d'autres drones).
    // Fournies par la Simulation avant chaque mise a jour.
    void definirCasesBloquees(std::vector<Case> cases);
    bool estEnAttente() const;   // trajet prevu mais case suivante occupee

    // --- Accesseurs ---------------------------------------------------------
    const std::string& getNom() const { return nom; }
    const std::string& getIdentifiant() const { return identifiant; }
    const std::string& getModele() const { return modele; }
    EtatDrone getEtat() const { return etat; }
    std::string getNomEtat() const { return nomEtat(etat); }
    static std::string nomEtat(EtatDrone etat);
    float getBatterie() const { return batterie; }
    float getTemperatureMoteurs() const { return temperatureMoteurs; }
    float getAltitude() const { return altitude; }
    float getAltitudeCible() const { return altitudeCible; }
    float getVitesseVerticale() const { return vitesseVerticale; }
    int getPositionX() const { return positionX; }
    int getPositionY() const { return positionY; }
    Case getCase() const { return {positionX, positionY}; }
    Point2 getPositionAffichee() const { return positionAffichee; }
    float getCap() const { return cap; }
    float getVitesse() const { return vitesse; }               // cases / s
    const std::deque<Case>& getChemin() const { return chemin; }
    bool estEnSegment() const { return enSegment; }
    float getProgressionSegment() const { return progression; }

    bool estEnDeplacement() const { return enSegment || !chemin.empty(); }
    bool estStabilise() const;          // en vol, a l'altitude de securite
    bool estEnDescenteUrgence() const { return descenteUrgence; }

private:
    void declencherDefaut();
    bool peutCommencerSegment() const;
    bool estBloquee(Case c) const;
    void commencerSegment(float progressionInitiale);
    float distanceAvantVirage(bool& continueApres) const;

    void mettreAJourAltitude(float deltaTemps);
    void mettreAJourTranslation(float deltaTemps);
    void mettreAJourRotation(float deltaTemps);
    void mettreAJourEnergie(float deltaTemps);
    void mettreAJourTemperature(float deltaTemps);
    void mettreAJourTransitions();

    // Identite (TD1)
    std::string nom;
    std::string identifiant;
    std::string modele;

    // Position logique (TD1) et position affichee (animation)
    int positionX = 0;
    int positionY = 0;
    Point2 positionAffichee;

    // Vol vertical
    float altitude = 0.0f;
    float altitudeCible = 0.0f;
    float vitesseVerticale = 0.0f;

    // Energie et etat (TD2)
    float batterie = 100.0f;
    float temperatureMoteurs = TEMPERATURE_AMBIANTE;
    EtatDrone etat = EtatDrone::Eteint;

    // Orientation et deplacement horizontal
    float cap = 0.0f;
    float capCible = 0.0f;
    float vitesse = 0.0f;
    std::deque<Case> chemin;
    bool enSegment = false;
    Case caseDepart;
    Case caseArrivee;
    float progression = 0.0f;

    std::vector<Case> casesBloquees;    // occupees par les autres drones

    bool atterrissageSurBase = false;   // atterrissage qui suit un retour
    bool descenteUrgence = false;
};
