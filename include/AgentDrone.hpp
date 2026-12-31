#pragma once
// =============================================================================
//  AgentDrone.hpp - Un drone vu comme un AGENT logiciel (TD7).
//
//  Un agent possede (TD7, exercice 1) :
//    - une identite      : celle de son Drone (nom, identifiant, modele) ;
//    - un role / mission : "Observation des cultures", "Cartographie", ... ;
//    - un etat           : celui de son Drone (machine a 9 etats) ;
//    - des capteurs      : sa CentraleCapteurs (TD5) ;
//    - une base          : sa plateforme d'atterrissage ;
//    - une strategie de decision : decider().
//
//  Methodes du sujet (TD7, exercice 2) :
//    observer()        : releve ses capteurs ;
//    decider()         : applique les regles de securite a ses mesures ;
//    executerMission() : vole vers la zone attribuee et l'observe ;
//    communiquer()     : echange des messages par le Reseau (TD6).
//
//  L'agent ne connait ni la carte ni les autres drones : c'est la Simulation
//  (l'environnement) qui lui attribue ses zones et lui fournit les chemins.
//  Aucune dependance a SFML.
// =============================================================================
#include <optional>
#include <string>
#include <vector>

#include "CentraleCapteurs.hpp"
#include "Drone.hpp"
#include "Message.hpp"
#include "Reseau.hpp"
#include "Tache.hpp"

// Decision prise par un agent a partir de ses mesures.
enum class TypeDecision
{
    Aucune,
    PanneCapteur,     // capteur defaillant  -> suspendre la mission
    Surchauffe,       // temperature elevee  -> retour a la base
    BatterieFaible,   // batterie faible     -> retour anticipe
    ConnexionPerdue   // plus aucun message  -> procedure de securite
};

struct Decision
{
    TypeDecision type = TypeDecision::Aucune;
    std::string raison;
};

// Avancement de la mission, renvoye par executerMission().
enum class AvancementMission
{
    SansZone,             // aucune tache attribuee
    EnRoute,              // vol vers le lieu de la tache
    DebutObservation,     // arrivee sur place : le travail commence
    Observation,          // vol stationnaire, travail en cours
    ObservationTerminee   // la tache vient d'etre accomplie
};

// Capacites d'un agent (TD7, exercice 1).
struct Capacites
{
    std::optional<TypeTache> specialite;   // tache qu'il fait le mieux
    bool coordinateur = false;             // coordonne l'equipe, ne prend pas de tache
    std::string annonce;                   // phrase annoncee au debut de la mission
};

// Offre d'un agent pour une tache (appel d'offres, TD7 exercice 3).
struct Offre
{
    std::string agent;     // identifiant de l'agent
    int tache = 0;         // identifiant de la tache
    float cout = 0.0f;     // plus il est faible, meilleure est l'offre
};

class AgentDrone
{
public:
    static constexpr float PERIODE_MESURE = 0.25f;     // s entre deux releves
    static constexpr float DUREE_OBSERVATION = 4.0f;   // s de vol stationnaire (observation)
    // Appel d'offres (TD7)
    static constexpr float PENALITE_HORS_SPECIALITE = 6.0f;   // en "cases" equivalentes
    static constexpr float SEUIL_BATTERIE_CONFORT = 50.0f;    // % : en dessous, l'offre coute plus
    static constexpr float DELAI_ATTENTE = 2.0f;       // s avant de chercher un detour
    static constexpr double SEUIL_TEMPERATURE = 60.0;  // degres C
    // Communication (TD6)
    static constexpr float PERIODE_PRESENCE = 1.0f;     // s entre deux signaux "je suis la"
    static constexpr float DELAI_CONNEXION = 3.0f;      // s sans message -> connexion perdue
    static constexpr float ATTENTE_RECONNEXION = 5.0f;  // s de vol stationnaire avant le retour

    AgentDrone(std::string nom, std::string identifiant, std::string modele,
               std::string role, Capacites capacites, Case base, unsigned graine);

    // Les capteurs gardent une reference vers le drone de CET agent.
    AgentDrone(const AgentDrone&) = delete;
    AgentDrone& operator=(const AgentDrone&) = delete;

    // --- Comportement d'agent ------------------------------------------------
    void observer(float deltaTemps);
    Decision decider(float besoinRetour, float maintenant) const;
    AvancementMission executerMission(float deltaTemps);

    // Lit sa boite de reception, repond aux demandes, signale sa presence a
    // la base. Renvoie les messages importants recus (pour le journal).
    std::vector<Message> communiquer(Reseau& reseau, float maintenant);
    // Envoie un message en son nom (numerote, date et signe par le reseau).
    bool envoyer(Reseau& reseau, const std::string& destinataire, TypeMessage type,
                 const std::string& contenu, float maintenant);

    // --- Connexion (TD6, exercice 3) ----------------------------------------
    bool connexionPerdue(float maintenant) const;
    bool estEnAttenteReseau() const { return attenteReseau; }
    float getDebutAttenteReseau() const { return debutAttenteReseau; }
    void commencerAttenteReseau(float maintenant);
    void terminerAttenteReseau() { attenteReseau = false; }

    // --- Mission et taches (TD7) ---------------------------------------------
    // Appel d'offres : l'agent evalue LUI-MEME s'il peut prendre la tache et a
    // quel cout. distanceCases : longueur du trajet ; besoinEnergie : % de
    // batterie necessaires pour l'aller, le travail et le retour a la base.
    std::optional<Offre> proposer(const Tache& tache, int distanceCases, float besoinEnergie,
                                  float maintenant) const;
    bool estDisponible(float maintenant) const;   // peut recevoir une nouvelle tache

    const std::optional<Tache>& getTacheCourante() const { return tacheCourante; }
    std::optional<Case> getZoneCible() const;
    void attribuerTache(const Tache& tache);
    void annulerTache();
    std::string getMission() const;            // attribut "mission" du sujet (texte)
    float getProgressionObservation() const;   // 0..1, ou -1 hors travail sur place
    // En veille : en mission, mais aucune tache ne lui est attribuee.
    bool estEnVeille() const { return veille; }
    void definirVeille(bool enVeille) { veille = enVeille; }
    const Capacites& getCapacites() const { return capacites; }
    bool estCoordinateur() const { return capacites.coordinateur; }

    // --- Attente derriere un autre drone ------------------------------------
    void suivreAttente(float deltaTemps);
    bool attenteTropLongue() const { return tempsAttente >= DELAI_ATTENTE; }
    void reinitialiserAttente() { tempsAttente = 0.0f; }

    // Pannes de capteurs apparues depuis le dernier appel (pour le journal).
    std::vector<std::string> nouvellesPannes();

    // Vrai si l'etat du drone a change depuis le dernier appel.
    bool etatAChange(EtatDrone& ancien, EtatDrone& nouveau);

    // --- Acces ---------------------------------------------------------------
    Drone& getDrone() { return drone; }
    const Drone& getDrone() const { return drone; }
    CentraleCapteurs& getCapteurs() { return capteurs; }
    const CentraleCapteurs& getCapteurs() const { return capteurs; }
    const std::string& getNom() const { return drone.getNom(); }
    const std::string& getIdentifiant() const { return drone.getIdentifiant(); }
    const std::string& getRole() const { return role; }
    Case getBase() const { return base; }

private:
    bool decisionPossible() const;

    Drone drone;
    CentraleCapteurs capteurs;          // declaree APRES le drone qu'elle observe
    std::string role;
    Capacites capacites;
    Case base;

    float minuterieMesure = 0.0f;
    std::optional<Tache> tacheCourante;
    float minuterieObservation = -1.0f;
    bool veille = false;
    float tempsAttente = 0.0f;
    std::vector<std::string> pannesConnues;
    EtatDrone etatPrecedent = EtatDrone::Eteint;

    // Communication
    float dernierContact = 0.0f;       // instant du dernier message recu
    float minuteriePresence = 0.0f;
    bool attenteReseau = false;
    float debutAttenteReseau = 0.0f;
};
