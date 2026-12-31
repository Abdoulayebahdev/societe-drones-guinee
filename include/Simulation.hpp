#pragma once
// =============================================================================
//  Simulation.hpp - L'environnement des drones (TD2, TD3, TD5, TD8 niveau 1).
//
//  La Simulation possede la carte et QUATRE agents (Alpha, Beta, Gamma, Delta),
//  chacun avec sa plateforme. Elle :
//  - verifie les commandes qui dependent de la carte (limites, obstacles,
//    zones interdites, plateformes) et des autres drones (cases occupees) ;
//  - calcule les chemins (BFS) : deplacements, mission, retour a la base,
//    detours autour d'un drone qui bloque le passage ;
//  - attribue les zones agricoles aux agents en mission (zones partagees :
//    une zone observee ou visee par un agent n'est pas reprise par un autre) ;
//    la surveillance est CONTINUE : une zone redevient a surveiller
//    DELAI_REOBSERVATION secondes apres sa derniere observation, et les agents
//    restent en mission jusqu'a une decision de retour (batterie, capteur,
//    surchauffe) ou un ordre de l'operateur (R) ;
//  - applique les decisions des agents (retour a la base) ;
//  - fait circuler les messages par le Reseau (TD6) : balise de la base,
//    demandes / reponses, alertes, rapports d'observation ; detecte les
//    demandes restees sans reponse ;
//  - tient un journal commun des evenements ;
//  - TD7 : organise l'equipe. Trois sortes de taches (observation des zones
//    A, cartographie de points de releve, verification des zones difficiles)
//    sont attribuees par APPEL D'OFFRES : chaque agent disponible calcule
//    lui-meme une offre (AgentDrone::proposer), le coordinateur (Delta, ou la
//    base s'il est absent) retient la meilleure. Si un agent devient
//    indisponible, ses taches sont redistribuees (reorganisation).
//
//  Les commandes de l'operateur s'appliquent au drone SELECTIONNE
//  (Alpha par defaut ; Tab ou 1..4 dans l'interface).
//  Aucune dependance a SFML : testable en console.
// =============================================================================
#include <deque>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "AgentDrone.hpp"
#include "Carte.hpp"
#include "CentraleCapteurs.hpp"
#include "Drone.hpp"
#include "Message.hpp"
#include "PlateformeCentrale.hpp"
#include "Reseau.hpp"
#include "Tache.hpp"

// Observation simulee d'une zone agricole (TD3, exercice 3).
struct Observation
{
    Case zone;
    bool anomalie = false;
    float instant = 0.0f;
    std::string identifiantDrone;   // agent qui a observe la zone
};

class Simulation
{
public:
    static constexpr float DUREE_OBSERVATION = AgentDrone::DUREE_OBSERVATION;
    static constexpr double SEUIL_TEMPERATURE = AgentDrone::SEUIL_TEMPERATURE;
    static constexpr float MARGE_RETOUR = 5.0f;        // % de securite
    // Surveillance continue : une zone redevient "a surveiller" apres ce delai.
    static constexpr float DELAI_REOBSERVATION = 60.0f;   // s
    static constexpr std::size_t TAILLE_JOURNAL = 6;
    static constexpr std::size_t NOMBRE_DRONES = 4;
    static constexpr float PERIODE_BALISE = 1.0f;   // s entre deux signaux de la base
    static constexpr float DELAI_REPONSE = 3.0f;    // s avant de declarer "pas de reponse"
    static constexpr float PERIODE_REPARTITION = 0.5f;   // s entre deux appels d'offres
    static constexpr float INTERVALLE_LANCEMENT = 1.0f;  // s entre deux missions (touche J)

    explicit Simulation(unsigned graine = 2026);

    // Les agents sont lies a cette simulation : pas de copie.
    Simulation(const Simulation&) = delete;
    Simulation& operator=(const Simulation&) = delete;

    void mettreAJour(float deltaTemps);

    // --- Selection du drone commande ---------------------------------------
    std::size_t getNombreAgents() const { return agents.size(); }
    const AgentDrone& getAgent(std::size_t indice) const { return *agents.at(indice); }
    std::size_t getIndiceSelection() const { return selection; }
    bool selectionner(std::size_t indice);
    void selectionnerSuivant();

    // --- Commandes de l'operateur, sur le drone selectionne -----------------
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

    // --- Capteurs (TD5), sur le drone selectionne ---------------------------
    // Met le capteur en panne ; s'il l'est deja, le repare (au sol seulement).
    bool basculerPanneCapteur(const std::string& nom);
    // Remplace un capteur par un autre de meme nom, sans rien modifier d'autre.
    std::unique_ptr<ICapteur> remplacerCapteur(std::unique_ptr<ICapteur> capteur);

    // --- Communication (TD6) ------------------------------------------------
    // Exercice 2 : envoie un message au nom d'un noeud (drone ou "BASE").
    bool envoyerMessage(const std::string& emetteur, const std::string& destinataire,
                        TypeMessage type, const std::string& contenu);
    // Exercice 3 : le drone selectionne demande son statut a un autre drone allume.
    bool demanderStatut();
    void basculerReseau();   // panne / retablissement du reseau
    const Reseau& getReseau() const { return reseau; }
    int getRapportsRecus() const { return static_cast<int>(plateforme.getRapports().size()); }

    // --- Plateforme centrale (TD9) ------------------------------------------
    const PlateformeCentrale& getPlateforme() const { return plateforme; }
    // Touche S, sauvegarde periodique et a la fermeture. "annoncer" : une
    // ligne au journal en cas de succes (un echec est toujours signale).
    bool exporterDonnees(const std::string& dossier = "donnees", bool annoncer = true);
    bool estDisponible(const AgentDrone& agent) const;   // peut recevoir une mission
    bool connexionPerdue(std::size_t indice) const { return agents.at(indice)->connexionPerdue(temps); }

    // --- Equipe et taches (TD7) ---------------------------------------------
    // Scenario d'equipe (touche J) : les quatre drones demarrent, decollent et
    // partent en mission tout seuls, chacun avec son role.
    void lancerScenarioEquipe();
    const std::vector<Tache>& getTaches() const { return taches; }
    const std::vector<Realisation>& getHistorique() const { return historique; }
    std::string getCoordinateur() const;   // identifiant : "D004" ou "BASE"

    // --- Recherche d'itineraire (TD8, exercice 2) ---------------------------
    void basculerAlgorithme();   // BFS <-> A* (touche A)
    Algorithme getAlgorithme() const { return algorithme; }

    // --- Consultation (drone selectionne) -----------------------------------
    const Drone& getDrone() const { return actif().getDrone(); }
    const CentraleCapteurs& getCapteurs() const { return actif().getCapteurs(); }
    std::optional<Case> getZoneCible() const { return actif().getZoneCible(); }
    float getProgressionObservation() const { return actif().getProgressionObservation(); }
    float getBesoinRetour() const;             // % necessaire pour rentrer

    // --- Consultation (commune) ---------------------------------------------
    const Carte& getCarte() const { return carte; }
    const std::deque<std::string>& getJournal() const { return journal; }
    const std::vector<Observation>& getObservations() const { return observations; }   // historique
    bool estObservee(Case zone) const;          // observee il y a moins de DELAI_REOBSERVATION
    float getAgeObservation(Case zone) const;   // s depuis la derniere observation, -1 si jamais
    int getNombreZonesAJour() const;
    int getNombreZones() const;
    float getTemps() const { return temps; }
    float getInstantRecuperation() const { return instantRecuperation; }

private:
    AgentDrone& actif() { return *agents[selection]; }
    const AgentDrone& actif() const { return *agents[selection]; }

    // Cases occupees par les AUTRES drones en l'air (pour eviter les collisions).
    std::vector<Case> casesOccupeesParAutres(std::size_t indice) const;
    const AgentDrone* droneEnLAir(Case c, const AgentDrone* saufLui) const;
    const AgentDrone* droneAuSol(Case c, const AgentDrone* saufLui) const;
    const AgentDrone* proprietaireBase(Case c) const;

    float coutTrajet(int nombreCases) const;
    float besoinRetourDepuis(const AgentDrone& agent, Case depart) const;
    // Itineraire calcule avec l'algorithme choisi (BFS ou A*).
    std::optional<std::vector<Case>> chercherChemin(Case depart, Case arrivee,
                                                    const std::vector<Case>& aEviter = {}) const;

    // TD7 : taches et appel d'offres
    Tache* trouverTache(int identifiant);
    bool tacheAFaire(const Tache& tache) const;   // pas recente, pas attribuee
    void libererTache(AgentDrone& agent);         // fin normale ou lieu inaccessible
    void synchroniserAttributions();
    void repartirTaches();
    void attribuer(AgentDrone& agent, Tache& tache, const std::vector<Case>& chemin);
    std::optional<Case> destinationMission(const AgentDrone& agent) const;
    bool lancerMissionPour(AgentDrone& agent, bool journaliserRefus);
    void gererLancementsAuto();

    void gererMission(AgentDrone& agent, float deltaTemps);
    void gererAttente(std::size_t indice, float deltaTemps);
    void appliquerRegles(AgentDrone& agent);
    void lancerRetour(AgentDrone& agent, const std::string& raison);

    void communiquer();
    void traiterMessage(AgentDrone& agent, const Message& message);
    std::string nomDe(const std::string& identifiant) const;

    void journaliser(const std::string& message);
    void journaliser(const AgentDrone& agent, const std::string& message);
    void refuser(const std::string& message);

    // Demande envoyee qui attend sa reponse (exercice 3).
    struct DemandeEnCours
    {
        std::string demandeur;
        std::string destinataire;
        float instant = 0.0f;
    };

    Carte carte;
    Algorithme algorithme = Algorithme::BFS;
    Reseau reseau;
    float derniereBalise = -PERIODE_BALISE;
    PlateformeCentrale plateforme;   // la base : tables, rapports, alertes (TD9)
    std::vector<DemandeEnCours> demandes;
    std::vector<std::unique_ptr<AgentDrone>> agents;
    std::size_t selection = 0;
    std::deque<std::string> journal;
    std::vector<Observation> observations;
    // TD7
    std::vector<Tache> taches;
    std::vector<Realisation> historique;
    std::vector<int> aReorganiser;          // taches abandonnees : offres detaillees au journal
    std::vector<bool> lancementAuto;        // scenario J : mission lancee des la stabilisation
    float dernierLancementAuto = -INTERVALLE_LANCEMENT;
    float derniereRepartition = -PERIODE_REPARTITION;
    bool repartitionDemandee = false;
    std::mt19937 generateur;
    float temps = 0.0f;
    float instantRecuperation = -100.0f;
};
