#pragma once
// =============================================================================
//  PlateformeCentrale.hpp - Plateforme de coordination de la societe (TD9).
//
//  C'est la station au sol ("BASE" sur le reseau). Elle :
//  - enregistre les drones et suit leur etat et leur batterie ;
//  - enregistre les missions affectees (une par tache attribuee) ;
//  - recoit les rapports transmis PAR LE RESEAU (un rapport perdu en route
//    n'est jamais enregistre) ;
//  - detecte et liste les situations anormales (alertes) ;
//  - garde l'historique complet des operations ;
//  - fournit les indicateurs du tableau de bord et une petite analyse ;
//  - exporte ses tables en fichiers CSV (la "base de donnees", TD9 ex. 1).
//
//  Les trois tables du sujet : Drone, Mission, Rapport.
//  Aucune dependance a SFML.
// =============================================================================
#include <optional>
#include <string>
#include <vector>

#include "Drone.hpp"
#include "Message.hpp"
#include "Tache.hpp"
#include "Types.hpp"

// --- Table Drone -------------------------------------------------------------
struct FicheDrone
{
    std::string identifiant;
    std::string nom;
    std::string modele;
    EtatDrone etat = EtatDrone::Eteint;
    float batterie = 100.0f;
    bool disponible = false;   // peut recevoir une mission maintenant
};

// --- Table Mission -----------------------------------------------------------
enum class StatutMission
{
    EnCours,
    Terminee,
    Abandonnee   // l'agent est devenu indisponible : mission reaffectee
};

struct FicheMission
{
    std::string identifiant;   // "M001", "M002", ...
    TypeTache type = TypeTache::Observation;
    Case zone;
    float date = 0.0f;         // date d'affectation (s de simulation)
    StatutMission statut = StatutMission::EnCours;
    std::string drone;         // identifiant du drone charge de la mission
    float dateFin = -1.0f;
};

// --- Table Rapport -----------------------------------------------------------
struct FicheRapport
{
    int identifiant = 0;
    std::string drone;         // drone concerne (emetteur du rapport)
    std::string mission;       // mission concernee
    std::string resultat;
    float dateTransmission = 0.0f;   // date de reception par la plateforme
};

// --- Situations anormales ----------------------------------------------------
enum class TypeAlerte
{
    Anomalie,          // anomalie visuelle signalee par un rapport
    BatterieFaible,
    CapteurEnPanne,
    Surchauffe,
    ConnexionPerdue,
    Defaut,
    PanneReseau
};

struct Alerte
{
    TypeAlerte type = TypeAlerte::Anomalie;
    std::string drone;         // vide si l'alerte concerne tout le systeme
    std::string description;
    float date = 0.0f;
};

struct Operation
{
    float date = 0.0f;
    std::string description;
};

std::string nomStatut(StatutMission statut);
std::string nomAlerte(TypeAlerte type);
std::string texteDate(float secondes);   // "mm:ss"

class PlateformeCentrale
{
public:
    static constexpr std::size_t TAILLE_HISTORIQUE = 2000;   // operations gardees en memoire

    // --- Gestion des drones --------------------------------------------------
    void enregistrerDrone(const std::string& identifiant, const std::string& nom,
                          const std::string& modele);
    void mettreAJourDrone(const std::string& identifiant, EtatDrone etat, float batterie,
                          bool disponible);
    const FicheDrone* trouverDrone(const std::string& identifiant) const;

    // --- Missions -------------------------------------------------------------
    // Cree la mission et renvoie son identifiant ("M001"...).
    std::string affecterMission(const Tache& tache, const std::string& drone, float date);
    void terminerMission(const std::string& identifiant, float date);
    void abandonnerMission(const std::string& identifiant, float date);

    // --- Rapports (contenu : "M012 : resultat") ------------------------------
    // Renvoie vrai si le message etait bien un rapport de mission.
    bool recevoirRapport(const Message& message, float date);
    static std::string contenuRapport(const std::string& mission, const std::string& resultat);

    // --- Alertes et historique ----------------------------------------------
    void signalerAlerte(TypeAlerte type, const std::string& drone, const std::string& description,
                        float date);
    void journaliserOperation(float date, const std::string& description);

    // --- Tables ---------------------------------------------------------------
    const std::vector<FicheDrone>& getDrones() const { return drones; }
    const std::vector<FicheMission>& getMissions() const { return missions; }
    const std::vector<FicheRapport>& getRapports() const { return rapports; }
    const std::vector<Alerte>& getAlertes() const { return alertes; }
    const std::vector<Operation>& getHistorique() const { return historique; }

    // --- Tableau de bord (TD9, exercice 3) ----------------------------------
    int getNombreDrones() const { return static_cast<int>(drones.size()); }
    int getNombreDisponibles() const;
    int getNombreMissions(StatutMission statut) const;
    int getNombreAlertes() const { return static_cast<int>(alertes.size()); }

    // --- Module d'analyse (simple) -------------------------------------------
    int getNombreObservations() const;       // rapports d'observation recus
    int getNombreAnomalies() const;          // dont anomalies
    double getTauxAnomalies() const;         // 0..1, 0 sans observation
    std::vector<Case> getZonesASurveiller() const;   // >= 2 anomalies signalees

    // --- Base de donnees : export CSV ----------------------------------------
    // Ecrit drones.csv, missions.csv, rapports.csv, alertes.csv, historique.csv.
    bool exporterCSV(const std::string& dossier, std::string& erreur) const;

private:
    const FicheMission* trouverMission(const std::string& identifiant) const;
    FicheMission* trouverMission(const std::string& identifiant);

    std::vector<FicheDrone> drones;
    std::vector<FicheMission> missions;
    std::vector<FicheRapport> rapports;
    std::vector<Alerte> alertes;
    std::vector<Operation> historique;
};
