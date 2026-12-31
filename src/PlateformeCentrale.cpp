// =============================================================================
//  PlateformeCentrale.cpp - Tables, rapports, alertes, analyse, export CSV.
// =============================================================================
#include "PlateformeCentrale.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>

std::string nomStatut(StatutMission statut)
{
    switch (statut)
    {
    case StatutMission::EnCours:    return "en cours";
    case StatutMission::Terminee:   return "terminee";
    case StatutMission::Abandonnee: return "abandonnee";
    }
    return "?";
}

std::string nomAlerte(TypeAlerte type)
{
    switch (type)
    {
    case TypeAlerte::Anomalie:        return "Anomalie";
    case TypeAlerte::BatterieFaible:  return "Batterie faible";
    case TypeAlerte::CapteurEnPanne:  return "Capteur en panne";
    case TypeAlerte::Surchauffe:      return "Surchauffe";
    case TypeAlerte::ConnexionPerdue: return "Connexion perdue";
    case TypeAlerte::Defaut:          return "Defaut";
    case TypeAlerte::PanneReseau:     return "Panne reseau";
    }
    return "?";
}

std::string texteDate(float secondes)
{
    const int s = static_cast<int>(secondes);
    char texte[16];
    std::snprintf(texte, sizeof(texte), "%02d:%02d", s / 60, s % 60);
    return texte;
}

// -----------------------------------------------------------------------------
// Drones
// -----------------------------------------------------------------------------
void PlateformeCentrale::enregistrerDrone(const std::string& identifiant, const std::string& nom,
                                          const std::string& modele)
{
    if (trouverDrone(identifiant))
        return;
    FicheDrone fiche;
    fiche.identifiant = identifiant;
    fiche.nom = nom;
    fiche.modele = modele;
    drones.push_back(fiche);
}

void PlateformeCentrale::mettreAJourDrone(const std::string& identifiant, EtatDrone etat,
                                          float batterie, bool disponible)
{
    for (FicheDrone& fiche : drones)
        if (fiche.identifiant == identifiant)
        {
            fiche.etat = etat;
            fiche.batterie = batterie;
            fiche.disponible = disponible;
        }
}

const FicheDrone* PlateformeCentrale::trouverDrone(const std::string& identifiant) const
{
    for (const FicheDrone& fiche : drones)
        if (fiche.identifiant == identifiant)
            return &fiche;
    return nullptr;
}

int PlateformeCentrale::getNombreDisponibles() const
{
    return static_cast<int>(std::count_if(drones.begin(), drones.end(),
                                          [](const FicheDrone& d) { return d.disponible; }));
}

// -----------------------------------------------------------------------------
// Missions
// -----------------------------------------------------------------------------
std::string PlateformeCentrale::affecterMission(const Tache& tache, const std::string& drone,
                                                float date)
{
    char identifiant[16];
    std::snprintf(identifiant, sizeof(identifiant), "M%03d", static_cast<int>(missions.size()) + 1);

    FicheMission mission;
    mission.identifiant = identifiant;
    mission.type = tache.type;
    mission.zone = tache.zone;
    mission.date = date;
    mission.drone = drone;
    missions.push_back(mission);
    return mission.identifiant;
}

FicheMission* PlateformeCentrale::trouverMission(const std::string& identifiant)
{
    for (FicheMission& mission : missions)
        if (mission.identifiant == identifiant)
            return &mission;
    return nullptr;
}

const FicheMission* PlateformeCentrale::trouverMission(const std::string& identifiant) const
{
    for (const FicheMission& mission : missions)
        if (mission.identifiant == identifiant)
            return &mission;
    return nullptr;
}

void PlateformeCentrale::terminerMission(const std::string& identifiant, float date)
{
    if (FicheMission* mission = trouverMission(identifiant))
        if (mission->statut == StatutMission::EnCours)
        {
            mission->statut = StatutMission::Terminee;
            mission->dateFin = date;
        }
}

void PlateformeCentrale::abandonnerMission(const std::string& identifiant, float date)
{
    if (FicheMission* mission = trouverMission(identifiant))
        if (mission->statut == StatutMission::EnCours)
        {
            mission->statut = StatutMission::Abandonnee;
            mission->dateFin = date;
        }
}

int PlateformeCentrale::getNombreMissions(StatutMission statut) const
{
    return static_cast<int>(std::count_if(missions.begin(), missions.end(),
                                          [statut](const FicheMission& m) { return m.statut == statut; }));
}

// -----------------------------------------------------------------------------
// Rapports
// -----------------------------------------------------------------------------
std::string PlateformeCentrale::contenuRapport(const std::string& mission, const std::string& resultat)
{
    return mission + " : " + resultat;
}

bool PlateformeCentrale::recevoirRapport(const Message& message, float date)
{
    if (message.type != TypeMessage::Information)
        return false;
    // Format attendu : "M012 : resultat". Les autres informations (annonces
    // de role, reorganisation...) ne sont pas des rapports.
    const std::size_t separateur = message.contenu.find(" : ");
    if (separateur == std::string::npos || message.contenu.empty() || message.contenu[0] != 'M')
        return false;
    const std::string mission = message.contenu.substr(0, separateur);
    if (!trouverMission(mission))
        return false;

    FicheRapport rapport;
    rapport.identifiant = static_cast<int>(rapports.size()) + 1;
    rapport.drone = message.emetteur;
    rapport.mission = mission;
    rapport.resultat = message.contenu.substr(separateur + 3);
    rapport.dateTransmission = date;
    rapports.push_back(rapport);

    // Situation anormale detectee A LA LECTURE du rapport.
    if (rapport.resultat.find("ANOMALIE") != std::string::npos)
        signalerAlerte(TypeAlerte::Anomalie, rapport.drone, rapport.resultat, date);
    return true;
}

// -----------------------------------------------------------------------------
// Alertes et historique
// -----------------------------------------------------------------------------
void PlateformeCentrale::signalerAlerte(TypeAlerte type, const std::string& drone,
                                        const std::string& description, float date)
{
    alertes.push_back({type, drone, description, date});
    journaliserOperation(date, "ALERTE " + nomAlerte(type) + (drone.empty() ? "" : " (" + drone + ")")
                                   + " : " + description);
}

void PlateformeCentrale::journaliserOperation(float date, const std::string& description)
{
    historique.push_back({date, description});
    if (historique.size() > TAILLE_HISTORIQUE)
        historique.erase(historique.begin());
}

// -----------------------------------------------------------------------------
// Module d'analyse
// -----------------------------------------------------------------------------
int PlateformeCentrale::getNombreObservations() const
{
    int n = 0;
    for (const FicheRapport& rapport : rapports)
    {
        const FicheMission* mission = trouverMission(rapport.mission);
        if (mission && mission->type == TypeTache::Observation)
            ++n;
    }
    return n;
}

int PlateformeCentrale::getNombreAnomalies() const
{
    return static_cast<int>(std::count_if(rapports.begin(), rapports.end(), [](const FicheRapport& r) {
        return r.resultat.find("ANOMALIE") != std::string::npos;
    }));
}

double PlateformeCentrale::getTauxAnomalies() const
{
    const int observations = getNombreObservations();
    return observations == 0 ? 0.0 : static_cast<double>(getNombreAnomalies()) / observations;
}

std::vector<Case> PlateformeCentrale::getZonesASurveiller() const
{
    std::vector<Case> zones;
    std::vector<int> compte;
    for (const FicheRapport& rapport : rapports)
    {
        if (rapport.resultat.find("ANOMALIE") == std::string::npos)
            continue;
        const FicheMission* mission = trouverMission(rapport.mission);
        if (!mission)
            continue;
        const auto it = std::find(zones.begin(), zones.end(), mission->zone);
        if (it == zones.end())
        {
            zones.push_back(mission->zone);
            compte.push_back(1);
        }
        else
        {
            ++compte[static_cast<std::size_t>(it - zones.begin())];
        }
    }
    std::vector<Case> aSurveiller;
    for (std::size_t i = 0; i < zones.size(); ++i)
        if (compte[i] >= 2)
            aSurveiller.push_back(zones[i]);
    return aSurveiller;
}

// -----------------------------------------------------------------------------
// Base de donnees : export CSV (separateur ";" pour Excel en francais)
// -----------------------------------------------------------------------------
namespace
{
std::string texteCase(Case c)
{
    return "(" + std::to_string(c.x) + ", " + std::to_string(c.y) + ")";
}

// Un champ contenant ';' ou '"' est entoure de guillemets.
std::string champ(const std::string& texte)
{
    if (texte.find_first_of(";\"\n") == std::string::npos)
        return texte;
    std::string echappe = "\"";
    for (char c : texte)
        echappe += c == '"' ? std::string("\"\"") : std::string(1, c);
    return echappe + "\"";
}

std::string decimal(float valeur)
{
    char texte[32];
    std::snprintf(texte, sizeof(texte), "%.1f", static_cast<double>(valeur));
    std::string s = texte;
    std::replace(s.begin(), s.end(), '.', ',');   // virgule decimale francaise
    return s;
}
} // namespace

bool PlateformeCentrale::exporterCSV(const std::string& dossier, std::string& erreur) const
{
    std::error_code code;
    std::filesystem::create_directories(dossier, code);
    if (code)
    {
        erreur = "dossier " + dossier + " impossible a creer";
        return false;
    }

    auto ouvrir = [&](const std::string& nom, std::ofstream& fichier) {
        fichier.open(dossier + "/" + nom);
        if (!fichier)
            erreur = "fichier " + nom + " impossible a ecrire";
        return static_cast<bool>(fichier);
    };

    std::ofstream f;
    if (!ouvrir("drones.csv", f))
        return false;
    f << "identifiant;nom;modele;etat;batterie;disponible\n";
    for (const FicheDrone& d : drones)
        f << d.identifiant << ';' << d.nom << ';' << d.modele << ';' << Drone::nomEtat(d.etat) << ';'
          << decimal(d.batterie) << ';' << (d.disponible ? "oui" : "non") << '\n';
    f.close();

    if (!ouvrir("missions.csv", f))
        return false;
    f << "identifiant;type;zone;date;statut;drone;date_fin\n";
    for (const FicheMission& m : missions)
        f << m.identifiant << ';' << nomTache(m.type) << ';' << champ(texteCase(m.zone)) << ';'
          << texteDate(m.date) << ';' << nomStatut(m.statut) << ';' << m.drone << ';'
          << (m.dateFin < 0.0f ? "" : texteDate(m.dateFin)) << '\n';
    f.close();

    if (!ouvrir("rapports.csv", f))
        return false;
    f << "identifiant;drone;mission;resultat;date_transmission\n";
    for (const FicheRapport& r : rapports)
        f << r.identifiant << ';' << r.drone << ';' << r.mission << ';' << champ(r.resultat) << ';'
          << texteDate(r.dateTransmission) << '\n';
    f.close();

    if (!ouvrir("alertes.csv", f))
        return false;
    f << "date;type;drone;description\n";
    for (const Alerte& a : alertes)
        f << texteDate(a.date) << ';' << nomAlerte(a.type) << ';' << a.drone << ';'
          << champ(a.description) << '\n';
    f.close();

    if (!ouvrir("historique.csv", f))
        return false;
    f << "date;operation\n";
    for (const Operation& o : historique)
        f << texteDate(o.date) << ';' << champ(o.description) << '\n';
    return true;
}
