// =============================================================================
//  AgentDrone.cpp - Capteurs, decisions et execution de mission d'un agent.
// =============================================================================
#include "AgentDrone.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <utility>

#include "CapteurBatterie.hpp"
#include "CapteurTemperature.hpp"

AgentDrone::AgentDrone(std::string nom, std::string identifiant, std::string modele,
                       std::string roleAgent, Capacites capacitesAgent, Case baseAgent,
                       unsigned graine)
    : drone(std::move(nom), std::move(identifiant), std::move(modele), baseAgent),
      role(std::move(roleAgent)),
      capacites(std::move(capacitesAgent)),
      base(baseAgent),
      etatPrecedent(drone.getEtat())
{
    // TD5 : les capteurs du drone, ranges sous leur type commun ICapteur.
    capteurs.ajouter(std::make_unique<CapteurBatterie>(drone));
    capteurs.ajouter(std::make_unique<CapteurTemperature>(drone, graine));
    capteurs.relever();
}

// -----------------------------------------------------------------------------
// Observer : releve periodique des capteurs (4 fois par seconde)
// -----------------------------------------------------------------------------
void AgentDrone::observer(float deltaTemps)
{
    minuterieMesure += deltaTemps;
    if (minuterieMesure >= PERIODE_MESURE)
    {
        minuterieMesure = 0.0f;
        capteurs.relever();
    }
}

// -----------------------------------------------------------------------------
// Decider : regles de securite (TD8 niveau 1) fondees sur les MESURES
// -----------------------------------------------------------------------------
// Les regles s'appliquent en mission, ou en vol libre stabilise.
bool AgentDrone::decisionPossible() const
{
    const EtatDrone etat = drone.getEtat();
    return etat == EtatDrone::EnMission || (etat == EtatDrone::EnVol && drone.estStabilise());
}

Decision AgentDrone::decider(float besoinRetour, float maintenant) const
{
    if (!decisionPossible())
        return {};

    // Regle 1 : un capteur en panne -> on ne vole pas "a l'aveugle".
    const std::vector<std::string> pannes = capteurs.getCapteursDefaillants();
    if (!pannes.empty())
        return {TypeDecision::PanneCapteur,
                "Capteur " + pannes.front() + " en panne : mission suspendue, retour a la base"};

    char message[96];

    // Regle 2 : surchauffe des moteurs -> retour.
    const std::optional<double> temperature = capteurs.getValeur(CapteurTemperature::NOM);
    if (temperature && *temperature >= SEUIL_TEMPERATURE)
    {
        std::snprintf(message, sizeof(message),
                      "Surchauffe moteurs (%.0f C) : retour a la base", *temperature);
        return {TypeDecision::Surchauffe, message};
    }

    // Regle 3 : batterie mesuree insuffisante pour continuer -> retour anticipe.
    const std::optional<double> batterie = capteurs.getValeur(CapteurBatterie::NOM);
    if (batterie && (*batterie <= besoinRetour || *batterie <= Drone::SEUIL_BATTERIE_FAIBLE))
    {
        std::snprintf(message, sizeof(message),
                      "Batterie faible (%d %%) : retour anticipe vers la base",
                      static_cast<int>(std::round(*batterie)));
        return {TypeDecision::BatterieFaible, message};
    }

    // Regle 4 (TD6 / TD8) : connexion perdue -> procedure de securite.
    if (connexionPerdue(maintenant))
        return {TypeDecision::ConnexionPerdue, "Connexion perdue"};
    return {};
}

// -----------------------------------------------------------------------------
// Communiquer (TD6)
// -----------------------------------------------------------------------------
bool AgentDrone::envoyer(Reseau& reseau, const std::string& destinataire, TypeMessage type,
                         const std::string& contenu, float maintenant)
{
    Message message;
    message.emetteur = getIdentifiant();
    message.destinataire = destinataire;
    message.type = type;
    message.contenu = contenu;
    return reseau.envoyer(message, maintenant);
}

std::vector<Message> AgentDrone::communiquer(Reseau& reseau, float maintenant)
{
    // Drone eteint : radio coupee. Le compteur de connexion repart a zero,
    // pour ne pas declarer la connexion perdue des le demarrage.
    if (drone.getEtat() == EtatDrone::Eteint)
    {
        reseau.relever(getIdentifiant());
        dernierContact = maintenant;
        minuteriePresence = 0.0f;
        return {};
    }

    // Signal de presence periodique vers la base ("je suis la").
    if (maintenant - minuteriePresence >= PERIODE_PRESENCE)
    {
        minuteriePresence = maintenant;
        envoyer(reseau, IDENTIFIANT_BASE, TypeMessage::Presence, "PRESENCE", maintenant);
    }

    std::vector<Message> importants;
    for (const Message& message : reseau.relever(getIdentifiant()))
    {
        dernierContact = maintenant;   // tout message recu prouve que la liaison fonctionne
        switch (message.type)
        {
        case TypeMessage::Presence:
            break;
        case TypeMessage::Demande:
            if (message.contenu == DEMANDE_STATUT)
            {
                char statut[64];
                std::snprintf(statut, sizeof(statut), "%s, batterie %d %%",
                              drone.getNomEtat().c_str(),
                              static_cast<int>(std::round(drone.getBatterie())));
                envoyer(reseau, message.emetteur, TypeMessage::Reponse, statut, maintenant);
            }
            importants.push_back(message);
            break;
        default:
            importants.push_back(message);
            break;
        }
    }
    return importants;
}

bool AgentDrone::connexionPerdue(float maintenant) const
{
    return drone.getEtat() != EtatDrone::Eteint && maintenant - dernierContact > DELAI_CONNEXION;
}

void AgentDrone::commencerAttenteReseau(float maintenant)
{
    attenteReseau = true;
    debutAttenteReseau = maintenant;
}

// -----------------------------------------------------------------------------
// Executer la mission : rejoindre le lieu de la tache puis l'accomplir
// -----------------------------------------------------------------------------
AvancementMission AgentDrone::executerMission(float deltaTemps)
{
    if (!tacheCourante)
        return AvancementMission::SansZone;
    if (drone.estEnDeplacement() || drone.getCase() != tacheCourante->zone)
        return AvancementMission::EnRoute;

    if (minuterieObservation < 0.0f)
    {
        minuterieObservation = 0.0f;
        return AvancementMission::DebutObservation;
    }
    minuterieObservation += deltaTemps;
    return minuterieObservation < dureeTache(tacheCourante->type)
               ? AvancementMission::Observation
               : AvancementMission::ObservationTerminee;
}

std::optional<Case> AgentDrone::getZoneCible() const
{
    if (!tacheCourante)
        return std::nullopt;
    return tacheCourante->zone;
}

void AgentDrone::attribuerTache(const Tache& tache)
{
    tacheCourante = tache;
    minuterieObservation = -1.0f;
    veille = false;
}

void AgentDrone::annulerTache()
{
    tacheCourante.reset();
    minuterieObservation = -1.0f;
    veille = false;
}

float AgentDrone::getProgressionObservation() const
{
    if (minuterieObservation < 0.0f || !tacheCourante)
        return -1.0f;
    return std::min(1.0f, minuterieObservation / dureeTache(tacheCourante->type));
}

std::string AgentDrone::getMission() const
{
    if (drone.getEtat() != EtatDrone::EnMission)
        return "-";
    if (capacites.coordinateur)
        return "coordination (relais)";
    if (tacheCourante)
        return decrireTache(*tacheCourante);
    return "veille";
}

// -----------------------------------------------------------------------------
// Appel d'offres (TD7, exercice 3)
// -----------------------------------------------------------------------------
// Disponible : en mission, sans tache, immobile, liaison et capteurs en ordre.
// Le coordinateur ne prend pas de tache : il reste au point relais.
bool AgentDrone::estDisponible(float maintenant) const
{
    return drone.getEtat() == EtatDrone::EnMission && !capacites.coordinateur && !tacheCourante &&
           !drone.estEnDeplacement() && !attenteReseau && !connexionPerdue(maintenant) &&
           capteurs.getCapteursDefaillants().empty();
}

// Cout d'une offre = distance (en cases)
//                  + penalite si la tache n'est pas sa specialite
//                  + penalite si la batterie est sous le seuil de confort.
// Pas d'offre si l'agent n'est pas disponible ou si sa batterie ne suffit pas.
std::optional<Offre> AgentDrone::proposer(const Tache& tache, int distanceCases,
                                          float besoinEnergie, float maintenant) const
{
    if (!estDisponible(maintenant) || distanceCases < 0)
        return std::nullopt;
    const float batterie = drone.getBatterie();
    if (batterie < besoinEnergie)
        return std::nullopt;

    float cout = static_cast<float>(distanceCases);
    if (!capacites.specialite || *capacites.specialite != tache.type)
        cout += PENALITE_HORS_SPECIALITE;
    if (batterie < SEUIL_BATTERIE_CONFORT)
        cout += (SEUIL_BATTERIE_CONFORT - batterie) / 5.0f;
    return Offre{getIdentifiant(), tache.identifiant, cout};
}

// -----------------------------------------------------------------------------
// Suivi de l'agent
// -----------------------------------------------------------------------------
void AgentDrone::suivreAttente(float deltaTemps)
{
    tempsAttente = drone.estEnAttente() ? tempsAttente + deltaTemps : 0.0f;
}

std::vector<std::string> AgentDrone::nouvellesPannes()
{
    const std::vector<std::string> pannes = capteurs.getCapteursDefaillants();
    std::vector<std::string> nouvelles;
    for (const std::string& nom : pannes)
        if (std::find(pannesConnues.begin(), pannesConnues.end(), nom) == pannesConnues.end())
            nouvelles.push_back(nom);
    pannesConnues = pannes;
    return nouvelles;
}

bool AgentDrone::etatAChange(EtatDrone& ancien, EtatDrone& nouveau)
{
    if (drone.getEtat() == etatPrecedent)
        return false;
    ancien = etatPrecedent;
    nouveau = drone.getEtat();
    etatPrecedent = nouveau;
    return true;
}
