// =============================================================================
//  Simulation.cpp - Environnement : carte, quatre agents, mission, decisions.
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

// Equipe du TD7 : un role et des capacites par drone.
struct Fiche
{
    const char* nom;
    const char* identifiant;
    const char* modele;
    const char* role;
    std::optional<TypeTache> specialite;
    bool coordinateur;
    const char* annonce;
};

const Fiche EQUIPE[Simulation::NOMBRE_DRONES] = {
    {"Alpha", "D001", "AgriScan X4", "Observation des cultures",
     TypeTache::Observation, false, "Je commence l'observation"},
    {"Beta", "D002", "CartoMap M2", "Cartographie de la parcelle",
     TypeTache::Cartographie, false, "Je prepare la cartographie"},
    {"Gamma", "D003", "TerraReach R3", "Zones difficiles d'acces",
     TypeTache::Verification, false, "Je verifie la zone assignee"},
    {"Delta", "D004", "LinkHub C1", "Coordination et transmission",
     std::nullopt, true, "Je coordonne les informations"},
};
} // namespace

Simulation::Simulation(unsigned graine)
    : carte(), reseau(graine + 100), lancementAuto(NOMBRE_DRONES, false), generateur(graine)
{
    // TD7 : les taches de l'equipe, une par lieu.
    auto ajouterTaches = [&](TypeTache type, const std::vector<Case>& lieux) {
        for (const Case& lieu : lieux)
        {
            Tache tache;
            tache.identifiant = static_cast<int>(taches.size()) + 1;
            tache.type = type;
            tache.zone = lieu;
            taches.push_back(tache);
        }
    };
    ajouterTaches(TypeTache::Observation, carte.getZonesAgricoles());
    ajouterTaches(TypeTache::Cartographie, carte.getPointsCartographie());
    ajouterTaches(TypeTache::Verification, carte.getZonesDifficiles());

    // La station au sol (base) est le premier noeud du reseau.
    const Case base0 = carte.getBase();
    reseau.enregistrer(IDENTIFIANT_BASE, {static_cast<float>(base0.x), static_cast<float>(base0.y)});

    const std::vector<Case>& bases = carte.getBases();
    for (std::size_t i = 0; i < NOMBRE_DRONES; ++i)
    {
        const Case base = i < bases.size() ? bases[i] : carte.getBase();
        Capacites capacites;
        capacites.specialite = EQUIPE[i].specialite;
        capacites.coordinateur = EQUIPE[i].coordinateur;
        capacites.annonce = EQUIPE[i].annonce;
        agents.push_back(std::make_unique<AgentDrone>(EQUIPE[i].nom, EQUIPE[i].identifiant,
                                                      EQUIPE[i].modele, EQUIPE[i].role, capacites,
                                                      base, graine + 1 + static_cast<unsigned>(i)));
        reseau.enregistrer(EQUIPE[i].identifiant, {static_cast<float>(base.x), static_cast<float>(base.y)});
        // TD9 : la plateforme centrale enregistre chaque drone de la societe.
        plateforme.enregistrerDrone(EQUIPE[i].identifiant, EQUIPE[i].nom, EQUIPE[i].modele);
    }
    journaliser("4 drones poses sur leurs plateformes. Tab : choisir, D : demarrer.");
}

// -----------------------------------------------------------------------------
// Boucle de simulation
// -----------------------------------------------------------------------------
void Simulation::mettreAJour(float deltaTemps)
{
    if (deltaTemps <= 0.0f)
        return;
    temps += deltaTemps;

    // 1) Physique. Les drones sont mis a jour l'un apres l'autre : chacun
    //    connait les cases deja reservees par les precedents (pas de collision).
    for (std::size_t i = 0; i < agents.size(); ++i)
    {
        AgentDrone& agent = *agents[i];
        agent.getDrone().definirCasesBloquees(casesOccupeesParAutres(i));
        agent.getDrone().mettreAJour(deltaTemps);
        agent.observer(deltaTemps);
    }

    // 2) Communication (TD6).
    communiquer();

    // 3) Scenario d'equipe (J), puis organisation des taches (TD7) :
    //    avancement des taches, taches abandonnees, appel d'offres.
    gererLancementsAuto();
    synchroniserAttributions();
    for (const auto& agent : agents)
        if (agent->getDrone().getEtat() == EtatDrone::EnMission && !agent->estEnAttenteReseau())
            gererMission(*agent, deltaTemps);
    if (repartitionDemandee || temps - derniereRepartition >= PERIODE_REPARTITION)
        repartirTaches();

    // 4) Attente, decisions et journal, pour chaque agent.
    for (std::size_t i = 0; i < agents.size(); ++i)
    {
        AgentDrone& agent = *agents[i];
        gererAttente(i, deltaTemps);
        appliquerRegles(agent);

        // Chaque changement d'etat est inscrit au journal (transitions visibles).
        EtatDrone ancien, nouveau;
        if (agent.etatAChange(ancien, nouveau))
        {
            if (nouveau == EtatDrone::Defaut && agent.getDrone().getBatterie() <= 0.0f)
                journaliser(agent, "Batterie vide : descente d'urgence automatique.");
            if (nouveau == EtatDrone::Defaut)
                plateforme.signalerAlerte(TypeAlerte::Defaut, agent.getIdentifiant(),
                                          "drone en defaut", temps);
            journaliser(agent, "Etat : " + Drone::nomEtat(ancien) + " -> " + Drone::nomEtat(nouveau));
        }
    }

    // 5) TD9 : la plateforme tient a jour sa table des drones.
    for (const auto& agent : agents)
        plateforme.mettreAJourDrone(agent->getIdentifiant(), agent->getDrone().getEtat(),
                                    agent->getDrone().getBatterie(), estDisponible(*agent));
}

// TD9 : un drone est disponible s'il peut recevoir une mission maintenant :
// en vol ou au repos, sans tache, sans panne, liaison et batterie correctes.
// Le coordinateur en poste n'est pas disponible (il coordonne).
bool Simulation::estDisponible(const AgentDrone& agent) const
{
    const Drone& drone = agent.getDrone();
    const EtatDrone etat = drone.getEtat();
    if (etat != EtatDrone::Repos && etat != EtatDrone::EnVol && etat != EtatDrone::EnMission)
        return false;
    if (etat == EtatDrone::EnMission && agent.estCoordinateur())
        return false;
    return !agent.getTacheCourante() && agent.getCapteurs().getCapteursDefaillants().empty()
           && !agent.connexionPerdue(temps) && !agent.estEnAttenteReseau()
           && drone.getBatterie() > Drone::SEUIL_BATTERIE_FAIBLE;
}

// -----------------------------------------------------------------------------
// Selection du drone commande
// -----------------------------------------------------------------------------
bool Simulation::selectionner(std::size_t indice)
{
    if (indice >= agents.size())
        return false;
    selection = indice;
    return true;
}

void Simulation::selectionnerSuivant()
{
    selection = (selection + 1) % agents.size();
}

// -----------------------------------------------------------------------------
// Plusieurs drones : occupation des cases
// -----------------------------------------------------------------------------
std::vector<Case> Simulation::casesOccupeesParAutres(std::size_t indice) const
{
    // Seuls les drones en l'air comptent : un drone pose sur sa plateforme
    // est survole sans risque a 30 m.
    std::vector<Case> cases;
    for (std::size_t j = 0; j < agents.size(); ++j)
    {
        const Drone& autre = agents[j]->getDrone();
        if (j == indice || autre.getAltitude() <= 0.0f)
            continue;
        for (const Case& c : autre.getCasesOccupees())
            cases.push_back(c);
    }
    return cases;
}

const AgentDrone* Simulation::droneEnLAir(Case c, const AgentDrone* saufLui) const
{
    for (const auto& agent : agents)
    {
        if (agent.get() == saufLui || agent->getDrone().getAltitude() <= 0.0f)
            continue;
        const std::vector<Case> cases = agent->getDrone().getCasesOccupees();
        if (std::find(cases.begin(), cases.end(), c) != cases.end())
            return agent.get();
    }
    return nullptr;
}

const AgentDrone* Simulation::droneAuSol(Case c, const AgentDrone* saufLui) const
{
    for (const auto& agent : agents)
        if (agent.get() != saufLui && agent->getDrone().getAltitude() <= 0.0f
            && agent->getDrone().getCase() == c)
            return agent.get();
    return nullptr;
}

const AgentDrone* Simulation::proprietaireBase(Case c) const
{
    for (const auto& agent : agents)
        if (agent->getBase() == c)
            return agent.get();
    return nullptr;
}

// -----------------------------------------------------------------------------
// Energie et decisions (TD2 exercice 3, TD5, TD8 niveau 1)
// -----------------------------------------------------------------------------
float Simulation::coutTrajet(int nombreCases) const
{
    const float duree = static_cast<float>(nombreCases) / Drone::VITESSE_MAX;
    return duree * (Drone::CONSO_STATIONNAIRE + Drone::CONSO_DEPLACEMENT);
}

float Simulation::besoinRetourDepuis(const AgentDrone& agent, Case depart) const
{
    const int distance = carte.distance(depart, agent.getBase());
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
    return besoinRetourDepuis(actif(), actif().getDrone().getCase());
}

// L'agent decide a partir de ses mesures ; la Simulation execute la decision.
void Simulation::appliquerRegles(AgentDrone& agent)
{
    for (const std::string& nom : agent.nouvellesPannes())
    {
        journaliser(agent, "Capteur " + nom + " DEFAILLANT : mesure indisponible.");
        plateforme.signalerAlerte(TypeAlerte::CapteurEnPanne, agent.getIdentifiant(),
                                  "capteur " + nom + " defaillant", temps);
    }

    const Decision decision =
        agent.decider(besoinRetourDepuis(agent, agent.getDrone().getCase()), temps);

    // TD9 : la plateforme est prevenue des situations anormales.
    if (decision.type == TypeDecision::Surchauffe)
        plateforme.signalerAlerte(TypeAlerte::Surchauffe, agent.getIdentifiant(), decision.raison, temps);
    else if (decision.type == TypeDecision::BatterieFaible)
        plateforme.signalerAlerte(TypeAlerte::BatterieFaible, agent.getIdentifiant(), decision.raison, temps);
    else if (decision.type == TypeDecision::ConnexionPerdue && !agent.estEnAttenteReseau())
        plateforme.signalerAlerte(TypeAlerte::ConnexionPerdue, agent.getIdentifiant(),
                                  "plus aucun message depuis " + std::to_string(static_cast<int>(AgentDrone::DELAI_CONNEXION)) + " s",
                                  temps);

    // Procedure de securite en cas de perte de connexion (TD6 exercice 3) :
    //  1) mission suspendue, vol stationnaire ;
    //  2) si la liaison revient : reprise de la mission ;
    //  3) sinon, apres ATTENTE_RECONNEXION secondes : retour a la base.
    if (decision.type == TypeDecision::ConnexionPerdue)
    {
        if (!agent.estEnAttenteReseau())
        {
            agent.commencerAttenteReseau(temps);
            agent.getDrone().viderChemin();
            agent.annulerTache();   // la tache sera redistribuee (reorganisation)
            journaliser(agent, "CONNEXION PERDUE : mission suspendue, vol stationnaire.");
        }
        else if (temps - agent.getDebutAttenteReseau() >= AgentDrone::ATTENTE_RECONNEXION)
        {
            agent.terminerAttenteReseau();
            lancerRetour(agent, "Connexion toujours perdue : procedure de securite, retour a la base");
        }
        return;
    }

    if (agent.estEnAttenteReseau())
    {
        agent.terminerAttenteReseau();
        if (decision.type == TypeDecision::Aucune)
            journaliser(agent, "connexion retablie : reprise de la mission.");
    }
    if (decision.type != TypeDecision::Aucune)
        lancerRetour(agent, decision.raison);
}

// -----------------------------------------------------------------------------
// Communication (TD6)
// -----------------------------------------------------------------------------
std::string Simulation::nomDe(const std::string& identifiant) const
{
    if (identifiant == IDENTIFIANT_BASE)
        return "la base";
    for (const auto& agent : agents)
        if (agent->getIdentifiant() == identifiant)
            return agent->getNom();
    return identifiant;
}

bool Simulation::envoyerMessage(const std::string& emetteur, const std::string& destinataire,
                                TypeMessage type, const std::string& contenu)
{
    Message message;
    message.emetteur = emetteur;
    message.destinataire = destinataire;
    message.type = type;
    message.contenu = contenu;
    return reseau.envoyer(message, temps);
}

void Simulation::communiquer()
{
    // Position et etat de chaque noeud (portee radio, drone eteint).
    for (const auto& agent : agents)
    {
        const Drone& drone = agent->getDrone();
        reseau.definirNoeud(agent->getIdentifiant(), drone.getPositionAffichee(),
                            drone.getEtat() != EtatDrone::Eteint);
    }

    // Balise de la base : "je suis la", diffusee a tous les drones allumes.
    if (temps - derniereBalise >= PERIODE_BALISE)
    {
        derniereBalise = temps;
        envoyerMessage(IDENTIFIANT_BASE, DESTINATAIRE_TOUS, TypeMessage::Presence, "BALISE");
    }

    reseau.mettreAJour(temps);

    // La base (plateforme centrale, TD9) recoit les rapports de mission
    // (TD8 : transmettre le resultat). Seuls les messages ARRIVES comptent.
    for (const Message& message : reseau.relever(IDENTIFIANT_BASE))
        plateforme.recevoirRapport(message, temps);

    // Chaque agent lit sa boite de reception.
    for (const auto& agent : agents)
        for (const Message& message : agent->communiquer(reseau, temps))
            traiterMessage(*agent, message);

    // Demandes restees sans reponse.
    for (auto it = demandes.begin(); it != demandes.end();)
    {
        if (temps - it->instant >= DELAI_REPONSE)
        {
            journaliser(nomDe(it->demandeur) + " : pas de reponse de " + nomDe(it->destinataire)
                        + " (delai depasse).");
            it = demandes.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void Simulation::traiterMessage(AgentDrone& agent, const Message& message)
{
    const std::string emetteur = nomDe(message.emetteur);
    switch (message.type)
    {
    case TypeMessage::Demande:
        journaliser(agent, "demande de " + emetteur + " recue, reponse envoyee.");
        break;
    case TypeMessage::Reponse:
    {
        journaliser(agent, "reponse de " + emetteur + " : " + message.contenu);
        const auto it = std::find_if(demandes.begin(), demandes.end(), [&](const DemandeEnCours& d) {
            return d.demandeur == agent.getIdentifiant() && d.destinataire == message.emetteur;
        });
        if (it != demandes.end())
            demandes.erase(it);
        break;
    }
    case TypeMessage::Alerte:
        journaliser(agent, "alerte recue de " + emetteur + " : " + message.contenu);
        break;
    case TypeMessage::Information:
        // Annonces de role, taches attribuees, reorganisation (TD7) : deja
        // inscrites au journal par l'emetteur, on ne les repete pas a chaque
        // reception (le journal ne garde que quelques lignes).
        break;
    default:
        journaliser(agent, "message de " + emetteur + " : " + message.contenu);
        break;
    }
}

bool Simulation::demanderStatut()
{
    AgentDrone& agent = actif();
    if (agent.getDrone().getEtat() == EtatDrone::Eteint)
    {
        refuser("demarrer le drone (D) avant de communiquer.");
        return false;
    }
    // Destinataire : le prochain drone allume.
    for (std::size_t pas = 1; pas < agents.size(); ++pas)
    {
        const AgentDrone& autre = *agents[(selection + pas) % agents.size()];
        if (autre.getDrone().getEtat() == EtatDrone::Eteint)
            continue;
        agent.envoyer(reseau, autre.getIdentifiant(), TypeMessage::Demande, DEMANDE_STATUT, temps);
        demandes.push_back({agent.getIdentifiant(), autre.getIdentifiant(), temps});
        journaliser(agent, "-> " + autre.getNom() + " : " + DEMANDE_STATUT);
        return true;
    }
    refuser("aucun autre drone allume a interroger.");
    return false;
}

void Simulation::basculerReseau()
{
    reseau.definirDisponible(!reseau.estDisponible());
    journaliser(reseau.estDisponible() ? "RESEAU RETABLI." : "RESEAU EN PANNE : plus aucun message ne passe.");
    if (!reseau.estDisponible())
        plateforme.signalerAlerte(TypeAlerte::PanneReseau, "", "plus aucun message ne passe", temps);
}

// TD9 : la base de donnees de la plateforme, exportee en fichiers CSV.
bool Simulation::exporterDonnees(const std::string& dossier, bool annoncer)
{
    std::string erreur;
    if (!plateforme.exporterCSV(dossier, erreur))
    {
        journaliser("Sauvegarde impossible : " + erreur + ".");
        return false;
    }
    if (annoncer)
        journaliser("Donnees exportees dans " + dossier + "/ (drones, missions, rapports, alertes, historique).");
    return true;
}

// -----------------------------------------------------------------------------
// Recherche d'itineraire (TD8, exercice 2)
// -----------------------------------------------------------------------------
std::optional<std::vector<Case>> Simulation::chercherChemin(Case depart, Case arrivee,
                                                            const std::vector<Case>& aEviter) const
{
    return carte.rechercher(algorithme, depart, arrivee, aEviter).chemin;
}

void Simulation::basculerAlgorithme()
{
    algorithme = algorithme == Algorithme::BFS ? Algorithme::AEtoile : Algorithme::BFS;
    journaliser(algorithme == Algorithme::AEtoile
                    ? "Itineraires calcules avec A* (heuristique de Manhattan)."
                    : "Itineraires calcules avec BFS (parcours en largeur).");
}

void Simulation::lancerRetour(AgentDrone& agent, const std::string& raison)
{
    Drone& drone = agent.getDrone();
    const auto chemin = chercherChemin(drone.getCase(), agent.getBase());
    const std::vector<Case> trajet = chemin ? *chemin : std::vector<Case>{};
    if (drone.commencerRetour(trajet))
    {
        agent.annulerTache();
        journaliser(agent, raison + " (" + std::to_string(trajet.size()) + " cases)");
    }
}

// Un drone bloque depuis trop longtemps par un autre cherche un detour.
void Simulation::gererAttente(std::size_t indice, float deltaTemps)
{
    AgentDrone& agent = *agents[indice];
    agent.suivreAttente(deltaTemps);
    if (!agent.attenteTropLongue())
        return;
    agent.reinitialiserAttente();

    Drone& drone = agent.getDrone();
    const std::vector<Case> occupees = casesOccupeesParAutres(indice);
    switch (drone.getEtat())
    {
    case EtatDrone::EnVol:
        drone.viderChemin();
        journaliser(agent, "case occupee par un autre drone : etape annulee.");
        break;
    case EtatDrone::EnMission:
    case EtatDrone::Retour:
    {
        const std::optional<Case> destination = drone.getEtat() == EtatDrone::Retour
                                                    ? std::optional<Case>(agent.getBase())
                                                    : destinationMission(agent);
        if (!destination)
            break;
        const auto detour = chercherChemin(drone.getCase(), *destination, occupees);
        if (detour && !detour->empty())
        {
            drone.definirChemin(*detour);
            journaliser(agent, "passage bloque : detour par un autre chemin.");
        }
        else if (drone.getEtat() == EtatDrone::EnMission)
        {
            // Lieu inaccessible pour l'instant : la tache retourne a l'appel
            // d'offres, l'agent en recevra une autre.
            drone.viderChemin();
            libererTache(agent);
        }
        break;
    }
    default:
        break;
    }
}

// -----------------------------------------------------------------------------
// Organisation de l'equipe (TD7) : taches et appel d'offres
// -----------------------------------------------------------------------------
Tache* Simulation::trouverTache(int identifiant)
{
    for (Tache& tache : taches)
        if (tache.identifiant == identifiant)
            return &tache;
    return nullptr;
}

// Une tache est "a faire" si personne ne s'en charge et si elle n'a pas ete
// realisee recemment (surveillance continue : elle expire apres le delai).
bool Simulation::tacheAFaire(const Tache& tache) const
{
    if (!tache.agentAttribue.empty())
        return false;
    return tache.derniereRealisation < 0.0f
           || temps - tache.derniereRealisation >= DELAI_REOBSERVATION;
}

std::string Simulation::getCoordinateur() const
{
    // Delta coordonne s'il est en mission et joignable ; sinon la base prend le relais.
    for (const auto& agent : agents)
        if (agent->estCoordinateur() && agent->getDrone().getEtat() == EtatDrone::EnMission
            && !agent->estEnAttenteReseau() && !agent->connexionPerdue(temps))
            return agent->getIdentifiant();
    return IDENTIFIANT_BASE;
}

std::optional<Case> Simulation::destinationMission(const AgentDrone& agent) const
{
    if (agent.estCoordinateur())
        return carte.getPointRelais();
    return agent.getZoneCible();
}

// Fin normale d'une tache (ou lieu inaccessible) : elle n'est plus attribuee.
void Simulation::libererTache(AgentDrone& agent)
{
    if (const auto& tache = agent.getTacheCourante())
        if (Tache* t = trouverTache(tache->identifiant))
        {
            // Mission deja terminee : sans effet ; lieu inaccessible : abandonnee.
            plateforme.abandonnerMission(t->mission, temps);
            t->agentAttribue.clear();
            t->mission.clear();
        }
    agent.annulerTache();
    repartitionDemandee = true;
}

// Taches abandonnees : l'agent qui en etait charge ne l'a plus (retour,
// defaut, connexion perdue...). Le coordinateur annonce la reorganisation et
// la tache retourne a l'appel d'offres (TD7, exercice 4).
void Simulation::synchroniserAttributions()
{
    std::vector<std::string> indisponibles;
    for (Tache& tache : taches)
    {
        if (tache.agentAttribue.empty())
            continue;
        const auto it = std::find_if(agents.begin(), agents.end(), [&](const auto& a) {
            return a->getIdentifiant() == tache.agentAttribue;
        });
        const bool toujoursChargee = it != agents.end() && (*it)->getTacheCourante()
                                     && (*it)->getTacheCourante()->identifiant == tache.identifiant;
        if (toujoursChargee)
            continue;

        if (std::find(indisponibles.begin(), indisponibles.end(), tache.agentAttribue)
            == indisponibles.end())
            indisponibles.push_back(tache.agentAttribue);
        tache.agentAttribue.clear();
        plateforme.abandonnerMission(tache.mission, temps);
        tache.mission.clear();
        aReorganiser.push_back(tache.identifiant);
        repartitionDemandee = true;
    }

    const std::string coordinateur = getCoordinateur();
    for (const std::string& identifiant : indisponibles)
    {
        const std::string message = nomDe(identifiant) + " indisponible : reorganisation";
        envoyerMessage(coordinateur, DESTINATAIRE_TOUS, TypeMessage::Information, message);
        journaliser(nomDe(coordinateur) + " -> TOUS : " + message + ".");
    }
}

void Simulation::attribuer(AgentDrone& agent, Tache& tache, const std::vector<Case>& chemin)
{
    tache.agentAttribue = agent.getIdentifiant();
    // TD9 : la plateforme enregistre la mission affectee.
    tache.mission = plateforme.affecterMission(tache, agent.getIdentifiant(), temps);
    agent.attribuerTache(tache);
    agent.getDrone().definirChemin(chemin);

    // Le coordinateur notifie l'agent retenu.
    const std::string coordinateur = getCoordinateur();
    envoyerMessage(coordinateur, agent.getIdentifiant(), TypeMessage::Information,
                   "TACHE : " + decrireTache(tache));
    journaliser(nomDe(coordinateur) + " -> " + agent.getNom() + " : " + decrireTache(tache) + ".");
}

// Appel d'offres (Contract Net) : pour chaque couple (agent disponible,
// tache a faire), l'agent calcule son offre. On retient la meilleure offre
// de toutes, on l'attribue, puis on recommence avec ceux qui restent.
void Simulation::repartirTaches()
{
    derniereRepartition = temps;
    repartitionDemandee = false;

    struct Candidat
    {
        AgentDrone* agent;
        Tache* tache;
        Offre offre;
        std::vector<Case> chemin;
    };

    std::vector<AgentDrone*> disponibles;
    for (const auto& agent : agents)
        if (agent->estDisponible(temps))
            disponibles.push_back(agent.get());
    if (disponibles.empty())
        return;

    // Toutes les offres possibles.
    std::vector<Candidat> candidats;
    std::vector<AgentDrone*> batterieInsuffisante;   // aucune tache a sa portee
    for (AgentDrone* agent : disponibles)
    {
        bool tacheTropLoin = false;
        bool aUneOffre = false;
        for (Tache& tache : taches)
        {
            if (!tacheAFaire(tache) || droneEnLAir(tache.zone, agent))
                continue;
            const auto trajet = chercherChemin(agent->getDrone().getCase(), tache.zone);
            if (!trajet)
                continue;
            // Aller + travail sur place + retour a la base.
            const int distance = static_cast<int>(trajet->size());
            const float besoin = coutTrajet(distance)
                                 + dureeTache(tache.type) * Drone::CONSO_STATIONNAIRE
                                 + besoinRetourDepuis(*agent, tache.zone);
            const std::optional<Offre> offre = agent->proposer(tache, distance, besoin, temps);
            if (!offre)
            {
                tacheTropLoin = true;
                continue;
            }
            aUneOffre = true;
            candidats.push_back({agent, &tache, *offre, *trajet});
        }
        if (tacheTropLoin && !aUneOffre)
            batterieInsuffisante.push_back(agent);
    }

    // Attribution gloutonne : la meilleure offre d'abord.
    std::vector<AgentDrone*> servis;
    while (!candidats.empty())
    {
        const auto meilleur = std::min_element(candidats.begin(), candidats.end(),
                                               [](const Candidat& a, const Candidat& b) {
                                                   return a.offre.cout < b.offre.cout;
                                               });
        const Candidat retenu = *meilleur;

        // Tache abandonnee par un autre : on montre les offres au journal.
        const auto reorg = std::find(aReorganiser.begin(), aReorganiser.end(),
                                     retenu.tache->identifiant);
        if (reorg != aReorganiser.end())
        {
            for (const Candidat& c : candidats)
                if (c.tache == retenu.tache)
                {
                    char texte[96];
                    std::snprintf(texte, sizeof(texte), "propose : %s, cout %.1f",
                                  decrireTache(*c.tache).c_str(), c.offre.cout);
                    journaliser(*c.agent, texte);
                }
            aReorganiser.erase(reorg);
        }

        attribuer(*retenu.agent, *retenu.tache, retenu.chemin);
        servis.push_back(retenu.agent);
        candidats.erase(std::remove_if(candidats.begin(), candidats.end(),
                                       [&](const Candidat& c) {
                                           return c.agent == retenu.agent || c.tache == retenu.tache;
                                       }),
                        candidats.end());
    }

    // Les agents restes sans tache.
    for (AgentDrone* agent : disponibles)
    {
        if (std::find(servis.begin(), servis.end(), agent) != servis.end())
            continue;
        if (std::find(batterieInsuffisante.begin(), batterieInsuffisante.end(), agent)
            != batterieInsuffisante.end())
        {
            lancerRetour(*agent, "Batterie insuffisante pour la tache suivante : retour anticipe");
            plateforme.signalerAlerte(TypeAlerte::BatterieFaible, agent->getIdentifiant(),
                                      "batterie insuffisante pour une nouvelle tache", temps);
        }
        else if (!agent->estEnVeille())
        {
            // Surveillance continue : tout est a jour (ou pris par les autres).
            // L'agent attend en vol stationnaire qu'une tache expire.
            agent->definirVeille(true);
            journaliser(*agent, "toutes les taches sont a jour : veille en vol stationnaire.");
        }
    }
}

void Simulation::gererMission(AgentDrone& agent, float deltaTemps)
{
    Drone& drone = agent.getDrone();
    if (drone.estEnDeplacement())
        return;

    // Le coordinateur rejoint le point relais et y reste.
    if (agent.estCoordinateur())
    {
        const Case relais = carte.getPointRelais();
        if (drone.getCase() != relais && drone.getChemin().empty())
        {
            const auto chemin = chercherChemin(drone.getCase(), relais);
            if (chemin)
                drone.definirChemin(*chemin);
        }
        return;
    }

    switch (agent.executerMission(deltaTemps))
    {
    case AvancementMission::EnRoute:
        // Chemin perdu en route (ex. apres une attente) : on le recalcule.
        if (drone.getChemin().empty())
        {
            const auto chemin = chercherChemin(drone.getCase(), *agent.getZoneCible());
            if (chemin)
                drone.definirChemin(*chemin);
            else
                libererTache(agent);
        }
        return;
    case AvancementMission::Observation:
    case AvancementMission::SansZone:
        return;
    case AvancementMission::DebutObservation:
        journaliser(agent, decrireTache(*agent.getTacheCourante()) + "...");
        return;
    case AvancementMission::ObservationTerminee:
        break;
    }

    // Tache accomplie.
    const Tache tache = *agent.getTacheCourante();
    if (Tache* t = trouverTache(tache.identifiant))
        t->derniereRealisation = temps;
    historique.push_back({tache.identifiant, tache.type, tache.zone, agent.getIdentifiant(), temps});
    plateforme.terminerMission(tache.mission, temps);
    // Rapport de mission : "M012 : resultat", transmis a la base par le reseau.
    auto envoyerRapport = [&](const std::string& resultat) {
        agent.envoyer(reseau, IDENTIFIANT_BASE, TypeMessage::Information,
                      PlateformeCentrale::contenuRapport(tache.mission, resultat), temps);
    };

    if (tache.type == TypeTache::Observation)
    {
        const Case zone = tache.zone;
        std::uniform_int_distribution<int> tirage(0, 99);
        const bool anomalie = tirage(generateur) < 25;
        observations.push_back({zone, anomalie, temps, agent.getIdentifiant()});
        journaliser(agent, "zone " + texteCase(zone)
                               + (anomalie ? " : ANOMALIE visuelle detectee." : " : culture saine."));

        // Rapport d'observation transmis a la base (TD8 : transmettre le resultat).
        envoyerRapport("zone " + texteCase(zone) + (anomalie ? " : ANOMALIE" : " : saine"));
        // Situation-problème du TD6 : l'information importante est diffusee
        // a tous les autres drones.
        if (anomalie)
        {
            agent.envoyer(reseau, DESTINATAIRE_TOUS, TypeMessage::Alerte,
                          "ANOMALIE zone " + texteCase(zone), temps);
            journaliser(agent, "-> TOUS : ALERTE anomalie zone " + texteCase(zone) + ".");
        }
    }
    else
    {
        journaliser(agent, decrireTache(tache) + " : terminee.");
        envoyerRapport(decrireTache(tache) + " : terminee");
    }
    libererTache(agent);   // l'appel d'offres suivant lui donnera une autre tache
}

float Simulation::getAgeObservation(Case zone) const
{
    // L'historique est chronologique : la derniere observation est la plus recente.
    for (auto it = observations.rbegin(); it != observations.rend(); ++it)
        if (it->zone == zone)
            return temps - it->instant;
    return -1.0f;
}

bool Simulation::estObservee(Case zone) const
{
    const float age = getAgeObservation(zone);
    return age >= 0.0f && age < DELAI_REOBSERVATION;
}

int Simulation::getNombreZonesAJour() const
{
    int nombre = 0;
    for (const Case& zone : carte.getZonesAgricoles())
        if (estObservee(zone))
            ++nombre;
    return nombre;
}

int Simulation::getNombreZones() const
{
    return static_cast<int>(carte.getZonesAgricoles().size());
}

// -----------------------------------------------------------------------------
// Capteurs (TD5)
// -----------------------------------------------------------------------------
bool Simulation::basculerPanneCapteur(const std::string& nom)
{
    AgentDrone& agent = actif();
    ICapteur* capteur = agent.getCapteurs().trouver(nom);
    if (!capteur)
    {
        refuser("capteur " + nom + " inconnu.");
        return false;
    }

    if (!capteur->estDefaillant())
    {
        capteur->simulerPanne();
    }
    else
    {
        if (agent.getDrone().getAltitude() > 0.0f)
        {
            refuser("reparation du capteur possible au sol uniquement.");
            return false;
        }
        capteur->reparer();
        journaliser(agent, "capteur " + nom + " repare.");
    }
    agent.getCapteurs().relever();
    appliquerRegles(agent);
    return true;
}

std::unique_ptr<ICapteur> Simulation::remplacerCapteur(std::unique_ptr<ICapteur> capteur)
{
    std::unique_ptr<ICapteur> ancien = actif().getCapteurs().remplacer(std::move(capteur));
    actif().getCapteurs().relever();
    return ancien;
}

// -----------------------------------------------------------------------------
// Commandes de l'operateur (drone selectionne)
// -----------------------------------------------------------------------------
namespace
{
bool capteurEnPanne(const AgentDrone& agent, std::string& nom)
{
    const std::vector<std::string> pannes = agent.getCapteurs().getCapteursDefaillants();
    if (pannes.empty())
        return false;
    nom = pannes.front();
    return true;
}
} // namespace

bool Simulation::demarrer()
{
    if (actif().getDrone().demarrer())
        return true;
    refuser("demarrage possible uniquement quand le drone est eteint.");
    return false;
}

bool Simulation::arreter()
{
    if (actif().getDrone().arreter())
        return true;
    refuser("arret possible au repos (ou annulation pendant la preparation).");
    return false;
}

bool Simulation::preparer()
{
    Drone& drone = actif().getDrone();
    if (drone.getEtat() == EtatDrone::Repos)
    {
        if (drone.getBatterie() < Drone::BATTERIE_MIN_DECOLLAGE)
        {
            refuser("batterie insuffisante pour preparer un vol (recharger avec C).");
            return false;
        }
        std::string capteur;
        if (capteurEnPanne(actif(), capteur))
        {
            refuser("capteur " + capteur + " en panne : le reparer au sol (K).");
            return false;
        }
    }
    if (drone.preparer())
        return true;
    refuser("preparation possible uniquement au repos.");
    return false;
}

bool Simulation::decoller()
{
    AgentDrone& agent = actif();
    Drone& drone = agent.getDrone();
    if (drone.getEtat() != EtatDrone::Preparation)
    {
        refuser(drone.getEtat() == EtatDrone::Defaut
                    ? "decollage interdit : drone en defaut."
                    : "decollage possible apres la preparation (P).");
        return false;
    }
    std::string capteur;
    if (capteurEnPanne(agent, capteur))
    {
        refuser("capteur " + capteur + " en panne : le reparer au sol (K).");
        return false;
    }
    if (const AgentDrone* autre = droneEnLAir(drone.getCase(), &agent))
    {
        refuser(autre->getNom() + " survole la plateforme : attendre.");
        return false;
    }
    if (!reseau.estDisponible())
    {
        refuser("pas de decollage sans liaison avec la base (reseau en panne).");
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
    AgentDrone& agent = actif();
    Drone& drone = agent.getDrone();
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
    const Case ici = drone.getCase();
    if (!carte.peutAtterrir(ici))
    {
        refuser("atterrissage impossible sur cette case.");
        return false;
    }
    const AgentDrone* proprietaire = proprietaireBase(ici);
    if (proprietaire && proprietaire != &agent)
    {
        refuser("plateforme reservee a " + proprietaire->getNom() + ".");
        return false;
    }
    if (const AgentDrone* autre = droneAuSol(ici, &agent))
    {
        refuser(autre->getNom() + " est pose sur cette case.");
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

    AgentDrone& agent = actif();
    Drone& drone = agent.getDrone();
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
    if (const AgentDrone* autre = droneEnLAir(cible, &agent))
        return refus("case " + texteCase(cible) + " occupee par " + autre->getNom() + ".");

    return drone.ajouterEtape(cible);
}

bool Simulation::lancerMission()
{
    return lancerMissionPour(actif(), true);
}

// Le drone rejoint l'equipe : il annonce son role a tous (TD7, exercice 2),
// puis l'appel d'offres lui attribue une tache (sauf au coordinateur, qui
// rejoint le point relais).
bool Simulation::lancerMissionPour(AgentDrone& agent, bool journaliserRefus)
{
    auto refus = [&](const std::string& message) {
        if (journaliserRefus)
            journaliser(agent, "Refuse : " + message);
        return false;
    };

    Drone& drone = agent.getDrone();
    if (drone.getEtat() != EtatDrone::EnVol || !drone.estStabilise()
        || drone.estEnDeplacement())
        return refus("mission possible en vol stabilise, drone immobile.");
    std::string capteur;
    if (capteurEnPanne(agent, capteur))
        return refus("capteur " + capteur + " en panne : le reparer au sol (K).");
    if (!drone.commencerMission())
        return refus("mission impossible dans l'etat actuel.");

    const std::string& annonce = agent.getCapacites().annonce;
    agent.envoyer(reseau, DESTINATAIRE_TOUS, TypeMessage::Information, annonce, temps);
    journaliser(agent, "mission lancee -> TOUS : \"" + annonce + "\".");

    if (!agent.estCoordinateur())
        repartirTaches();   // premiere tache tout de suite
    return true;
}

// -----------------------------------------------------------------------------
// Scenario d'equipe (touche J) : tout le monde decolle puis part en mission
// -----------------------------------------------------------------------------
void Simulation::lancerScenarioEquipe()
{
    journaliser("Scenario d'equipe : les quatre drones decollent.");
    const std::size_t selectionOperateur = selection;
    for (std::size_t i = 0; i < agents.size(); ++i)
    {
        selection = i;   // les commandes (et leurs refus) concernent ce drone
        Drone& drone = agents[i]->getDrone();
        if (drone.getEtat() == EtatDrone::Eteint)
            demarrer();
        if (drone.getEtat() == EtatDrone::Repos)
            preparer();
        if (drone.getEtat() == EtatDrone::Preparation)
            decoller();
        lancementAuto[i] = drone.getEtat() == EtatDrone::EnVol;
    }
    selection = selectionOperateur;
}

void Simulation::gererLancementsAuto()
{
    for (std::size_t i = 0; i < agents.size(); ++i)
    {
        if (!lancementAuto[i])
            continue;
        const Drone& drone = agents[i]->getDrone();
        if (drone.getEtat() != EtatDrone::EnVol)
        {
            lancementAuto[i] = false;   // defaut, retour... : scenario abandonne pour lui
            continue;
        }
        // Un lancement par seconde au plus : les annonces restent lisibles.
        if (drone.estStabilise() && !drone.estEnDeplacement()
            && temps - dernierLancementAuto >= INTERVALLE_LANCEMENT)
        {
            lancementAuto[i] = false;
            dernierLancementAuto = temps;
            lancerMissionPour(*agents[i], true);
        }
    }
}

bool Simulation::demanderRetour()
{
    const EtatDrone etat = actif().getDrone().getEtat();
    if (etat != EtatDrone::EnVol && etat != EtatDrone::EnMission)
    {
        refuser("retour possible en vol ou en mission.");
        return false;
    }
    lancerRetour(actif(), "Retour a la base demande par l'operateur");
    return true;
}

bool Simulation::recharger()
{
    Drone& drone = actif().getDrone();
    if (drone.getCase() != actif().getBase())
    {
        refuser("recharge possible uniquement sur sa plateforme.");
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
    AgentDrone& agent = actif();
    const bool enVol = agent.getDrone().getAltitude() > 0.0f;
    if (!agent.getDrone().simulerDefaut())
    {
        refuser("defaut impossible : drone eteint ou deja en defaut.");
        return false;
    }
    agent.annulerTache();
    journaliser(agent, enVol ? "DEFAUT simule : descente d'urgence en cours."
                             : "DEFAUT simule au sol.");
    return true;
}

bool Simulation::recupererDrone()
{
    AgentDrone& agent = actif();
    if (agent.getDrone().getEtat() != EtatDrone::Defaut)
    {
        refuser("la recuperation logicielle concerne un drone en defaut.");
        return false;
    }
    if (!agent.getDrone().reinitialiserDefaut(agent.getBase()))
    {
        refuser("attendre la fin de la descente d'urgence.");
        return false;
    }
    instantRecuperation = temps;
    journaliser(agent, "RECUPERATION LOGICIELLE : drone replace sur sa plateforme, eteint.");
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
    // TD9 : l'ecran ne garde que les dernieres lignes ; la plateforme garde
    // l'historique complet des operations.
    plateforme.journaliserOperation(temps, message);
}

void Simulation::journaliser(const AgentDrone& agent, const std::string& message)
{
    journaliser(agent.getNom() + " : " + message);
}

void Simulation::refuser(const std::string& message)
{
    journaliser(actif(), "Refuse : " + message);
}
