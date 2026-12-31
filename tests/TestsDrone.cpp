// =============================================================================
//  TestsDrone.cpp - Tests de la logique du drone, sans interface graphique.
//
//  On n'utilise pas assert() : il est desactive en mode Release (NDEBUG).
//  La macro VERIFIER compte les reussites et les echecs ; le programme
//  renvoie 1 si au moins un test echoue (detecte par ctest).
// =============================================================================
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include <memory>
#include <optional>
#include <vector>

#include "AgentDrone.hpp"
#include "Tache.hpp"

#include "CapteurBatterie.hpp"
#include "CapteurTemperature.hpp"
#include "Carte.hpp"
#include "CentraleCapteurs.hpp"
#include "Drone.hpp"
#include "ICapteur.hpp"
#include "Message.hpp"
#include "PlateformeCentrale.hpp"
#include "Reseau.hpp"
#include "Simulation.hpp"

namespace
{
int nbReussites = 0;
int nbEchecs = 0;

#define VERIFIER(condition, message)                                   \
    do                                                                 \
    {                                                                  \
        if (condition)                                                 \
        {                                                              \
            ++nbReussites;                                             \
        }                                                              \
        else                                                           \
        {                                                              \
            ++nbEchecs;                                                \
            std::cout << "  [ECHEC] " << (message)                     \
                      << "  (" << __FILE__ << ":" << __LINE__ << ")\n"; \
        }                                                              \
    } while (false)

// Etape 1 : verifie seulement que la logique se compile et se lie sans SFML.
void testEtatInitial()
{
    std::cout << "- Etat initial du drone\n";
    Drone drone;
    VERIFIER(drone.getEtat() == EtatDrone::Eteint, "le drone commence eteint");
    VERIFIER(drone.getBatterie() == 100.0f, "la batterie commence a 100 %");
    VERIFIER(drone.getAltitude() == 0.0f, "le drone commence au sol");
}

// -----------------------------------------------------------------------------
// Outils : faire avancer le temps a 60 images/s en controlant la continuite.
// -----------------------------------------------------------------------------
const float DT = 1.0f / 60.0f;

struct Continuite
{
    float sautPosition = 0.0f;
    float sautAltitude = 0.0f;
    float sautCap = 0.0f;
    float batterieMin = 100.0f;
};

template <typename Avancer, typename Condition>
int avancerJusqua(const Drone& drone, Avancer avancer, Condition condition,
                  Continuite& c, int imagesMax = 60 * 120)
{
    int images = 0;
    while (!condition() && images < imagesMax)
    {
        const Point2 p0 = drone.getPositionAffichee();
        const float a0 = drone.getAltitude();
        const float c0 = drone.getCap();
        avancer();
        const Point2 p1 = drone.getPositionAffichee();
        c.sautPosition = std::max(c.sautPosition, std::hypot(p1.x - p0.x, p1.y - p0.y));
        c.sautAltitude = std::max(c.sautAltitude, std::fabs(drone.getAltitude() - a0));
        c.sautCap = std::max(c.sautCap,
                             std::fabs(std::fmod(drone.getCap() - c0 + 540.0f, 360.0f) - 180.0f));
        c.batterieMin = std::min(c.batterieMin, drone.getBatterie());
        ++images;
    }
    return images;
}

void verifierContinuite(const Continuite& c, const char* contexte)
{
    const bool ok = c.sautPosition <= Drone::VITESSE_MAX * DT * 1.01f
                    && c.sautAltitude <= Drone::VITESSE_VERTICALE_MAX * DT * 1.01f
                    && c.sautCap <= Drone::VITESSE_ROTATION * DT * 1.01f;
    VERIFIER(ok, std::string("aucun saut de position, d'altitude ou de cap : ") + contexte);
}

// -----------------------------------------------------------------------------
// Carte (TD3)
// -----------------------------------------------------------------------------
void testCarte()
{
    std::cout << "- Carte 10 x 10 et chemin le plus court (BFS)\n";
    Carte carte;
    VERIFIER(carte.getType(carte.getBase()) == TypeCase::Base, "la base est sur la carte");
    VERIFIER(!carte.estDansLimites({10, 0}) && !carte.estDansLimites({0, -1}), "limites de la carte");
    VERIFIER(!carte.estAccessible({1, 3}), "un obstacle n'est pas accessible");
    VERIFIER(!carte.estAccessible({7, 0}), "une zone interdite n'est pas accessible");

    bool toutesAccessibles = !carte.getZonesAgricoles().empty();
    for (const Case& zone : carte.getZonesAgricoles())
        toutesAccessibles = toutesAccessibles && carte.cheminBFS(carte.getBase(), zone).has_value();
    VERIFIER(toutesAccessibles, "toutes les zones agricoles sont accessibles depuis la base");

    // (0,4) -> (2,4) : l'obstacle (1,4) oblige a faire un detour.
    const auto chemin = carte.cheminBFS({0, 4}, {2, 4});
    VERIFIER(chemin && chemin->size() > 2, "le chemin contourne l'obstacle");
    bool cheminValide = chemin.has_value();
    Case precedente{0, 4};
    if (chemin)
        for (const Case& c : *chemin)
        {
            cheminValide = cheminValide && carte.estAccessible(c)
                           && std::abs(c.x - precedente.x) + std::abs(c.y - precedente.y) == 1;
            precedente = c;
        }
    VERIFIER(cheminValide, "le chemin avance case par case sur des cases autorisees");
}

// -----------------------------------------------------------------------------
// Transitions et decollage / atterrissage progressifs (TD2)
// -----------------------------------------------------------------------------
void testDecollageEtAtterrissageProgressifs()
{
    std::cout << "- Decollage et atterrissage progressifs\n";
    Drone drone;
    Continuite c;
    auto avancer = [&] { drone.mettreAJour(DT); };

    VERIFIER(!drone.decoller(), "pas de decollage depuis ETEINT");
    VERIFIER(!drone.simulerDefaut(), "pas de defaut sur un drone eteint");
    VERIFIER(drone.demarrer() && drone.preparer(), "demarrage puis preparation");
    VERIFIER(drone.arreter() && drone.getEtat() == EtatDrone::Repos, "X annule la preparation");
    VERIFIER(drone.preparer() && drone.decoller(), "decollage depuis PREPARATION");

    avancer();
    VERIFIER(drone.getAltitude() > 0.0f && drone.getAltitude() < 0.5f,
             "apres une image, le drone vient juste de quitter le sol");

    const int imagesMontee = avancerJusqua(drone, avancer, [&] { return drone.estStabilise(); }, c);
    VERIFIER(imagesMontee > 60 * 3, "la montee a 30 m dure plus de 3 secondes");
    VERIFIER(drone.getAltitude() == Drone::ALTITUDE_SECURITE, "arret pile a l'altitude de securite");

    VERIFIER(drone.atterrir() && drone.getEtat() == EtatDrone::Atterrissage, "debut d'atterrissage");
    const int imagesDescente = avancerJusqua(drone, avancer,
                                             [&] { return drone.getEtat() == EtatDrone::Repos; }, c);
    VERIFIER(imagesDescente > 60 * 3, "la descente dure plus de 3 secondes");
    VERIFIER(drone.getAltitude() == 0.0f, "le drone est pose");
    verifierContinuite(c, "decollage / atterrissage");
}

// -----------------------------------------------------------------------------
// Deplacements animes et orientation (TD3)
// -----------------------------------------------------------------------------
void decollerEtStabiliser(Simulation& sim, Continuite& c)
{
    sim.demarrer();
    sim.preparer();
    sim.decoller();
    avancerJusqua(sim.getDrone(), [&] { sim.mettreAJour(DT); },
                  [&] { return sim.getDrone().estStabilise(); }, c);
}

void testDeplacementAnimeEtOrientation()
{
    std::cout << "- Deplacement progressif et orientation du drone\n";
    Simulation sim;
    Continuite c;
    const Drone& drone = sim.getDrone();
    auto avancer = [&] { sim.mettreAJour(DT); };

    VERIFIER(!sim.deplacer(Direction::Nord, false), "pas de deplacement au sol");
    decollerEtStabiliser(sim, c);
    VERIFIER(!sim.deplacer(Direction::Ouest, false), "refus : sortie de la carte");

    VERIFIER(sim.deplacer(Direction::Est), "deplacement vers l'est accepte");
    avancerJusqua(drone, avancer, [&] { return drone.getPositionAffichee().x > 0.45f; }, c);
    VERIFIER(drone.getPositionAffichee().x < 0.6f, "a mi-chemin, le drone est entre deux cases");
    VERIFIER(std::fabs(drone.getCap() - 90.0f) < 0.01f, "le drone est oriente vers l'est");

    const int images = avancerJusqua(drone, avancer, [&] { return !drone.estEnDeplacement(); }, c);
    VERIFIER(drone.getPositionAffichee().x == 1.0f && drone.getPositionX() == 1,
             "arrive exactement au centre de la case (1, 9)");
    VERIFIER(images > 10, "le deplacement d'une case prend du temps");

    VERIFIER(sim.deplacer(Direction::Nord), "deplacement vers le nord accepte");
    avancerJusqua(drone, avancer, [&] { return !drone.estEnDeplacement(); }, c);
    VERIFIER(std::fabs(drone.getCap()) < 0.01f || std::fabs(drone.getCap() - 360.0f) < 0.01f,
             "le drone a pivote vers le nord");
    verifierContinuite(c, "deplacements manuels");
}

// -----------------------------------------------------------------------------
// Retour a la base : trajet suivi case par case, puis atterrissage et recharge
// -----------------------------------------------------------------------------
void testRetourProgressif()
{
    std::cout << "- Retour progressif a la base\n";
    Simulation sim;
    Continuite c;
    const Drone& drone = sim.getDrone();
    auto avancer = [&] { sim.mettreAJour(DT); };

    decollerEtStabiliser(sim, c);
    for (Direction d : {Direction::Nord, Direction::Nord, Direction::Est, Direction::Est})
    {
        sim.deplacer(d);
        avancerJusqua(drone, avancer, [&] { return !drone.estEnDeplacement(); }, c);
    }
    VERIFIER(drone.getPositionX() == 2 && drone.getPositionY() == 7, "drone en (2, 7) avant le retour");

    VERIFIER(sim.demanderRetour() && drone.getEtat() == EtatDrone::Retour, "retour demande");
    const int imagesTrajet = avancerJusqua(drone, avancer,
                                           [&] { return drone.getEtat() != EtatDrone::Retour; }, c);
    VERIFIER(imagesTrajet > 60 * 2, "le trajet de retour dure plus de 2 secondes (pas de teleportation)");
    VERIFIER(drone.getCase() == sim.getCarte().getBase(), "le drone est arrive sur la base");
    VERIFIER(drone.getEtat() == EtatDrone::Atterrissage, "RETOUR -> ATTERRISSAGE");

    avancerJusqua(drone, avancer, [&] { return drone.getEtat() != EtatDrone::Atterrissage; }, c);
    VERIFIER(drone.getEtat() == EtatDrone::Recharge, "ATTERRISSAGE -> RECHARGE apres un retour");
    avancerJusqua(drone, avancer, [&] { return drone.getEtat() != EtatDrone::Recharge; }, c);
    VERIFIER(drone.getEtat() == EtatDrone::Repos && drone.getBatterie() == 100.0f,
             "RECHARGE -> REPOS a 100 %");
    verifierContinuite(c, "retour a la base");
}

// -----------------------------------------------------------------------------
// Defaut : descente d'urgence, meme a 0 % de batterie, puis recuperation
// -----------------------------------------------------------------------------
void testDefautBatterieVide()
{
    std::cout << "- Batterie vide en vol : descente d'urgence et recuperation\n";
    Drone drone("Alpha", "D001", "AgriScan X4", {0, 9});
    Continuite c;
    auto avancer = [&] { drone.mettreAJour(DT); };

    drone.demarrer();
    drone.preparer();
    drone.decoller();
    // Sans Simulation, personne ne commande le retour : le drone vole jusqu'a 0 %.
    avancerJusqua(drone, avancer, [&] { return drone.getEtat() == EtatDrone::Defaut; }, c, 60 * 400);
    VERIFIER(drone.getEtat() == EtatDrone::Defaut, "batterie vide -> DEFAUT");
    VERIFIER(drone.getBatterie() == 0.0f, "la batterie ne devient jamais negative");
    VERIFIER(drone.getAltitude() > 0.0f && drone.estEnDescenteUrgence(), "descente d'urgence en cours");
    VERIFIER(!drone.reinitialiserDefaut({0, 9}), "recuperation refusee tant que le drone est en l'air");

    avancerJusqua(drone, avancer, [&] { return drone.getAltitude() <= 0.0f; }, c);
    VERIFIER(drone.getAltitude() == 0.0f, "le drone se pose malgre 0 % de batterie");
    VERIFIER(c.batterieMin >= 0.0f, "batterie toujours >= 0");
    verifierContinuite(c, "descente d'urgence");

    VERIFIER(drone.reinitialiserDefaut({0, 9}) && drone.getEtat() == EtatDrone::Eteint,
             "recuperation logicielle -> ETEINT");
}

void testDefautPendantDeplacement()
{
    std::cout << "- Defaut pendant un deplacement\n";
    Simulation sim;
    Continuite c;
    const Drone& drone = sim.getDrone();
    auto avancer = [&] { sim.mettreAJour(DT); };

    decollerEtStabiliser(sim, c);
    sim.deplacer(Direction::Nord);
    avancerJusqua(drone, avancer, [&] { return drone.getProgressionSegment() > 0.4f; }, c);
    VERIFIER(sim.simulerDefaut(), "defaut simule en plein deplacement");
    avancerJusqua(drone, avancer, [&] { return drone.getAltitude() <= 0.0f; }, c);
    VERIFIER(drone.getPositionAffichee().y == 8.0f, "le drone termine sa case puis se pose (pas de saut)");
    verifierContinuite(c, "defaut pendant un deplacement");

    VERIFIER(sim.recupererDrone(), "recuperation logicielle acceptee au sol");
    VERIFIER(drone.getCase() == sim.getCarte().getBase() && drone.getEtat() == EtatDrone::Eteint,
             "drone replace sur la base, eteint");
}

// -----------------------------------------------------------------------------
// Mission agricole complete
// -----------------------------------------------------------------------------
void testMissionComplete()
{
    std::cout << "- Mission agricole complete\n";
    Simulation sim;
    Continuite c;
    const Drone& drone = sim.getDrone();
    auto avancer = [&] { sim.mettreAJour(DT); };

    decollerEtStabiliser(sim, c);
    VERIFIER(sim.lancerMission(), "mission lancee");

    // Surveillance continue : le drone ne rentre que lorsque sa batterie
    // ne lui permet plus de continuer (retour anticipe).
    avancerJusqua(drone, avancer,
                  [&] { return drone.getEtat() == EtatDrone::Recharge || drone.getEtat() == EtatDrone::Repos; },
                  c, 60 * 600);
    VERIFIER(drone.getCase() == sim.getCarte().getBase(), "retour a la base en fin de mission");

    std::vector<Case> zonesVues;
    for (const Observation& o : sim.getObservations())
        if (std::find(zonesVues.begin(), zonesVues.end(), o.zone) == zonesVues.end())
            zonesVues.push_back(o.zone);
    VERIFIER(static_cast<int>(zonesVues.size()) == sim.getNombreZones(),
             "toutes les zones agricoles ont ete observees au moins une fois");
    VERIFIER(c.batterieMin > 0.0f, "la batterie n'est jamais tombee a 0");
    verifierContinuite(c, "mission");
}

// -----------------------------------------------------------------------------
// TD5 : capteurs
// -----------------------------------------------------------------------------

// Faux capteur de temperature, utilise uniquement par les tests : il renvoie
// toujours la valeur qu'on lui donne. Il remplace le vrai sans rien modifier
// d'autre dans le programme (modularite demandee par le TD5).
class FauxCapteurTemperature : public ICapteur
{
public:
    explicit FauxCapteurTemperature(double valeurFixe) : valeur(valeurFixe) {}
    double mesurer() override { return valeur; }
    std::string getNom() const override { return CapteurTemperature::NOM; }
    std::string getUnite() const override { return "°C"; }

private:
    double valeur;
};

void testCapteursPolymorphes()
{
    std::cout << "- TD5 : capteurs utilises a travers l'interface ICapteur\n";
    Drone drone;
    std::vector<std::unique_ptr<ICapteur>> capteurs;
    capteurs.push_back(std::make_unique<CapteurBatterie>(drone));
    capteurs.push_back(std::make_unique<CapteurTemperature>(drone));

    // Meme appel, comportements differents selon le type reel (polymorphisme).
    VERIFIER(capteurs[0]->mesurer() == 100.0, "le capteur de batterie mesure 100 %");
    const double t = capteurs[1]->mesurer();
    VERIFIER(std::fabs(t - Drone::TEMPERATURE_AMBIANTE) < 2.0,
             "le capteur de temperature mesure la temperature ambiante (avec bruit)");
    VERIFIER(capteurs[0]->getUnite() == "%" && capteurs[1]->getNom() == "Temperature",
             "chaque capteur decrit son nom et son unite");

    CentraleCapteurs centrale;
    centrale.ajouter(std::make_unique<CapteurBatterie>(drone));
    centrale.ajouter(std::make_unique<CapteurTemperature>(drone));
    centrale.relever();
    VERIFIER(centrale.getMesures().size() == 2 && centrale.getValeur("Batterie").has_value(),
             "la centrale releve tous les capteurs");

    centrale.trouver("Temperature")->simulerPanne();
    centrale.relever();
    VERIFIER(!centrale.getValeur("Temperature").has_value()
                 && centrale.getCapteursDefaillants().size() == 1,
             "un capteur en panne ne fournit plus de mesure valide");

    const auto ancien = centrale.remplacer(std::make_unique<FauxCapteurTemperature>(99.0));
    centrale.relever();
    VERIFIER(ancien != nullptr && centrale.getNombreCapteurs() == 2
                 && centrale.getValeur("Temperature") == 99.0,
             "un capteur se remplace par un autre sans changer la centrale");
}

void testTemperatureMoteurs()
{
    std::cout << "- TD5 : la temperature des moteurs suit l'effort\n";
    Simulation sim;
    Continuite c;
    const Drone& drone = sim.getDrone();
    decollerEtStabiliser(sim, c);
    const float apresMontee = drone.getTemperatureMoteurs();
    VERIFIER(apresMontee > Drone::TEMPERATURE_AMBIANTE + 3.0f, "les moteurs chauffent en vol");
    VERIFIER(apresMontee < Simulation::SEUIL_TEMPERATURE, "pas de surchauffe en vol normal");
}

void testPanneCapteurSuspendMission()
{
    std::cout << "- TD5 : capteur en panne -> mission suspendue, retour\n";
    Simulation sim;
    Continuite c;
    const Drone& drone = sim.getDrone();
    auto avancer = [&] { sim.mettreAJour(DT); };

    decollerEtStabiliser(sim, c);
    VERIFIER(sim.lancerMission(), "mission lancee");
    avancerJusqua(drone, avancer, [&] { return drone.estEnSegment(); }, c);

    VERIFIER(sim.basculerPanneCapteur(CapteurTemperature::NOM), "panne du capteur simulee");
    VERIFIER(drone.getEtat() == EtatDrone::Retour, "la panne suspend la mission : RETOUR");
    VERIFIER(!sim.basculerPanneCapteur(CapteurTemperature::NOM), "pas de reparation en vol");

    avancerJusqua(drone, avancer, [&] { return drone.getAltitude() <= 0.0f; }, c);
    VERIFIER(drone.getCase() == sim.getCarte().getBase(), "le drone est rentre a la base");
    verifierContinuite(c, "retour apres panne de capteur");

    avancerJusqua(drone, avancer, [&] { return drone.getEtat() == EtatDrone::Repos; }, c);
    VERIFIER(!sim.preparer(), "pas de nouveau vol avec un capteur en panne");
    VERIFIER(sim.basculerPanneCapteur(CapteurTemperature::NOM), "reparation au sol");
    VERIFIER(sim.preparer(), "vol de nouveau possible apres reparation");
}

void testSurchauffeDeclencheRetour()
{
    std::cout << "- TD5 : surchauffe mesuree -> retour (faux capteur)\n";
    Simulation sim;
    Continuite c;
    const Drone& drone = sim.getDrone();
    decollerEtStabiliser(sim, c);
    sim.deplacer(Direction::Nord);
    avancerJusqua(drone, [&] { sim.mettreAJour(DT); },
                  [&] { return !drone.estEnDeplacement(); }, c);
    VERIFIER(drone.getEtat() == EtatDrone::EnVol, "vol normal avant la surchauffe");

    // Seul le capteur change : la Simulation n'a pas ete modifiee.
    sim.remplacerCapteur(std::make_unique<FauxCapteurTemperature>(75.0));
    sim.mettreAJour(DT);
    VERIFIER(drone.getEtat() == EtatDrone::Retour, "temperature 75 C -> RETOUR");
}

// -----------------------------------------------------------------------------
// Plusieurs drones : quatre agents sur la meme carte
// -----------------------------------------------------------------------------
void testQuatreDrones()
{
    std::cout << "- Quatre drones sur leurs plateformes, selection\n";
    Simulation sim;
    VERIFIER(sim.getNombreAgents() == 4, "quatre agents");

    bool surLeurBase = true;
    bool basesDistinctes = true;
    bool identifiantsUniques = true;
    for (std::size_t i = 0; i < sim.getNombreAgents(); ++i)
    {
        const AgentDrone& a = sim.getAgent(i);
        surLeurBase = surLeurBase && a.getDrone().getCase() == a.getBase()
                      && sim.getCarte().getType(a.getBase()) == TypeCase::Base
                      && a.getDrone().getEtat() == EtatDrone::Eteint;
        for (std::size_t j = i + 1; j < sim.getNombreAgents(); ++j)
        {
            basesDistinctes = basesDistinctes && a.getBase() != sim.getAgent(j).getBase();
            identifiantsUniques = identifiantsUniques
                                  && a.getIdentifiant() != sim.getAgent(j).getIdentifiant();
        }
    }
    VERIFIER(surLeurBase, "chaque drone est eteint sur sa propre plateforme");
    VERIFIER(basesDistinctes && identifiantsUniques, "plateformes et identifiants distincts");

    VERIFIER(sim.getDrone().getNom() == "Alpha", "Alpha est selectionne par defaut");
    VERIFIER(sim.selectionner(1) && sim.getDrone().getNom() == "Beta", "selection de Beta");
    VERIFIER(!sim.selectionner(9), "selection hors limites refusee");
    VERIFIER(sim.demarrer() && sim.getAgent(1).getDrone().getEtat() == EtatDrone::Repos
                 && sim.getAgent(0).getDrone().getEtat() == EtatDrone::Eteint,
             "la commande ne concerne que le drone selectionne");
    sim.selectionnerSuivant();
    sim.selectionnerSuivant();
    sim.selectionnerSuivant();
    VERIFIER(sim.getIndiceSelection() == 0, "Tab fait le tour des quatre drones");
}

// Fait decoller le drone d'indice i et le laisse monter avec les autres.
void decollerAgent(Simulation& sim, std::size_t i)
{
    sim.selectionner(i);
    sim.demarrer();
    sim.preparer();
    sim.decoller();
}

void attendreStabilisation(Simulation& sim)
{
    for (int image = 0; image < 60 * 20; ++image)
    {
        bool tous = true;
        for (std::size_t i = 0; i < sim.getNombreAgents(); ++i)
        {
            const Drone& d = sim.getAgent(i).getDrone();
            tous = tous && (d.getEtat() != EtatDrone::EnVol || d.estStabilise());
        }
        if (tous)
            return;
        sim.mettreAJour(DT);
    }
}

void testCasesOccupees()
{
    std::cout << "- Plusieurs drones : cases occupees et plateformes\n";
    Simulation sim;
    decollerAgent(sim, 0);   // Alpha (0, 9)
    decollerAgent(sim, 1);   // Beta  (1, 9)
    attendreStabilisation(sim);

    sim.selectionner(0);
    Continuite c;
    VERIFIER(!sim.deplacer(Direction::Est, false), "refus : Beta occupe la case (1, 9)");
    VERIFIER(sim.deplacer(Direction::Nord), "Alpha monte au-dessus de la plateforme de Gamma");
    avancerJusqua(sim.getDrone(), [&] { sim.mettreAJour(DT); },
                  [&] { return !sim.getDrone().estEnDeplacement(); }, c);
    VERIFIER(!sim.atterrir(), "refus : plateforme reservee a Gamma");

    sim.selectionner(2);     // Gamma, sous Alpha
    sim.demarrer();
    sim.preparer();
    VERIFIER(!sim.decoller(), "refus : Alpha survole la plateforme de Gamma");
}

// TD7 : nombre de taches accomplies par un agent (d'un type donne, ou toutes).
int nombreRealisations(const Simulation& sim, const std::string& agent,
                       std::optional<TypeTache> type = std::nullopt)
{
    int n = 0;
    for (const Realisation& r : sim.getHistorique())
        if (r.identifiantDrone == agent && (!type || r.type == *type))
            ++n;
    return n;
}

// Plus de la moitie de ses taches sont de sa specialite.
bool specialisteRespecte(const Simulation& sim, const std::string& agent, TypeTache specialite)
{
    const int total = nombreRealisations(sim, agent);
    return total > 0 && 2 * nombreRealisations(sim, agent, specialite) > total;
}

void testMissionsSimultanees()
{
    std::cout << "- Quatre drones en mission en meme temps\n";
    Simulation sim;
    for (std::size_t i = 0; i < sim.getNombreAgents(); ++i)
        decollerAgent(sim, i);
    attendreStabilisation(sim);

    bool toutesLancees = true;
    for (std::size_t i = 0; i < sim.getNombreAgents(); ++i)
    {
        sim.selectionner(i);
        toutesLancees = toutesLancees && sim.lancerMission();
    }
    VERIFIER(toutesLancees, "les quatre missions sont lancees");

    std::vector<Point2> precedentes;
    for (std::size_t i = 0; i < sim.getNombreAgents(); ++i)
        precedentes.push_back(sim.getAgent(i).getDrone().getPositionAffichee());

    bool collision = false;
    float sautMax = 0.0f;
    bool finies = false;
    for (int image = 0; image < 60 * 400 && !finies; ++image)
    {
        sim.mettreAJour(DT);

        finies = true;
        for (std::size_t i = 0; i < sim.getNombreAgents(); ++i)
        {
            const Drone& a = sim.getAgent(i).getDrone();
            const Point2 p = a.getPositionAffichee();
            sautMax = std::max(sautMax, std::hypot(p.x - precedentes[i].x, p.y - precedentes[i].y));
            precedentes[i] = p;
            finies = finies && a.getAltitude() <= 0.0f
                     && (a.getEtat() == EtatDrone::Recharge || a.getEtat() == EtatDrone::Repos);

            // Deux drones en l'air ne partagent jamais une case.
            for (std::size_t j = i + 1; j < sim.getNombreAgents(); ++j)
            {
                const Drone& b = sim.getAgent(j).getDrone();
                if (a.getAltitude() <= 0.0f || b.getAltitude() <= 0.0f)
                    continue;
                for (const Case& ca : a.getCasesOccupees())
                    for (const Case& cb : b.getCasesOccupees())
                        collision = collision || ca == cb;
            }
        }
    }

    VERIFIER(finies, "les quatre drones sont rentres et poses");
    VERIFIER(!collision, "jamais deux drones en l'air sur la meme case");
    VERIFIER(sautMax <= Drone::VITESSE_MAX * DT * 1.01f, "mouvements continus pour les quatre drones");

    bool chacunChezLui = true;
    for (std::size_t i = 0; i < sim.getNombreAgents(); ++i)
        chacunChezLui = chacunChezLui && sim.getAgent(i).getDrone().getCase() == sim.getAgent(i).getBase();
    VERIFIER(chacunChezLui, "chaque drone s'est pose sur sa propre plateforme");

    // Une zone n'est re-observee qu'apres le delai de surveillance : jamais
    // deux drones sur la meme zone en meme temps.
    const auto& obs = sim.getObservations();
    bool sansDoublon = true;
    std::vector<Case> zonesVues;
    for (std::size_t i = 0; i < obs.size(); ++i)
    {
        if (std::find(zonesVues.begin(), zonesVues.end(), obs[i].zone) == zonesVues.end())
            zonesVues.push_back(obs[i].zone);
        for (std::size_t j = i + 1; j < obs.size(); ++j)
            if (obs[i].zone == obs[j].zone)
                sansDoublon = sansDoublon
                              && obs[j].instant - obs[i].instant >= Simulation::DELAI_REOBSERVATION - 0.01f;
    }
    VERIFIER(static_cast<int>(zonesVues.size()) == sim.getNombreZones(),
             "les 12 zones sont observees");
    VERIFIER(sansDoublon, "une zone n'est re-observee qu'apres le delai de surveillance");

    // TD7 : chaque specialiste a surtout fait sa specialite, le coordinateur rien.
    VERIFIER(specialisteRespecte(sim, "D001", TypeTache::Observation)
                 && specialisteRespecte(sim, "D002", TypeTache::Cartographie)
                 && specialisteRespecte(sim, "D003", TypeTache::Verification),
             "chaque specialiste fait surtout les taches de sa specialite");
    VERIFIER(nombreRealisations(sim, "D004") == 0, "le coordinateur Delta ne prend aucune tache");
}

// Scenario signale par l'utilisateur : Alpha et Beta sont en mission depuis
// longtemps quand Gamma est lance. Ils doivent CONTINUER leur surveillance.
void testRejoindreLaCampagne()
{
    std::cout << "- Un drone lance plus tard rejoint la surveillance en cours\n";
    Simulation sim;
    auto avancer = [&](float secondes) {
        for (int i = 0; i < static_cast<int>(secondes * 60.0f); ++i)
            sim.mettreAJour(DT);
    };

    for (std::size_t i = 0; i < 3; ++i)
    {
        decollerAgent(sim, i);
        avancer(15.0f);   // rythme humain : decollage, puis touche M
        sim.selectionner(i);
        VERIFIER(sim.lancerMission(), "mission lancee pour " + sim.getDrone().getNom());
        avancer(i < 2 ? 15.0f : 5.0f);
    }
    for (std::size_t i = 0; i < 3; ++i)
        VERIFIER(sim.getAgent(i).getDrone().getEtat() == EtatDrone::EnMission,
                 sim.getAgent(i).getNom() + " poursuit sa mission apres le lancement de Gamma");
}

// -----------------------------------------------------------------------------
// TD6 : messages et reseau
// -----------------------------------------------------------------------------
bool journalContient(const Simulation& sim, const std::string& texte)
{
    for (const std::string& ligne : sim.getJournal())
        if (ligne.find(texte) != std::string::npos)
            return true;
    return false;
}

void avancerSimulation(Simulation& sim, float secondes)
{
    for (int i = 0; i < static_cast<int>(secondes * 60.0f); ++i)
        sim.mettreAJour(DT);
}

void testMessagesEtReseau()
{
    std::cout << "- TD6 : message complet, latence, pertes, securite\n";
    Reseau reseau;
    reseau.definirProbabilitePerte(0.0);
    reseau.enregistrer("D001", {0.0f, 0.0f});
    reseau.enregistrer("D002", {1.0f, 0.0f});
    reseau.enregistrer("D003", {2.0f, 0.0f});
    reseau.enregistrer("D004", {20.0f, 0.0f});   // trop loin

    Message m;
    m.emetteur = "D001";
    m.destinataire = "D002";
    m.type = TypeMessage::Information;
    m.contenu = "MISSION TERMINEE";
    VERIFIER(reseau.envoyer(m, 0.0f), "message accepte par le reseau");
    reseau.mettreAJour(0.1f);
    VERIFIER(reseau.relever("D002").empty(), "le message n'arrive pas instantanement");
    reseau.mettreAJour(0.35f);
    const std::vector<Message> recus = reseau.relever("D002");
    VERIFIER(recus.size() == 1, "le message arrive apres la latence");
    if (recus.size() == 1)
    {
        const Message& r = recus[0];
        VERIFIER(r.emetteur == "D001" && r.destinataire == "D002" && r.type == TypeMessage::Information
                     && r.contenu == "MISSION TERMINEE" && r.numeroSequence == 1 && estIntegre(r),
                 "emetteur, destinataire, type, contenu, sequence et controle");
    }

    reseau.envoyer(m, 1.0f);
    reseau.mettreAJour(1.4f);
    const std::vector<Message> second = reseau.relever("D002");
    VERIFIER(second.size() == 1 && second[0].numeroSequence == 2, "les numeros de sequence augmentent");

    Message intrus = m;
    intrus.emetteur = "X999";
    VERIFIER(!reseau.envoyer(intrus, 2.0f), "emetteur inconnu rejete");

    Message modifie = m;
    modifie.numeroSequence = 50;
    modifie.instant = 2.0f;
    signer(modifie);
    modifie.contenu = "FAUX ORDRE";   // modification en route
    reseau.envoyer(modifie, 2.0f);
    reseau.mettreAJour(2.4f);
    VERIFIER(reseau.relever("D002").empty() && reseau.getNombreRejetes() == 2,
             "message modifie detecte et rejete");

    Message diffusion = m;
    diffusion.destinataire = DESTINATAIRE_TOUS;
    diffusion.type = TypeMessage::Alerte;
    reseau.envoyer(diffusion, 3.0f);
    reseau.mettreAJour(3.4f);
    VERIFIER(reseau.relever("D002").size() == 1 && reseau.relever("D003").size() == 1
                 && reseau.relever("D001").empty(),
             "diffusion : chaque autre noeud recoit une copie");
    VERIFIER(reseau.relever("D004").empty(), "noeud hors de portee : message perdu");

    reseau.definirDisponible(false);
    const int perdusAvant = reseau.getNombrePerdus();
    reseau.envoyer(m, 4.0f);
    reseau.mettreAJour(4.4f);
    VERIFIER(reseau.relever("D002").empty() && reseau.getNombrePerdus() == perdusAvant + 1,
             "reseau en panne : message perdu");
}

void testDemandeReponseEtPanneReseau()
{
    std::cout << "- TD6 exercice 3 : demande, reponse, puis panne du reseau\n";
    Simulation sim;
    sim.selectionner(1);
    sim.demarrer();            // Beta allume
    sim.selectionner(0);
    sim.demarrer();            // Alpha allume
    avancerSimulation(sim, 0.5f);

    VERIFIER(sim.demanderStatut(), "Alpha demande son statut a Beta");
    avancerSimulation(sim, 1.0f);
    VERIFIER(journalContient(sim, "Beta : demande de Alpha recue"), "Beta recoit la demande et repond");
    VERIFIER(journalContient(sim, "Alpha : reponse de Beta : AU REPOS"), "Alpha recoit la reponse");

    sim.basculerReseau();
    VERIFIER(!sim.getReseau().estDisponible(), "le reseau devient indisponible");
    sim.demanderStatut();
    avancerSimulation(sim, Simulation::DELAI_REPONSE + 0.5f);
    VERIFIER(journalContient(sim, "Alpha : pas de reponse de Beta (delai depasse)"),
             "sans reseau, Alpha ne recoit plus de reponse");
}

void testAlerteDiffusee()
{
    std::cout << "- TD6 : Alpha transmet une information a Beta et Gamma\n";
    Simulation sim;
    for (std::size_t i = 0; i < 3; ++i)
    {
        sim.selectionner(i);
        sim.demarrer();       // Alpha, Beta, Gamma allumes ; Delta reste eteint
    }
    avancerSimulation(sim, 0.5f);
    VERIFIER(sim.envoyerMessage("D001", DESTINATAIRE_TOUS, TypeMessage::Alerte, "ANOMALIE zone (5, 4)"),
             "envoyerMessage() accepte le message");
    avancerSimulation(sim, 1.0f);
    VERIFIER(journalContient(sim, "Beta : alerte recue de Alpha : ANOMALIE zone (5, 4)")
                 && journalContient(sim, "Gamma : alerte recue de Alpha"),
             "Beta et Gamma recoivent l'alerte");
    VERIFIER(!journalContient(sim, "Delta : alerte"), "Delta, eteint, ne recoit rien");
}

void testConnexionPerdue()
{
    std::cout << "- TD6 : connexion perdue en mission -> procedure de securite\n";
    {
        Simulation sim;
        Continuite c;
        decollerEtStabiliser(sim, c);
        sim.lancerMission();
        avancerSimulation(sim, 2.0f);

        sim.basculerReseau();
        avancerSimulation(sim, AgentDrone::DELAI_CONNEXION + 0.5f);
        VERIFIER(sim.getAgent(0).estEnAttenteReseau()
                     && sim.getDrone().getEtat() == EtatDrone::EnMission,
                 "connexion perdue : mission suspendue, vol stationnaire");
        avancerSimulation(sim, AgentDrone::ATTENTE_RECONNEXION + 0.5f);
        VERIFIER(sim.getDrone().getEtat() == EtatDrone::Retour,
                 "toujours sans liaison apres l'attente : retour a la base");
    }
    {
        Simulation sim;
        Continuite c;
        decollerEtStabiliser(sim, c);
        sim.lancerMission();
        avancerSimulation(sim, 2.0f);

        sim.basculerReseau();
        avancerSimulation(sim, AgentDrone::DELAI_CONNEXION + 1.0f);
        sim.basculerReseau();   // le reseau revient pendant l'attente
        avancerSimulation(sim, 2.0f);
        VERIFIER(!sim.getAgent(0).estEnAttenteReseau()
                     && sim.getDrone().getEtat() == EtatDrone::EnMission,
                 "liaison retablie : la mission reprend");
    }
    {
        Simulation sim;
        sim.demarrer();
        sim.preparer();
        sim.basculerReseau();
        VERIFIER(!sim.decoller(), "pas de decollage sans liaison avec la base");
    }
}

// -----------------------------------------------------------------------------
// TD1, exercice 4 : trois drones
// -----------------------------------------------------------------------------
void testTroisDrones()
{
    std::cout << "- TD1 exercice 4 : trois drones\n";
    Drone droneA("Alpha", "D001");
    Drone droneB("Beta", "D002");
    Drone droneC("Gamma", "D003");
    droneA.afficherInformations();
    droneB.afficherInformations();
    droneC.afficherInformations();
    VERIFIER(droneA.getIdentifiant() != droneB.getIdentifiant()
                 && droneB.getIdentifiant() != droneC.getIdentifiant(),
             "identifiants uniques");
}
// -----------------------------------------------------------------------------
// TD7 : agents, capacites, appel d'offres, reorganisation
// -----------------------------------------------------------------------------
void testOffresDUnAgent()
{
    std::cout << "- TD7 : un agent calcule lui-meme son offre\n";
    Capacites capacites;
    capacites.specialite = TypeTache::Observation;
    AgentDrone alpha("Alpha", "D001", "AgriScan X4", "Observation", capacites, {0, 9}, 7);

    Tache observation;
    observation.identifiant = 1;
    observation.type = TypeTache::Observation;
    observation.zone = {5, 4};
    Tache cartographie = observation;
    cartographie.identifiant = 2;
    cartographie.type = TypeTache::Cartographie;

    VERIFIER(!alpha.proposer(observation, 5, 10.0f, 0.0f), "au sol, pas d'offre (pas en mission)");

    Drone& drone = alpha.getDrone();
    drone.demarrer();
    drone.preparer();
    drone.decoller();
    for (int i = 0; i < 60 * 30 && !drone.estStabilise(); ++i)
        drone.mettreAJour(DT);
    drone.commencerMission();
    VERIFIER(alpha.estDisponible(0.0f), "en mission et sans tache : disponible");

    const auto offreSpecialite = alpha.proposer(observation, 5, 10.0f, 0.0f);
    const auto offreAutre = alpha.proposer(cartographie, 5, 10.0f, 0.0f);
    VERIFIER(offreSpecialite && offreAutre && offreSpecialite->agent == "D001",
             "offres pour les deux taches");
    if (offreSpecialite && offreAutre)
        VERIFIER(offreAutre->cout - offreSpecialite->cout == AgentDrone::PENALITE_HORS_SPECIALITE,
                 "une tache hors specialite coute plus cher");
    VERIFIER(!alpha.proposer(observation, 5, 150.0f, 0.0f),
             "batterie insuffisante pour la tache : pas d'offre");

    alpha.attribuerTache(observation);
    VERIFIER(!alpha.proposer(cartographie, 5, 10.0f, 0.0f), "deja occupe : pas d'offre");
    VERIFIER(alpha.getMission() == "observation zone (5, 4)", "la mission decrit la tache en cours");
    alpha.annulerTache();

    alpha.getCapteurs().trouver(CapteurTemperature::NOM)->simulerPanne();
    alpha.getCapteurs().relever();
    VERIFIER(!alpha.proposer(observation, 5, 10.0f, 0.0f), "capteur en panne : pas d'offre");

    Capacites coordination;
    coordination.coordinateur = true;
    AgentDrone delta("Delta", "D004", "LinkHub C1", "Coordination", coordination, {1, 8}, 8);
    VERIFIER(!delta.estDisponible(0.0f), "le coordinateur ne prend jamais de tache");
}

void testEquipeSpecialisee()
{
    std::cout << "- TD7 : scenario d'equipe, roles et specialites\n";
    Simulation sim;
    sim.lancerScenarioEquipe();

    bool annonces = false;
    bool delegations = false;
    for (int i = 0; i < 60 * 25; ++i)
    {
        sim.mettreAJour(DT);
        annonces = annonces || journalContient(sim, "Beta : mission lancee -> TOUS : \"Je prepare la cartographie\"");
        delegations = delegations || journalContient(sim, "Delta -> Gamma : verification");
    }
    bool tousEnMission = true;
    for (std::size_t i = 0; i < sim.getNombreAgents(); ++i)
        tousEnMission = tousEnMission && sim.getAgent(i).getDrone().getEtat() == EtatDrone::EnMission;
    VERIFIER(tousEnMission, "touche J : les quatre drones partent en mission seuls");
    VERIFIER(annonces, "chaque agent annonce son role a tous");
    VERIFIER(sim.getCoordinateur() == "D004", "Delta coordonne l'equipe");
    VERIFIER(delegations, "Delta attribue une verification a Gamma");

    avancerSimulation(sim, 60.0f);
    const AgentDrone& delta = sim.getAgent(3);
    VERIFIER(delta.getDrone().getCase() == sim.getCarte().getPointRelais()
                 && delta.getMission() == "coordination (relais)",
             "Delta stationne au point relais");
    VERIFIER(nombreRealisations(sim, "D001", TypeTache::Observation) > 0
                 && nombreRealisations(sim, "D002", TypeTache::Cartographie) > 0
                 && nombreRealisations(sim, "D003", TypeTache::Verification) > 0,
             "chacun accomplit des taches de sa specialite");

    // Premiere tache de chaque specialiste : sa specialite.
    const TypeTache attendu[3] = {TypeTache::Observation, TypeTache::Cartographie,
                                  TypeTache::Verification};
    bool premieresOk = true;
    for (int a = 0; a < 3; ++a)
        for (const Realisation& r : sim.getHistorique())
            if (r.identifiantDrone == sim.getAgent(a).getIdentifiant())
            {
                premieresOk = premieresOk && r.type == attendu[a];
                break;
            }
    VERIFIER(premieresOk, "la premiere tache de chacun est sa specialite");

    std::vector<int> faites;
    for (const Realisation& r : sim.getHistorique())
        if (std::find(faites.begin(), faites.end(), r.tache) == faites.end())
            faites.push_back(r.tache);
    VERIFIER(faites.size() == sim.getTaches().size(), "toutes les taches de l'equipe sont accomplies");
}

void testReorganisation()
{
    std::cout << "- TD7 : Alpha indisponible -> reorganisation\n";
    Simulation sim;
    sim.lancerScenarioEquipe();
    avancerSimulation(sim, 25.0f);

    const auto& tache = sim.getAgent(0).getTacheCourante();
    VERIFIER(tache.has_value(), "Alpha a une tache");
    if (!tache)
        return;
    const int abandonnee = tache->identifiant;

    sim.selectionner(0);
    VERIFIER(sim.demanderRetour(), "Alpha rentre a la base");

    bool annonce = false;
    bool offres = false;
    bool reprise = false;
    for (int i = 0; i < 60 * 60 && !reprise; ++i)
    {
        sim.mettreAJour(DT);
        annonce = annonce || journalContient(sim, "Delta -> TOUS : Alpha indisponible : reorganisation");
        offres = offres || journalContient(sim, "propose :");
        for (const Tache& t : sim.getTaches())
            if (t.identifiant == abandonnee && !t.agentAttribue.empty())
                reprise = t.agentAttribue != "D001";
        for (const Realisation& r : sim.getHistorique())
            reprise = reprise || (r.tache == abandonnee && r.identifiantDrone != "D001");
    }
    VERIFIER(annonce, "le coordinateur annonce la reorganisation a tous");
    VERIFIER(offres, "les offres des autres agents sont inscrites au journal");
    VERIFIER(reprise, "la tache d'Alpha est reprise par un autre agent");
}

void testBaseCoordonne()
{
    std::cout << "- TD7 : sans Delta, la base coordonne\n";
    Simulation sim;
    Continuite c;
    decollerEtStabiliser(sim, c);
    VERIFIER(sim.getCoordinateur() == IDENTIFIANT_BASE, "Delta absent : la base coordonne");
    VERIFIER(sim.lancerMission(), "mission d'Alpha lancee");
    VERIFIER(journalContient(sim, "la base -> Alpha : observation"),
             "la base attribue a Alpha une observation");
    VERIFIER(sim.getAgent(0).getMission().rfind("observation zone", 0) == 0,
             "Alpha connait sa mission");
}

// -----------------------------------------------------------------------------
// TD8, exercice 2 : BFS et A*
// -----------------------------------------------------------------------------
bool cheminValide(const Carte& carte, Case depart, Case arrivee, const std::vector<Case>& chemin)
{
    Case precedente = depart;
    for (const Case& c : chemin)
    {
        if (!carte.estAccessible(c) || std::abs(c.x - precedente.x) + std::abs(c.y - precedente.y) != 1)
            return false;
        precedente = c;
    }
    return chemin.empty() ? depart == arrivee : chemin.back() == arrivee;
}

void testAEtoileContreBFS()
{
    std::cout << "- TD8 : A* compare au BFS\n";
    Carte carte;

    // Tous les couples (case accessible, case accessible) de la carte.
    std::vector<Case> cases;
    for (int y = 0; y < Carte::HAUTEUR; ++y)
        for (int x = 0; x < Carte::LARGEUR; ++x)
            if (carte.estAccessible({x, y}))
                cases.push_back({x, y});

    bool memeLongueur = true;
    bool valides = true;
    bool jamaisPlus = true;
    long exploreesBFS = 0;
    long exploreesAEtoile = 0;
    for (const Case& a : cases)
        for (const Case& b : cases)
        {
            const ResultatRecherche bfs = carte.rechercherBFS(a, b);
            const ResultatRecherche etoile = carte.rechercherAEtoile(a, b);
            if (bfs.chemin.has_value() != etoile.chemin.has_value())
            {
                memeLongueur = false;
                continue;
            }
            if (!bfs.chemin)
                continue;
            memeLongueur = memeLongueur && bfs.chemin->size() == etoile.chemin->size();
            valides = valides && cheminValide(carte, a, b, *etoile.chemin);
            jamaisPlus = jamaisPlus && etoile.casesExplorees <= bfs.casesExplorees;
            exploreesBFS += bfs.casesExplorees;
            exploreesAEtoile += etoile.casesExplorees;
        }
    std::cout << "    cases explorees au total : BFS " << exploreesBFS << ", A* " << exploreesAEtoile << '\n';
    VERIFIER(valides, "A* donne des chemins valides (cases voisines et accessibles)");
    VERIFIER(memeLongueur, "A* trouve toujours un chemin aussi court que le BFS");
    VERIFIER(jamaisPlus, "A* n'explore jamais plus de cases que le BFS");
    VERIFIER(2 * exploreesAEtoile < exploreesBFS, "A* explore au moins deux fois moins de cases");

    // Exemple : de la base d'Alpha a la zone agricole du coin nord-est.
    const ResultatRecherche bfs = carte.rechercherBFS({0, 9}, {3, 0});
    const ResultatRecherche etoile = carte.rechercherAEtoile({0, 9}, {3, 0});
    std::cout << "    (0, 9) -> (3, 0) : " << etoile.chemin->size() << " cases, explorees BFS "
              << bfs.casesExplorees << " / A* " << etoile.casesExplorees << '\n';

    VERIFIER(!carte.rechercherAEtoile({0, 9}, {7, 0}).chemin, "A* : zone interdite inaccessible");
    VERIFIER(!carte.rechercherAEtoile({0, 0}, {5, 5}, {{1, 0}, {0, 1}}).chemin,
             "A* respecte les cases a eviter");

    // La simulation utilise l'algorithme choisi (touche A).
    Simulation sim;
    Continuite c;
    sim.basculerAlgorithme();
    VERIFIER(sim.getAlgorithme() == Algorithme::AEtoile, "touche A : passage a A*");
    decollerEtStabiliser(sim, c);
    VERIFIER(sim.lancerMission(), "mission lancee avec A*");
    const auto zone = sim.getZoneCible();
    avancerSimulation(sim, 30.0f);
    VERIFIER(zone && !sim.getHistorique().empty() && sim.getHistorique().front().zone == *zone,
             "avec A*, le drone atteint sa zone et l'observe");
    sim.basculerAlgorithme();
    VERIFIER(sim.getAlgorithme() == Algorithme::BFS, "touche A : retour au BFS");
}

// -----------------------------------------------------------------------------
// TD9 : plateforme centrale, base de donnees, tableau de bord
// -----------------------------------------------------------------------------
void testPlateformeTables()
{
    std::cout << "- TD9 : tables Drone, Mission, Rapport\n";
    PlateformeCentrale p;
    p.enregistrerDrone("D001", "Alpha", "AgriScan X4");
    p.enregistrerDrone("D001", "Alpha", "AgriScan X4");   // deja enregistre
    p.enregistrerDrone("D002", "Beta", "CartoMap M2");
    VERIFIER(p.getNombreDrones() == 2, "deux drones enregistres (pas de doublon)");

    p.mettreAJourDrone("D001", EtatDrone::EnMission, 80.0f, true);
    VERIFIER(p.getNombreDisponibles() == 1 && p.trouverDrone("D001")->batterie == 80.0f,
             "etat, batterie et disponibilite mis a jour");

    Tache t;
    t.identifiant = 1;
    t.zone = {5, 4};
    const std::string m1 = p.affecterMission(t, "D001", 10.0f);
    const std::string m2 = p.affecterMission(t, "D002", 12.0f);
    VERIFIER(m1 == "M001" && m2 == "M002", "missions numerotees M001, M002");
    VERIFIER(p.getNombreMissions(StatutMission::EnCours) == 2, "deux missions en cours");

    p.terminerMission(m1, 20.0f);
    p.abandonnerMission(m2, 21.0f);
    p.abandonnerMission(m1, 22.0f);   // deja terminee : sans effet
    VERIFIER(p.getNombreMissions(StatutMission::Terminee) == 1
                 && p.getNombreMissions(StatutMission::Abandonnee) == 1,
             "statuts termine / abandonne");

    Message rapport;
    rapport.emetteur = "D001";
    rapport.destinataire = IDENTIFIANT_BASE;
    rapport.type = TypeMessage::Information;
    rapport.contenu = PlateformeCentrale::contenuRapport(m1, "zone (5, 4) : ANOMALIE");
    VERIFIER(p.recevoirRapport(rapport, 20.5f), "rapport de mission enregistre");
    Message annonce = rapport;
    annonce.contenu = "Je commence l'observation";
    VERIFIER(!p.recevoirRapport(annonce, 21.0f), "une annonce n'est pas un rapport");
    VERIFIER(p.getRapports().size() == 1 && p.getRapports()[0].mission == "M001"
                 && p.getRapports()[0].drone == "D001",
             "le rapport indique le drone et la mission concernes");
    VERIFIER(p.getNombreAlertes() == 1 && p.getAlertes()[0].type == TypeAlerte::Anomalie,
             "une anomalie dans un rapport declenche une alerte");

    // Analyse : 2 anomalies sur la meme zone -> zone a surveiller.
    const std::string m3 = p.affecterMission(t, "D001", 30.0f);
    rapport.contenu = PlateformeCentrale::contenuRapport(m3, "zone (5, 4) : ANOMALIE");
    p.recevoirRapport(rapport, 35.0f);
    VERIFIER((p.getTauxAnomalies() == 1.0 && p.getZonesASurveiller().size() == 1
              && p.getZonesASurveiller()[0] == Case{5, 4}),
             "analyse : taux d'anomalies et zone a surveiller");

    // Base de donnees : export CSV.
    std::string erreur;
    const std::string dossier = "donnees_test";
    VERIFIER(p.exporterCSV(dossier, erreur), "export CSV reussi");
    std::ifstream missions(dossier + "/missions.csv");
    std::string entete, ligne;
    std::getline(missions, entete);
    std::getline(missions, ligne);
    VERIFIER(entete == "identifiant;type;zone;date;statut;drone;date_fin"
                 && ligne.rfind("M001;observation;", 0) == 0,
             "missions.csv : en-tete et premiere mission");
    missions.close();
    std::filesystem::remove_all(dossier);
}

void testPlateformeEnSimulation()
{
    std::cout << "- TD9 : la plateforme supervise la societe de drones\n";
    Simulation sim;
    const PlateformeCentrale& p = sim.getPlateforme();
    VERIFIER(p.getNombreDrones() == 4, "les quatre drones sont enregistres");

    sim.lancerScenarioEquipe();
    avancerSimulation(sim, 40.0f);
    VERIFIER(p.getNombreMissions(StatutMission::Terminee) > 0
                 && p.getNombreMissions(StatutMission::EnCours) > 0,
             "missions affectees, en cours et terminees");
    VERIFIER(p.getRapports().size() > 0 && p.getRapports().size()
                                                <= static_cast<std::size_t>(p.getNombreMissions(StatutMission::Terminee)),
             "rapports recus pour les missions terminees");
    bool coherents = true;
    for (const FicheRapport& r : p.getRapports())
        for (const FicheMission& m : p.getMissions())
            if (m.identifiant == r.mission)
                coherents = coherents && m.drone == r.drone && m.statut == StatutMission::Terminee;
    VERIFIER(coherents, "chaque rapport vient du drone de sa mission, terminee");
    bool missionsUniques = true;
    for (const Tache& t : sim.getTaches())
        missionsUniques = missionsUniques && (t.agentAttribue.empty() == t.mission.empty());
    VERIFIER(missionsUniques, "chaque tache attribuee a sa mission en cours");

    // Panne du reseau : les rapports n'arrivent plus, une alerte est levee.
    sim.basculerReseau();
    const std::size_t rapportsAvant = p.getRapports().size();
    avancerSimulation(sim, 2.5f);
    VERIFIER(p.getRapports().size() == rapportsAvant, "reseau en panne : aucun rapport recu");
    bool alerteReseau = false;
    for (const Alerte& a : p.getAlertes())
        alerteReseau = alerteReseau || a.type == TypeAlerte::PanneReseau;
    VERIFIER(alerteReseau, "la panne du reseau est une alerte");
    avancerSimulation(sim, AgentDrone::DELAI_CONNEXION + 1.0f);
    bool alerteConnexion = false;
    for (const Alerte& a : p.getAlertes())
        alerteConnexion = alerteConnexion || a.type == TypeAlerte::ConnexionPerdue;
    VERIFIER(alerteConnexion, "connexion perdue signalee a la plateforme");
    VERIFIER(p.getNombreMissions(StatutMission::Abandonnee) > 0,
             "missions des drones sans liaison : abandonnees");
    VERIFIER(p.getHistorique().size() > Simulation::TAILLE_JOURNAL,
             "l'historique garde toutes les operations");
}

} // namespace

int main()
{
    std::cout << "===== TESTS DE LA LOGIQUE DU DRONE =====\n";

    testEtatInitial();
    testCarte();
    testDecollageEtAtterrissageProgressifs();
    testDeplacementAnimeEtOrientation();
    testRetourProgressif();
    testDefautBatterieVide();
    testDefautPendantDeplacement();
    testMissionComplete();
    testTroisDrones();
    testCapteursPolymorphes();
    testTemperatureMoteurs();
    testPanneCapteurSuspendMission();
    testSurchauffeDeclencheRetour();
    testQuatreDrones();
    testCasesOccupees();
    testMissionsSimultanees();
    testRejoindreLaCampagne();
    testMessagesEtReseau();
    testDemandeReponseEtPanneReseau();
    testAlerteDiffusee();
    testConnexionPerdue();
    testOffresDUnAgent();
    testEquipeSpecialisee();
    testReorganisation();
    testBaseCoordonne();
    testAEtoileContreBFS();
    testPlateformeTables();
    testPlateformeEnSimulation();

    std::cout << "\nResultat : " << nbReussites << " reussite(s), "
              << nbEchecs << " echec(s)\n";
    return nbEchecs == 0 ? 0 : 1;
}
