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
#include <iostream>
#include <string>

#include "Carte.hpp"
#include "Drone.hpp"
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
    avancerJusqua(drone, avancer,
                  [&] { return drone.getEtat() == EtatDrone::Recharge || drone.getEtat() == EtatDrone::Repos; },
                  c, 60 * 300);
    VERIFIER(drone.getCase() == sim.getCarte().getBase(), "retour a la base en fin de mission");
    VERIFIER(static_cast<int>(sim.getObservations().size()) == sim.getNombreZones(),
             "toutes les zones agricoles ont ete observees");
    VERIFIER(c.batterieMin > 0.0f, "la batterie n'est jamais tombee a 0");
    verifierContinuite(c, "mission");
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

    std::cout << "\nResultat : " << nbReussites << " reussite(s), "
              << nbEchecs << " echec(s)\n";
    return nbEchecs == 0 ? 0 : 1;
}
