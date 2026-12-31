// =============================================================================
//  InterfaceSFML.cpp - Dessin de la carte, du drone (V1 amelioree) et du panneau.
// =============================================================================
#include "InterfaceSFML.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <vector>

#include "CapteurTemperature.hpp"

namespace
{
// --- Mise en page --------------------------------------------------------------
const float TAILLE_CASE = 64.0f;
const sf::Vector2f ORIGINE_CARTE{24.0f, 64.0f};
const float X_PANNEAU = 688.0f;
const float LARGEUR_PANNEAU = 568.0f;

// --- Palette -------------------------------------------------------------------
const sf::Color FOND_FENETRE(14, 24, 36);
const sf::Color FOND_CARTE_PANNEAU(22, 36, 52);
const sf::Color BORDURE_PANNEAU(44, 70, 94);
const sf::Color TEXTE_PRINCIPAL(225, 240, 250);
const sf::Color TEXTE_SECONDAIRE(150, 180, 200);
const sf::Color JAUNE_BASE(230, 185, 55);

sf::String utf8(const std::string& texte)
{
    return sf::String::fromUtf8(texte.begin(), texte.end());
}

float borner(float valeur, float mini, float maxi)
{
    return std::max(mini, std::min(maxi, valeur));
}

sf::Color melanger(sf::Color a, sf::Color b, float t)
{
    t = borner(t, 0.0f, 1.0f);
    auto canal = [t](std::uint8_t x, std::uint8_t y) {
        return static_cast<std::uint8_t>(x + (static_cast<float>(y) - x) * t);
    };
    return sf::Color(canal(a.r, b.r), canal(a.g, b.g), canal(a.b, b.b), canal(a.a, b.a));
}

sf::Color avecAlpha(sf::Color couleur, float alpha01)
{
    couleur.a = static_cast<std::uint8_t>(borner(alpha01, 0.0f, 1.0f) * 255.0f);
    return couleur;
}

sf::Color couleurEtat(EtatDrone etat)
{
    switch (etat)
    {
    case EtatDrone::Eteint:       return sf::Color(120, 130, 140);
    case EtatDrone::Repos:        return sf::Color(80, 200, 230);
    case EtatDrone::Preparation:  return sf::Color(240, 200, 70);
    case EtatDrone::EnVol:        return sf::Color(60, 200, 255);
    case EtatDrone::EnMission:    return sf::Color(90, 220, 120);
    case EtatDrone::Retour:       return sf::Color(250, 160, 60);
    case EtatDrone::Atterrissage: return sf::Color(250, 190, 90);
    case EtatDrone::Recharge:     return sf::Color(110, 150, 255);
    case EtatDrone::Defaut:       return sf::Color(235, 70, 70);
    }
    return sf::Color::White;
}

// Couleur d'identification de chaque drone (Alpha garde le bleu de la V1).
sf::Color couleurIdentite(std::size_t indice)
{
    const sf::Color couleurs[] = {sf::Color(35, 155, 230), sf::Color(230, 90, 170),
                                  sf::Color(235, 170, 40), sf::Color(150, 100, 240)};
    return couleurs[indice % 4];
}

std::string libelleEtat(EtatDrone etat)
{
    switch (etat)
    {
    case EtatDrone::Eteint:       return "ÉTEINT";
    case EtatDrone::Repos:        return "AU REPOS";
    case EtatDrone::Preparation:  return "EN PRÉPARATION";
    case EtatDrone::EnVol:        return "EN VOL";
    case EtatDrone::EnMission:    return "EN MISSION";
    case EtatDrone::Retour:       return "RETOUR BASE";
    case EtatDrone::Atterrissage: return "ATTERRISSAGE";
    case EtatDrone::Recharge:     return "EN RECHARGE";
    case EtatDrone::Defaut:       return "EN DÉFAUT";
    }
    return "?";
}

std::string pointCardinal(float cap)
{
    const char* noms[] = {"N", "NE", "E", "SE", "S", "SO", "O", "NO"};
    const int indice = static_cast<int>(std::floor((cap + 22.5f) / 45.0f)) % 8;
    return noms[indice];
}

// Tache decrite avec ses accents, pour l'ecran (TD7).
std::string libelleTache(const Tache& tache)
{
    const std::string lieu = "(" + std::to_string(tache.zone.x) + ", " + std::to_string(tache.zone.y) + ")";
    switch (tache.type)
    {
    case TypeTache::Observation:  return "Observation de la zone " + lieu;
    case TypeTache::Cartographie: return "Cartographie du point " + lieu;
    case TypeTache::Verification: return "Vérification de la zone difficile " + lieu;
    }
    return lieu;
}

std::string formater(const char* format, double a, double b = 0.0, double c = 0.0)
{
    char tampon[128];
    std::snprintf(tampon, sizeof(tampon), format, a, b, c);
    return tampon;
}

// =============================================================================
//  Dessin du quadricoptere : reprise de la V1 (commit 9ccb8c5), amelioree.
// =============================================================================

// Amelioration : disque de rotation translucide quand les helices tournent vite.
void dessinerHelice(sf::RenderTarget& cible, const sf::RenderStates& etats,
                    sf::Vector2f position, float angle, float vitesse)
{
    sf::CircleShape contour(19.0f);
    contour.setOrigin({19.0f, 19.0f});
    contour.setPosition(position);
    contour.setFillColor(sf::Color(20, 45, 75));
    contour.setOutlineThickness(3.0f);
    contour.setOutlineColor(sf::Color(40, 190, 255));
    cible.draw(contour, etats);

    if (vitesse > 0.05f)
    {
        sf::CircleShape disque(16.5f);
        disque.setOrigin({16.5f, 16.5f});
        disque.setPosition(position);
        disque.setFillColor(sf::Color(120, 225, 255, static_cast<std::uint8_t>(20 + 70 * vitesse)));
        cible.draw(disque, etats);
    }

    sf::RectangleShape pale({34.0f, 5.0f});
    pale.setOrigin({17.0f, 2.5f});
    pale.setPosition(position);
    pale.setRotation(sf::degrees(angle));
    pale.setFillColor(sf::Color(120, 225, 255, static_cast<std::uint8_t>(255 * (1.0f - 0.55f * vitesse))));
    cible.draw(pale, etats);

    pale.setRotation(sf::degrees(angle + 90.0f));
    cible.draw(pale, etats);

    sf::CircleShape centre(4.0f);
    centre.setOrigin({4.0f, 4.0f});
    centre.setPosition(position);
    centre.setFillColor(sf::Color::White);
    cible.draw(centre, etats);
}

// Silhouette (pour l'ombre portee) : bras, carenages et corps.
void dessinerSilhouette(sf::RenderTarget& cible, const sf::RenderStates& etats, sf::Color couleur)
{
    sf::RectangleShape bras({145.0f, 11.0f});
    bras.setOrigin({72.5f, 5.5f});
    bras.setFillColor(couleur);
    bras.setRotation(sf::degrees(45.0f));
    cible.draw(bras, etats);
    bras.setRotation(sf::degrees(-45.0f));
    cible.draw(bras, etats);

    sf::CircleShape disque(21.0f);
    disque.setOrigin({21.0f, 21.0f});
    disque.setFillColor(couleur);
    for (sf::Vector2f p : {sf::Vector2f(-52, -52), sf::Vector2f(52, -52),
                           sf::Vector2f(-52, 52), sf::Vector2f(52, 52)})
    {
        disque.setPosition(p);
        cible.draw(disque, etats);
    }

    sf::CircleShape corps(27.0f);
    corps.setOrigin({27.0f, 27.0f});
    corps.setFillColor(couleur);
    cible.draw(corps, etats);
}

// "identite" : couleur du contour du corps et du chevron (une par drone).
void dessinerQuadricoptere(sf::RenderTarget& cible, const sf::RenderStates& etats,
                           float angleHelices, float vitesseHelices, sf::Color voyant,
                           sf::Color identite = sf::Color(35, 155, 230))
{
    // V1 : deux bras en diagonale.
    sf::RectangleShape bras({145.0f, 11.0f});
    bras.setOrigin({72.5f, 5.5f});
    bras.setFillColor(sf::Color(185, 205, 220));
    bras.setOutlineThickness(1.0f);
    bras.setOutlineColor(sf::Color(110, 135, 155));
    bras.setRotation(sf::degrees(45.0f));
    cible.draw(bras, etats);
    bras.setRotation(sf::degrees(-45.0f));
    cible.draw(bras, etats);

    // Amelioration : feux de navigation (avant vert, arriere rouge) sur les bras.
    sf::CircleShape feu(4.5f);
    feu.setOrigin({4.5f, 4.5f});
    feu.setFillColor(sf::Color(90, 255, 150));
    for (float x : {-34.0f, 34.0f})
    {
        feu.setPosition({x, -34.0f});
        cible.draw(feu, etats);
    }
    feu.setFillColor(sf::Color(255, 80, 80));
    for (float x : {-34.0f, 34.0f})
    {
        feu.setPosition({x, 34.0f});
        cible.draw(feu, etats);
    }

    // V1 : quatre helices, sens de rotation alternes.
    dessinerHelice(cible, etats, {-52.0f, -52.0f}, angleHelices, vitesseHelices);
    dessinerHelice(cible, etats, {52.0f, -52.0f}, -angleHelices, vitesseHelices);
    dessinerHelice(cible, etats, {-52.0f, 52.0f}, -angleHelices, vitesseHelices);
    dessinerHelice(cible, etats, {52.0f, 52.0f}, angleHelices, vitesseHelices);

    // Amelioration : nacelle camera a l'avant (indique l'orientation).
    sf::RectangleShape nacelle({18.0f, 12.0f});
    nacelle.setOrigin({9.0f, 6.0f});
    nacelle.setPosition({0.0f, -28.0f});
    nacelle.setFillColor(sf::Color(40, 52, 66));
    cible.draw(nacelle, etats);

    sf::CircleShape objectif(4.0f);
    objectif.setOrigin({4.0f, 4.0f});
    objectif.setPosition({0.0f, -30.0f});
    objectif.setFillColor(sf::Color(90, 200, 255));
    cible.draw(objectif, etats);

    // V1 : corps central.
    sf::CircleShape corps(25.0f);
    corps.setOrigin({25.0f, 25.0f});
    corps.setFillColor(sf::Color(225, 235, 245));
    corps.setOutlineThickness(3.0f);
    corps.setOutlineColor(identite);
    cible.draw(corps, etats);

    // Amelioration : chevron de cap sur le corps.
    sf::ConvexShape chevron(3);
    chevron.setPoint(0, {0.0f, -19.0f});
    chevron.setPoint(1, {8.0f, -9.0f});
    chevron.setPoint(2, {-8.0f, -9.0f});
    chevron.setFillColor(identite);
    cible.draw(chevron, etats);

    // V1 : voyant central, colore selon l'etat.
    sf::CircleShape lumiere(6.0f);
    lumiere.setOrigin({6.0f, 6.0f});
    lumiere.setPosition({0.0f, 2.0f});
    lumiere.setFillColor(voyant);
    cible.draw(lumiere, etats);
}

// V1 : plateforme de depart (dalle + cercle jaune).
void dessinerPlateformeV1(sf::RenderTarget& cible, const sf::RenderStates& etats)
{
    sf::RectangleShape plateforme({260.0f, 210.0f});
    plateforme.setOrigin({130.0f, 105.0f});
    plateforme.setFillColor(sf::Color(38, 58, 76));
    plateforme.setOutlineThickness(4.0f);
    plateforme.setOutlineColor(JAUNE_BASE);
    cible.draw(plateforme, etats);

    sf::CircleShape zone(82.0f);
    zone.setOrigin({82.0f, 82.0f});
    zone.setFillColor(sf::Color::Transparent);
    zone.setOutlineThickness(4.0f);
    zone.setOutlineColor(JAUNE_BASE);
    cible.draw(zone, etats);
}

void dessinerCarteFond(sf::RenderTarget& cible, sf::FloatRect zone)
{
    sf::RectangleShape fond(zone.size);
    fond.setPosition(zone.position);
    fond.setFillColor(FOND_CARTE_PANNEAU);
    fond.setOutlineThickness(1.0f);
    fond.setOutlineColor(BORDURE_PANNEAU);
    cible.draw(fond);
}

sf::Vector2f versEcran(Point2 p)
{
    return {ORIGINE_CARTE.x + (p.x + 0.5f) * TAILLE_CASE,
            ORIGINE_CARTE.y + (p.y + 0.5f) * TAILLE_CASE};
}

sf::Vector2f versEcran(Case c)
{
    return versEcran(Point2{static_cast<float>(c.x), static_cast<float>(c.y)});
}

void trait(sf::RenderTarget& cible, sf::Vector2f a, sf::Vector2f b, float epaisseur, sf::Color couleur)
{
    const sf::Vector2f d = b - a;
    const float longueur = std::sqrt(d.x * d.x + d.y * d.y);
    sf::RectangleShape r({longueur, epaisseur});
    r.setOrigin({0.0f, epaisseur / 2.0f});
    r.setPosition(a);
    r.setRotation(sf::radians(std::atan2(d.y, d.x)));
    r.setFillColor(couleur);
    cible.draw(r);
}
} // namespace

// =============================================================================
//  Construction
// =============================================================================
InterfaceSFML::InterfaceSFML(Simulation& sim)
    : simulation(sim), selectionAffichee(sim.getIndiceSelection()), etatAffiche(sim.getDrone().getEtat())
{
    // Helices decalees d'un drone a l'autre (elles ne tournent pas en phase).
    for (std::size_t i = 0; i < angleHelices.size(); ++i)
        angleHelices[i] = 23.0f * static_cast<float>(i);

    for (const char* chemin : {"C:/Windows/Fonts/segoeui.ttf", "C:/Windows/Fonts/arial.ttf",
                               "C:/Windows/Fonts/calibri.ttf"})
    {
        if (police.openFromFile(chemin))
        {
            policeChargee = true;
            break;
        }
    }
    if (!policeChargee)
    {
        std::cerr << "Erreur : aucune police trouvee (segoeui.ttf, arial.ttf, calibri.ttf).\n";
        return;
    }

    if (!policeGras.openFromFile("C:/Windows/Fonts/segoeuib.ttf")
        && !policeGras.openFromFile("C:/Windows/Fonts/arialbd.ttf"))
        policeGras = police;

    fondPret = preparerFondCarte();
    if (!fondPret)
        std::cerr << "Erreur : impossible de preparer le fond de carte.\n";
}

// =============================================================================
//  Boucle interactive
// =============================================================================
int InterfaceSFML::executer()
{
    sf::ContextSettings reglages;
    reglages.antiAliasingLevel = 4;

    sf::RenderWindow fenetre(sf::VideoMode({LARGEUR_FENETRE, HAUTEUR_FENETRE}),
                             utf8("Simulation de drone agricole – V2"),
                             sf::Style::Titlebar | sf::Style::Close,
                             sf::State::Windowed, reglages);
    fenetre.setFramerateLimit(60);
    fenetre.setKeyRepeatEnabled(false);

    // TD9 : la plateforme enregistre sa base de donnees toute seule,
    // regulierement pendant la simulation et a la fermeture.
    constexpr float PERIODE_SAUVEGARDE = 30.0f;   // s
    float derniereSauvegarde = 0.0f;

    sf::Clock horloge;
    while (fenetre.isOpen())
    {
        while (const std::optional evenement = fenetre.pollEvent())
        {
            if (evenement->is<sf::Event::Closed>())
                fenetre.close();
            else if (const auto* touche = evenement->getIf<sf::Event::KeyPressed>())
            {
                if (touche->code == sf::Keyboard::Key::Escape)
                    fenetre.close();
                else
                    traiterTouche(touche->code);
            }
        }

        // Pas de temps borne : pas de saut si la fenetre est deplacee.
        const float deltaTemps = std::min(horloge.restart().asSeconds(), 0.05f);

        if (fenetre.hasFocus())
            gererTouchesMaintenues();
        avancer(deltaTemps);

        if (simulation.getTemps() - derniereSauvegarde >= PERIODE_SAUVEGARDE)
        {
            derniereSauvegarde = simulation.getTemps();
            simulation.exporterDonnees("donnees", false);   // discret : pas de ligne au journal
        }

        dessiner(fenetre);
        fenetre.display();
    }

    // Sauvegarde finale : rien n'est perdu en quittant.
    if (simulation.exporterDonnees("donnees", false))
        std::cout << "Donnees de la plateforme enregistrees dans le dossier donnees/" << std::endl;
    return 0;
}

void InterfaceSFML::avancer(float deltaTemps)
{
    simulation.mettreAJour(deltaTemps);
    temps += deltaTemps;

    // Les helices de chaque drone accelerent / ralentissent selon son etat.
    for (std::size_t i = 0; i < simulation.getNombreAgents() && i < vitesseHelices.size(); ++i)
    {
        const Drone& drone = simulation.getAgent(i).getDrone();
        float vitesseCible = 0.0f;
        switch (drone.getEtat())
        {
        case EtatDrone::Preparation:  vitesseCible = 0.3f; break;
        case EtatDrone::EnVol:
        case EtatDrone::EnMission:
        case EtatDrone::Retour:       vitesseCible = 1.0f; break;
        case EtatDrone::Atterrissage: vitesseCible = drone.getAltitude() > 0.05f ? 0.85f : 0.0f; break;
        case EtatDrone::Defaut:       vitesseCible = drone.getAltitude() > 0.0f ? 0.45f : 0.0f; break;
        default:                      vitesseCible = 0.0f; break;
        }
        vitesseHelices[i] += (vitesseCible - vitesseHelices[i]) * std::min(1.0f, deltaTemps * 2.2f);
        angleHelices[i] = std::fmod(angleHelices[i] + vitesseHelices[i] * 1440.0f * deltaTemps, 360.0f);
    }

    // Badge d'etat : flash a chaque changement d'etat ou de drone selectionne.
    const EtatDrone etat = simulation.getDrone().getEtat();
    if (etat != etatAffiche || simulation.getIndiceSelection() != selectionAffichee)
    {
        etatAffiche = etat;
        selectionAffichee = simulation.getIndiceSelection();
        instantChangementEtat = temps;
    }
}

void InterfaceSFML::traiterTouche(sf::Keyboard::Key touche)
{
    using Key = sf::Keyboard::Key;
    const EtatDrone etat = simulation.getDrone().getEtat();

    switch (touche)
    {
    case Key::D: simulation.demarrer(); break;
    case Key::X: simulation.arreter(); break;
    case Key::P: simulation.preparer(); break;
    case Key::Space:
        if (etat == EtatDrone::EnVol)
            simulation.atterrir();
        else
            simulation.decoller();
        break;
    case Key::L: simulation.atterrir(); break;
    case Key::M: simulation.lancerMission(); break;
    case Key::R: simulation.demanderRetour(); break;
    case Key::C: simulation.recharger(); break;
    case Key::F: simulation.simulerDefaut(); break;
    case Key::T: simulation.recupererDrone(); break;
    case Key::K: simulation.basculerPanneCapteur(CapteurTemperature::NOM); break;
    case Key::N: simulation.basculerReseau(); break;
    case Key::E: simulation.demanderStatut(); break;
    case Key::J: simulation.lancerScenarioEquipe(); break;
    case Key::A: simulation.basculerAlgorithme(); break;
    case Key::V: vuePlateforme = !vuePlateforme; break;
    case Key::S: simulation.exporterDonnees(); break;
    case Key::Tab: simulation.selectionnerSuivant(); break;
    case Key::Num1: case Key::Numpad1: simulation.selectionner(0); break;
    case Key::Num2: case Key::Numpad2: simulation.selectionner(1); break;
    case Key::Num3: case Key::Numpad3: simulation.selectionner(2); break;
    case Key::Num4: case Key::Numpad4: simulation.selectionner(3); break;
    case Key::Up:    simulation.deplacer(Direction::Nord); break;
    case Key::Down:  simulation.deplacer(Direction::Sud); break;
    case Key::Right: simulation.deplacer(Direction::Est); break;
    case Key::Left:  simulation.deplacer(Direction::Ouest); break;
    default: break;
    }
}

// Fleche maintenue : la case suivante est ajoutee avant la fin de la case en
// cours, le drone enchaine donc sans s'arreter.
void InterfaceSFML::gererTouchesMaintenues()
{
    const Drone& drone = simulation.getDrone();
    if (drone.getEtat() != EtatDrone::EnVol || !drone.getChemin().empty()
        || !drone.estEnSegment() || drone.getProgressionSegment() < 0.55f)
        return;

    using Key = sf::Keyboard::Key;
    const std::pair<Key, Direction> touches[] = {{Key::Up, Direction::Nord},
                                                 {Key::Down, Direction::Sud},
                                                 {Key::Right, Direction::Est},
                                                 {Key::Left, Direction::Ouest}};
    for (const auto& [touche, direction] : touches)
    {
        if (sf::Keyboard::isKeyPressed(touche))
        {
            simulation.deplacer(direction, false);
            break;
        }
    }
}

// =============================================================================
//  Dessin
// =============================================================================
void InterfaceSFML::ecrire(sf::RenderTarget& cible, const std::string& texte,
                           sf::Vector2f position, unsigned taille, sf::Color couleur,
                           bool gras, bool centre) const
{
    sf::Text t(gras ? policeGras : police, utf8(texte), taille);
    t.setFillColor(couleur);
    if (centre)
    {
        const sf::FloatRect bornes = t.getLocalBounds();
        t.setOrigin({bornes.position.x + bornes.size.x / 2.0f,
                     bornes.position.y + bornes.size.y / 2.0f});
    }
    t.setPosition(position);
    cible.draw(t);
}

sf::Color InterfaceSFML::couleurVoyant(const Drone& drone) const
{
    const sf::Color base = couleurEtat(drone.getEtat());
    switch (drone.getEtat())
    {
    case EtatDrone::Eteint:
        return sf::Color(70, 75, 80);
    case EtatDrone::Defaut:
    case EtatDrone::Preparation:
        return std::sin(temps * 10.0f) > 0.0f ? base : sf::Color(60, 40, 40);
    case EtatDrone::Recharge:
        return melanger(sf::Color(40, 50, 90), base, 0.5f + 0.5f * std::sin(temps * 4.0f));
    default:
        return base;
    }
}

void InterfaceSFML::dessiner(sf::RenderTarget& cible)
{
    cible.clear(FOND_FENETRE);
    dessinerEntete(cible);

    sf::Sprite carte(fondCarte.getTexture());
    carte.setPosition(ORIGINE_CARTE);
    cible.draw(carte);

    dessinerElementsCarte(cible);

    // Les drones sont dessines du plus bas au plus haut : un drone en vol
    // passe visuellement au-dessus d'un drone pose sur sa plateforme.
    std::vector<std::size_t> ordre;
    for (std::size_t i = 0; i < simulation.getNombreAgents(); ++i)
        ordre.push_back(i);
    std::stable_sort(ordre.begin(), ordre.end(), [this](std::size_t a, std::size_t b) {
        return simulation.getAgent(a).getDrone().getAltitude()
               < simulation.getAgent(b).getDrone().getAltitude();
    });
    for (std::size_t i : ordre)
        dessinerDroneSurCarte(cible, i);
    dessinerMessages(cible);
    for (std::size_t i : ordre)
        dessinerEtiquette(cible, i);

    // Bandeau : la touche T est une recuperation LOGICIELLE (pas un vol).
    const float depuisRecuperation = simulation.getTemps() - simulation.getInstantRecuperation();
    if (depuisRecuperation >= 0.0f && depuisRecuperation < 3.0f)
    {
        const float alpha = borner(3.0f - depuisRecuperation, 0.0f, 1.0f);
        const sf::Vector2f centre{ORIGINE_CARTE.x + 5.0f * TAILLE_CASE, ORIGINE_CARTE.y + 40.0f};
        sf::RectangleShape bandeau({520.0f, 54.0f});
        bandeau.setOrigin({260.0f, 27.0f});
        bandeau.setPosition(centre);
        bandeau.setFillColor(avecAlpha(sf::Color(30, 40, 70), 0.92f * alpha));
        bandeau.setOutlineThickness(2.0f);
        bandeau.setOutlineColor(avecAlpha(sf::Color(130, 170, 255), alpha));
        cible.draw(bandeau);
        ecrire(cible, "RÉCUPÉRATION LOGICIELLE", centre + sf::Vector2f(0.0f, -9.0f), 20,
               avecAlpha(sf::Color::White, alpha), true, true);
        ecrire(cible, "Drone replacé sur sa plateforme par le logiciel · état ÉTEINT",
               centre + sf::Vector2f(0.0f, 14.0f), 13, avecAlpha(sf::Color(190, 210, 255), alpha), false, true);
    }

    dessinerPanneau(cible);
}

bool InterfaceSFML::preparerFondCarte()
{
    const unsigned cote = static_cast<unsigned>(TAILLE_CASE) * Carte::LARGEUR;
    sf::ContextSettings reglages;
    reglages.antiAliasingLevel = 4;
    if (!fondCarte.resize({cote, cote}, reglages))
        return false;

    const Carte& carte = simulation.getCarte();
    fondCarte.clear(sf::Color(46, 84, 58));

    for (int y = 0; y < Carte::HAUTEUR; ++y)
    {
        for (int x = 0; x < Carte::LARGEUR; ++x)
        {
            const sf::Vector2f coin{x * TAILLE_CASE, y * TAILLE_CASE};
            const sf::Vector2f centre = coin + sf::Vector2f(TAILLE_CASE / 2.0f, TAILLE_CASE / 2.0f);

            // Herbe en damier leger.
            sf::RectangleShape herbe({TAILLE_CASE, TAILLE_CASE});
            herbe.setPosition(coin);
            herbe.setFillColor((x + y) % 2 == 0 ? sf::Color(48, 88, 60) : sf::Color(44, 81, 56));
            fondCarte.draw(herbe);

            switch (carte.getType({x, y}))
            {
            case TypeCase::Agricole:
            {
                sf::RectangleShape sol({TAILLE_CASE - 4.0f, TAILLE_CASE - 4.0f});
                sol.setPosition(coin + sf::Vector2f(2.0f, 2.0f));
                sol.setFillColor(sf::Color(118, 94, 58));
                fondCarte.draw(sol);
                for (int rang = 0; rang < 4; ++rang)
                {
                    sf::RectangleShape culture({TAILLE_CASE - 14.0f, 7.0f});
                    culture.setPosition(coin + sf::Vector2f(7.0f, 8.0f + rang * 13.5f));
                    culture.setFillColor(sf::Color(96, 168, 72));
                    fondCarte.draw(culture);
                    sf::RectangleShape reflet({TAILLE_CASE - 14.0f, 2.0f});
                    reflet.setPosition(coin + sf::Vector2f(7.0f, 8.0f + rang * 13.5f));
                    reflet.setFillColor(sf::Color(140, 200, 100));
                    fondCarte.draw(reflet);
                }
                break;
            }
            case TypeCase::Obstacle:
            {
                // Bosquet d'arbres avec son ombre.
                sf::CircleShape ombre(20.0f);
                ombre.setOrigin({20.0f, 20.0f});
                ombre.setPosition(centre + sf::Vector2f(5.0f, 7.0f));
                ombre.setFillColor(sf::Color(0, 0, 0, 80));
                fondCarte.draw(ombre);
                const std::pair<sf::Vector2f, float> feuillages[] = {
                    {{-8.0f, 4.0f}, 15.0f}, {{9.0f, 2.0f}, 14.0f}, {{0.0f, -8.0f}, 15.0f}};
                for (const auto& [decalage, rayon] : feuillages)
                {
                    sf::CircleShape feuillage(rayon);
                    feuillage.setOrigin({rayon, rayon});
                    feuillage.setPosition(centre + decalage);
                    feuillage.setFillColor(sf::Color(30, 78, 44));
                    fondCarte.draw(feuillage);
                    sf::CircleShape lumiere(rayon * 0.55f);
                    lumiere.setOrigin({rayon * 0.55f, rayon * 0.55f});
                    lumiere.setPosition(centre + decalage - sf::Vector2f(rayon * 0.3f, rayon * 0.3f));
                    lumiere.setFillColor(sf::Color(62, 122, 66));
                    fondCarte.draw(lumiere);
                }
                break;
            }
            case TypeCase::Interdite:
            {
                sf::RectangleShape zone({TAILLE_CASE - 4.0f, TAILLE_CASE - 4.0f});
                zone.setPosition(coin + sf::Vector2f(2.0f, 2.0f));
                zone.setFillColor(sf::Color(92, 38, 44));
                zone.setOutlineThickness(2.0f);
                zone.setOutlineColor(sf::Color(210, 80, 80));
                fondCarte.draw(zone);
                // Hachures diagonales, decoupees au carre de la case.
                sf::VertexArray hachures(sf::PrimitiveType::Lines);
                const float s = TAILLE_CASE - 8.0f;
                for (float c = 10.0f; c < 2.0f * s; c += 10.0f)
                {
                    const sf::Vector2f p1{std::max(0.0f, c - s), std::min(c, s)};
                    const sf::Vector2f p2{std::min(c, s), std::max(0.0f, c - s)};
                    const sf::Vector2f decalage = coin + sf::Vector2f(4.0f, 4.0f);
                    hachures.append(sf::Vertex{decalage + p1, sf::Color(170, 70, 70)});
                    hachures.append(sf::Vertex{decalage + p2, sf::Color(170, 70, 70)});
                }
                fondCarte.draw(hachures);
                break;
            }
            case TypeCase::Base:
            {
                // Plateforme de la V1, a l'echelle d'une case.
                sf::Transform echelle;
                echelle.translate(centre).scale({0.21f, 0.26f});
                dessinerPlateformeV1(fondCarte, sf::RenderStates(echelle));
                sf::Text h(policeGras, "H", 22);
                h.setFillColor(JAUNE_BASE);
                const sf::FloatRect b = h.getLocalBounds();
                h.setOrigin({b.position.x + b.size.x / 2.0f, b.position.y + b.size.y / 2.0f});
                h.setPosition(centre);
                fondCarte.draw(h);
                break;
            }
            default:
                break;
            }
        }
    }

    // Quadrillage discret (comme la V1).
    for (int i = 0; i <= Carte::LARGEUR; ++i)
    {
        sf::RectangleShape ligne({1.0f, static_cast<float>(cote)});
        ligne.setPosition({i * TAILLE_CASE, 0.0f});
        ligne.setFillColor(sf::Color(0, 0, 0, 45));
        fondCarte.draw(ligne);
        ligne.setSize({static_cast<float>(cote), 1.0f});
        ligne.setPosition({0.0f, i * TAILLE_CASE});
        fondCarte.draw(ligne);
    }

    fondCarte.display();
    return true;
}

void InterfaceSFML::dessinerEntete(sf::RenderTarget& cible)
{
    ecrire(cible, "SIMULATION DE DRONE AGRICOLE", {24.0f, 14.0f}, 22, TEXTE_PRINCIPAL, true);
    ecrire(cible, "V2 · 4 drones", {24.0f, 42.0f}, 13, TEXTE_SECONDAIRE);

    // Legende des cases.
    struct Element { sf::Color couleur; const char* nom; };
    const Element legende[] = {{JAUNE_BASE, "Base"},
                               {sf::Color(96, 168, 72), "Agricole"},
                               {sf::Color(30, 78, 44), "Obstacle"},
                               {sf::Color(210, 80, 80), "Interdite"}};
    float x = 150.0f;
    for (const Element& e : legende)
    {
        sf::RectangleShape pastille({11.0f, 11.0f});
        pastille.setPosition({x, 46.0f});
        pastille.setFillColor(e.couleur);
        cible.draw(pastille);
        ecrire(cible, e.nom, {x + 16.0f, 42.0f}, 13, TEXTE_SECONDAIRE);
        x += 84.0f;
    }

    const int secondes = static_cast<int>(simulation.getTemps());
    char horloge[32];
    std::snprintf(horloge, sizeof(horloge), "Temps  %02d:%02d", secondes / 60, secondes % 60);
    ecrire(cible, horloge, {ORIGINE_CARTE.x + 10.0f * TAILLE_CASE - 92.0f, 42.0f}, 13, TEXTE_SECONDAIRE);

    // Indicateur du reseau (TD6) : etat et compteurs.
    const Reseau& reseau = simulation.getReseau();
    const bool ok = reseau.estDisponible();
    const sf::Vector2f p{432.0f, 13.0f};
    sf::CircleShape voyant(5.0f);
    voyant.setOrigin({5.0f, 5.0f});
    voyant.setPosition(p + sf::Vector2f(5.0f, 9.0f));
    voyant.setFillColor(ok ? sf::Color(70, 200, 110)
                           : (std::sin(temps * 8.0f) > 0.0f ? sf::Color(235, 70, 70) : sf::Color(90, 40, 40)));
    cible.draw(voyant);
    ecrire(cible, ok ? "RÉSEAU OK" : "RÉSEAU EN PANNE", p + sf::Vector2f(16.0f, 0.0f), 13,
           ok ? TEXTE_PRINCIPAL : sf::Color(240, 110, 100), true);
    ecrire(cible,
           std::to_string(reseau.getNombreLivres()) + " reçus · " + std::to_string(reseau.getNombrePerdus())
               + " perdus · " + std::to_string(simulation.getRapportsRecus()) + " rapports",
           p + sf::Vector2f(16.0f, 17.0f), 11, TEXTE_SECONDAIRE);
}

// Messages en route sur la carte : un point voyage de l'emetteur au
// destinataire. Couleur selon le type ; un message perdu s'eteint en rouge.
void InterfaceSFML::dessinerMessages(sf::RenderTarget& cible)
{
    const Reseau& reseau = simulation.getReseau();
    const float maintenant = simulation.getTemps();
    for (const Transmission& t : reseau.getTransmissions())
    {
        if (t.statut == Transmission::Statut::Livree)
            continue;
        const sf::Vector2f a = versEcran(reseau.getPosition(t.message.emetteur));
        const sf::Vector2f b = versEcran(reseau.getPosition(t.cible));
        const float fin = t.statut == Transmission::Statut::EnCours ? maintenant : t.instantFin;
        const float progression = borner((fin - t.depart) / Reseau::LATENCE, 0.0f, 1.0f);
        const sf::Vector2f position = a + (b - a) * progression;

        if (t.statut != Transmission::Statut::EnCours)
        {
            // Perdu ou rejete : anneau rouge qui grandit et s'efface.
            const float age = borner((maintenant - t.instantFin) / Reseau::DUREE_TRACE, 0.0f, 1.0f);
            const float rayon = 4.0f + 10.0f * age;
            sf::CircleShape anneau(rayon);
            anneau.setOrigin({rayon, rayon});
            anneau.setPosition(position);
            anneau.setFillColor(sf::Color::Transparent);
            anneau.setOutlineThickness(2.0f);
            anneau.setOutlineColor(avecAlpha(sf::Color(240, 70, 70), 1.0f - age));
            cible.draw(anneau);
            continue;
        }

        sf::Color couleur;
        float rayon = 4.0f;
        switch (t.message.type)
        {
        case TypeMessage::Presence:    couleur = sf::Color(170, 210, 255, 110); rayon = 2.2f; break;
        case TypeMessage::Information: couleur = sf::Color(110, 230, 140); rayon = 3.5f; break;
        case TypeMessage::Alerte:      couleur = sf::Color(255, 150, 50); rayon = 5.0f; break;
        case TypeMessage::Demande:
        case TypeMessage::Reponse:     couleur = sf::Color(90, 220, 255); rayon = 4.5f; break;
        }
        // Petite trainee derriere le point.
        trait(cible, a + (b - a) * std::max(0.0f, progression - 0.12f), position, rayon * 0.8f,
              avecAlpha(couleur, couleur.a / 255.0f * 0.35f));
        sf::CircleShape point(rayon);
        point.setOrigin({rayon, rayon});
        point.setPosition(position);
        point.setFillColor(couleur);
        cible.draw(point);
    }
}

// Bandeau des quatre drones (en haut du panneau) : nom, etat, batterie.
// Le drone selectionne (commande au clavier) est encadre de sa couleur.
void InterfaceSFML::dessinerBandeauDrones(sf::RenderTarget& cible)
{
    const float largeur = 136.0f;
    const float ecart = (LARGEUR_PANNEAU - 4.0f * largeur) / 3.0f;
    for (std::size_t i = 0; i < simulation.getNombreAgents(); ++i)
    {
        const AgentDrone& agent = simulation.getAgent(i);
        const Drone& drone = agent.getDrone();
        const bool choisi = i == simulation.getIndiceSelection();
        const sf::Color identite = couleurIdentite(i);
        const sf::Vector2f coin{X_PANNEAU + i * (largeur + ecart), 6.0f};

        sf::RectangleShape fond({largeur, 52.0f});
        fond.setPosition(coin);
        fond.setFillColor(choisi ? melanger(FOND_CARTE_PANNEAU, identite, 0.22f) : FOND_CARTE_PANNEAU);
        fond.setOutlineThickness(choisi ? 2.0f : 1.0f);
        fond.setOutlineColor(choisi ? identite : BORDURE_PANNEAU);
        cible.draw(fond);

        sf::RectangleShape bande({5.0f, 52.0f});
        bande.setPosition(coin);
        bande.setFillColor(identite);
        cible.draw(bande);

        ecrire(cible, std::to_string(i + 1) + "  " + agent.getNom(), coin + sf::Vector2f(12.0f, 3.0f), 15,
               TEXTE_PRINCIPAL, true);
        const bool enPanne = !agent.getCapteurs().getCapteursDefaillants().empty();
        const bool sansLiaison = simulation.connexionPerdue(i);
        const std::string libelle = enPanne ? "CAPTEUR !" : (sansLiaison ? "LIAISON PERDUE" : libelleEtat(drone.getEtat()));
        ecrire(cible, libelle, coin + sf::Vector2f(12.0f, 22.0f), 11,
               (enPanne || sansLiaison) ? sf::Color(240, 110, 100) : couleurEtat(drone.getEtat()), true);

        // Mini-jauge de batterie.
        const float batterie = drone.getBatterie();
        sf::RectangleShape jauge({84.0f, 6.0f});
        jauge.setPosition(coin + sf::Vector2f(12.0f, 41.0f));
        jauge.setFillColor(sf::Color(55, 62, 74));
        cible.draw(jauge);
        jauge.setSize({84.0f * batterie / 100.0f, 6.0f});
        jauge.setFillColor(batterie > 50.0f ? sf::Color(70, 190, 110)
                                            : (batterie > 25.0f ? sf::Color(230, 170, 60) : sf::Color(220, 65, 65)));
        cible.draw(jauge);
        ecrire(cible, formater("%.0f %%", batterie), coin + sf::Vector2f(100.0f, 35.0f), 11, TEXTE_SECONDAIRE);
    }
}

void InterfaceSFML::dessinerElementsCarte(sf::RenderTarget& cible)
{
    for (std::size_t i = 0; i < simulation.getNombreAgents(); ++i)
    {
        const AgentDrone& agent = simulation.getAgent(i);
        const sf::Vector2f base = versEcran(agent.getBase());

        // Repere de couleur : chaque plateforme appartient a un drone.
        sf::RectangleShape marque({TAILLE_CASE - 10.0f, 4.0f});
        marque.setPosition(base + sf::Vector2f(-(TAILLE_CASE - 10.0f) / 2.0f, TAILLE_CASE / 2.0f - 7.0f));
        marque.setFillColor(avecAlpha(couleurIdentite(i), 0.9f));
        cible.draw(marque);

        // Feux de la plateforme : clignotent pendant le retour et l'atterrissage.
        const EtatDrone etat = agent.getDrone().getEtat();
        if (etat == EtatDrone::Retour || etat == EtatDrone::Atterrissage)
        {
            const float alpha = 0.5f + 0.5f * std::sin(temps * 8.0f);
            sf::CircleShape feu(4.0f);
            feu.setOrigin({4.0f, 4.0f});
            feu.setFillColor(avecAlpha(sf::Color(255, 220, 90), alpha));
            for (sf::Vector2f d : {sf::Vector2f(-26, -26), sf::Vector2f(26, -26),
                                   sf::Vector2f(-26, 26), sf::Vector2f(26, 26)})
            {
                feu.setPosition(base + d);
                cible.draw(feu);
            }
        }
    }

    // TD7 : lieux des taches de cartographie (cible bleue) et de verification
    // (triangle jaune). Le repere palit tant que la tache est a jour.
    for (const Tache& tache : simulation.getTaches())
    {
        if (tache.type == TypeTache::Observation)
            continue;   // les zones A ont deja leur pastille d'observation
        const bool aJour = tache.derniereRealisation >= 0.0f
                           && simulation.getTemps() - tache.derniereRealisation < Simulation::DELAI_REOBSERVATION;
        const float opacite = aJour ? 0.35f : 0.95f;
        const sf::Vector2f c = versEcran(tache.zone);
        if (tache.type == TypeTache::Cartographie)
        {
            const sf::Color bleu = avecAlpha(sf::Color(70, 150, 235), opacite);
            sf::CircleShape cible1(11.0f);
            cible1.setOrigin({11.0f, 11.0f});
            cible1.setPosition(c);
            cible1.setFillColor(avecAlpha(sf::Color(20, 40, 70), 0.35f * opacite));
            cible1.setOutlineThickness(2.5f);
            cible1.setOutlineColor(bleu);
            cible.draw(cible1);
            trait(cible, c + sf::Vector2f(-16, 0), c + sf::Vector2f(16, 0), 2.0f, bleu);
            trait(cible, c + sf::Vector2f(0, -16), c + sf::Vector2f(0, 16), 2.0f, bleu);
        }
        else
        {
            const sf::Color jaune = avecAlpha(sf::Color(240, 200, 60), opacite);
            sf::ConvexShape triangle(3);
            triangle.setPoint(0, c + sf::Vector2f(0.0f, -14.0f));
            triangle.setPoint(1, c + sf::Vector2f(13.0f, 10.0f));
            triangle.setPoint(2, c + sf::Vector2f(-13.0f, 10.0f));
            triangle.setFillColor(avecAlpha(sf::Color(60, 50, 10), 0.4f * opacite));
            triangle.setOutlineThickness(2.5f);
            triangle.setOutlineColor(jaune);
            cible.draw(triangle);
            trait(cible, c + sf::Vector2f(0, -6), c + sf::Vector2f(0, 2), 2.5f, jaune);
            trait(cible, c + sf::Vector2f(0, 4.5f), c + sf::Vector2f(0, 7), 2.5f, jaune);
        }
    }

    // Point relais du coordinateur : ondes radio a la couleur de Delta.
    {
        const sf::Vector2f c = versEcran(simulation.getCarte().getPointRelais());
        const sf::Color violet = couleurIdentite(3);
        for (int onde = 0; onde < 3; ++onde)
        {
            const float phase = std::fmod(temps * 0.8f + onde / 3.0f, 1.0f);
            const float rayon = 8.0f + 20.0f * phase;
            sf::CircleShape cercle(rayon);
            cercle.setOrigin({rayon, rayon});
            cercle.setPosition(c);
            cercle.setFillColor(sf::Color::Transparent);
            cercle.setOutlineThickness(2.0f);
            cercle.setOutlineColor(avecAlpha(violet, 0.6f * (1.0f - phase)));
            cible.draw(cercle);
        }
        sf::CircleShape centre(4.0f);
        centre.setOrigin({4.0f, 4.0f});
        centre.setPosition(c);
        centre.setFillColor(violet);
        cible.draw(centre);
    }

    // Derniere observation de chaque zone : coche verte ou alerte orange.
    // Surveillance continue : la pastille s'estompe avec le temps et disparait
    // quand la zone redevient a surveiller.
    std::array<const Observation*, Carte::LARGEUR * Carte::HAUTEUR> derniere{};
    for (const Observation& obs : simulation.getObservations())
        derniere[obs.zone.y * Carte::LARGEUR + obs.zone.x] = &obs;
    for (const Observation* obs : derniere)
    {
        if (!obs)
            continue;
        const float age = simulation.getTemps() - obs->instant;
        if (age >= Simulation::DELAI_REOBSERVATION)
            continue;
        const float opacite = 1.0f - 0.65f * age / Simulation::DELAI_REOBSERVATION;
        const sf::Vector2f c = versEcran(obs->zone);
        sf::CircleShape pastille(13.0f);
        pastille.setOrigin({13.0f, 13.0f});
        pastille.setPosition(c + sf::Vector2f(17.0f, -17.0f));
        pastille.setFillColor(avecAlpha(obs->anomalie ? sf::Color(235, 120, 40) : sf::Color(40, 150, 80), opacite));
        pastille.setOutlineThickness(2.0f);
        pastille.setOutlineColor(avecAlpha(sf::Color(245, 250, 245), opacite));
        cible.draw(pastille);
        const sf::Vector2f p = pastille.getPosition();
        const sf::Color blanc = avecAlpha(sf::Color::White, opacite);
        if (obs->anomalie)
        {
            trait(cible, p + sf::Vector2f(0, -7), p + sf::Vector2f(0, 2), 3.0f, blanc);
            trait(cible, p + sf::Vector2f(0, 5), p + sf::Vector2f(0, 7.5f), 3.0f, blanc);
        }
        else
        {
            trait(cible, p + sf::Vector2f(-6, 0), p + sf::Vector2f(-2, 5), 3.0f, blanc);
            trait(cible, p + sf::Vector2f(-2, 5), p + sf::Vector2f(6, -5), 3.0f, blanc);
        }
    }

    for (std::size_t indice = 0; indice < simulation.getNombreAgents(); ++indice)
    {
        const AgentDrone& agent = simulation.getAgent(indice);
        const Drone& drone = agent.getDrone();
        const bool choisi = indice == simulation.getIndiceSelection();
        const sf::Color identite = couleurIdentite(indice);

        // Zone attribuee a cet agent : cadre pulse a sa couleur.
        if (const auto zone = agent.getZoneCible())
        {
            const float pulsation = 0.5f + 0.5f * std::sin(temps * 6.0f + indice);
            sf::RectangleShape cadre({TAILLE_CASE - 8.0f, TAILLE_CASE - 8.0f});
            cadre.setOrigin({(TAILLE_CASE - 8.0f) / 2.0f, (TAILLE_CASE - 8.0f) / 2.0f});
            cadre.setPosition(versEcran(*zone));
            cadre.setFillColor(sf::Color::Transparent);
            cadre.setOutlineThickness(3.0f);
            cadre.setOutlineColor(avecAlpha(melanger(identite, sf::Color::White, 0.25f),
                                            0.45f + 0.5f * pulsation));
            cible.draw(cadre);
        }

        // Trajet prevu : pointilles depuis la position actuelle.
        std::vector<sf::Vector2f> points;
        points.push_back(versEcran(drone.getPositionAffichee()));
        if (drone.estEnSegment())
            points.push_back(versEcran(drone.getCase()));
        for (const Case& c : drone.getChemin())
            points.push_back(versEcran(c));

        if (points.size() < 2)
            continue;
        const sf::Color couleur = avecAlpha(melanger(identite, sf::Color::White, 0.2f), choisi ? 0.9f : 0.55f);
        sf::CircleShape point(choisi ? 2.8f : 2.2f);
        point.setOrigin({point.getRadius(), point.getRadius()});
        point.setFillColor(couleur);
        for (std::size_t i = 0; i + 1 < points.size(); ++i)
        {
            const sf::Vector2f a = points[i];
            const sf::Vector2f b = points[i + 1];
            const sf::Vector2f d = b - a;
            const float longueur = std::sqrt(d.x * d.x + d.y * d.y);
            for (float t = 10.0f; t < longueur; t += 11.0f)
            {
                point.setPosition(a + d * (t / longueur));
                cible.draw(point);
            }
        }
        // Destination finale.
        sf::CircleShape fin(7.0f);
        fin.setOrigin({7.0f, 7.0f});
        fin.setPosition(points.back());
        fin.setFillColor(sf::Color::Transparent);
        fin.setOutlineThickness(2.5f);
        fin.setOutlineColor(couleur);
        cible.draw(fin);
    }
}

void InterfaceSFML::dessinerDroneSurCarte(sf::RenderTarget& cible, std::size_t indice)
{
    const AgentDrone& agent = simulation.getAgent(indice);
    const Drone& drone = agent.getDrone();
    const bool choisi = indice == simulation.getIndiceSelection();
    const sf::Color identite = couleurIdentite(indice);
    const float helices = vitesseHelices[indice];
    const sf::Vector2f position = versEcran(drone.getPositionAffichee());
    const float altitude = drone.getAltitude();
    const float hauteur = borner(altitude / Drone::ALTITUDE_SECURITE, 0.0f, 1.3f);

    // Plus le drone monte, plus il parait grand (il se rapproche de la camera).
    const float echelle = 0.36f + 0.12f * hauteur;

    // Drone selectionne : cercle a sa couleur, qui respire doucement.
    if (choisi)
    {
        const float rayon = 40.0f + 8.0f * hauteur + 2.0f * std::sin(temps * 4.0f);
        sf::CircleShape anneau(rayon);
        anneau.setOrigin({rayon, rayon});
        anneau.setPosition(position);
        anneau.setFillColor(avecAlpha(identite, 0.10f));
        anneau.setOutlineThickness(2.5f);
        anneau.setOutlineColor(avecAlpha(identite, 0.85f));
        cible.draw(anneau);
    }

    // Souffle des helices sur le sol au decollage et a l'atterrissage.
    if (altitude > 0.05f && altitude < 8.0f && helices > 0.15f)
    {
        const float intensite = (1.0f - altitude / 8.0f) * helices;
        for (int i = 0; i < 3; ++i)
        {
            const float phase = std::fmod(temps * 1.6f + i / 3.0f, 1.0f);
            const float rayon = 22.0f + phase * 26.0f;
            sf::CircleShape anneau(rayon);
            anneau.setOrigin({rayon, rayon});
            anneau.setPosition(position);
            anneau.setFillColor(sf::Color::Transparent);
            anneau.setOutlineThickness(2.0f);
            anneau.setOutlineColor(avecAlpha(sf::Color(220, 230, 200), (1.0f - phase) * 0.5f * intensite));
            cible.draw(anneau);
        }
    }

    // Ombre portee : reste au sol et s'ecarte du drone quand il monte (idee V1).
    sf::Transform transformOmbre;
    transformOmbre.translate(position + sf::Vector2f(altitude * 0.55f, altitude * 0.75f))
        .rotate(sf::degrees(drone.getCap()))
        .scale({echelle * 0.92f, echelle * 0.92f});
    dessinerSilhouette(cible, sf::RenderStates(transformOmbre),
                       sf::Color(0, 0, 0, static_cast<std::uint8_t>(95.0f - 35.0f * std::min(hauteur, 1.0f))));

    // Drone oriente selon son cap.
    sf::Transform transformDrone;
    transformDrone.translate(position)
        .rotate(sf::degrees(drone.getCap()))
        .scale({echelle, echelle});
    dessinerQuadricoptere(cible, sf::RenderStates(transformDrone), angleHelices[indice], helices,
                          couleurVoyant(drone), identite);

    // Observation en cours : anneau de progression autour du drone.
    const float progression = agent.getProgressionObservation();
    if (progression >= 0.0f)
    {
        const int total = 32;
        const int allumes = static_cast<int>(progression * total);
        sf::CircleShape point(3.0f);
        point.setOrigin({3.0f, 3.0f});
        for (int i = 0; i < total; ++i)
        {
            const float a = -1.5708f + i * 6.2832f / total;
            point.setPosition(position + sf::Vector2f(std::cos(a), std::sin(a)) * 44.0f);
            point.setFillColor(i < allumes ? sf::Color(120, 255, 150) : sf::Color(255, 255, 255, 50));
            cible.draw(point);
        }
    }
}

// Etiquette du nom au-dessus du drone. Dessinee apres TOUS les drones, pour
// qu'un drone voisin ne la masque jamais.
void InterfaceSFML::dessinerEtiquette(sf::RenderTarget& cible, std::size_t indice)
{
    const Drone& drone = simulation.getAgent(indice).getDrone();
    const bool choisi = indice == simulation.getIndiceSelection();
    const sf::Color identite = couleurIdentite(indice);
    const float hauteur = borner(drone.getAltitude() / Drone::ALTITUDE_SECURITE, 0.0f, 1.3f);
    const sf::Vector2f centre = versEcran(drone.getPositionAffichee());
    sf::Vector2f etiquette = centre + sf::Vector2f(0.0f, -30.0f - 14.0f * hauteur);
    // Pres du bord haut de la carte : l'etiquette passe sous le drone.
    if (etiquette.y < ORIGINE_CARTE.y + 9.0f)
        etiquette = centre + sf::Vector2f(0.0f, 30.0f + 14.0f * hauteur);

    sf::Text texte(policeGras, utf8(drone.getNom()), 11);
    const sf::FloatRect bornes = texte.getLocalBounds();
    sf::RectangleShape fond({bornes.size.x + 10.0f, 15.0f});
    fond.setOrigin({fond.getSize().x / 2.0f, 7.5f});
    fond.setPosition(etiquette);
    fond.setFillColor(avecAlpha(melanger(sf::Color(15, 25, 35), identite, choisi ? 0.55f : 0.3f), 0.85f));
    fond.setOutlineThickness(1.0f);
    fond.setOutlineColor(identite);
    cible.draw(fond);
    texte.setOrigin({bornes.position.x + bornes.size.x / 2.0f, bornes.position.y + bornes.size.y / 2.0f});
    texte.setPosition(etiquette);
    texte.setFillColor(sf::Color::White);
    cible.draw(texte);
}

void InterfaceSFML::dessinerPanneau(sf::RenderTarget& cible)
{
    const std::size_t indice = simulation.getIndiceSelection();
    const AgentDrone& agent = simulation.getAgent(indice);
    const Drone& drone = agent.getDrone();
    const EtatDrone etat = drone.getEtat();
    const float x = X_PANNEAU + 16.0f;

    dessinerBandeauDrones(cible);
    if (vuePlateforme)
    {
        dessinerTableauDeBord(cible);
        dessinerCommandes(cible);
        return;
    }

    // --- Identite, role et etat du drone selectionne ------------------------
    dessinerCarteFond(cible, {{X_PANNEAU, 64.0f}, {LARGEUR_PANNEAU, 92.0f}});
    sf::RectangleShape lisere({4.0f, 92.0f});
    lisere.setPosition({X_PANNEAU, 64.0f});
    lisere.setFillColor(couleurIdentite(indice));
    cible.draw(lisere);
    ecrire(cible, drone.getNom(), {x, 70.0f}, 24, TEXTE_PRINCIPAL, true);
    // Le role commence juste apres le nom, quelle que soit sa longueur.
    const float largeurNom = sf::Text(policeGras, utf8(drone.getNom()), 24).getLocalBounds().size.x;
    ecrire(cible, agent.getRole(), {x + largeurNom + 16.0f, 80.0f}, 13,
           melanger(couleurIdentite(indice), sf::Color::White, 0.35f));
    ecrire(cible, drone.getIdentifiant() + " · " + drone.getModele(), {x, 104.0f}, 15, TEXTE_SECONDAIRE);

    // Badge d'etat : flash a chaque changement d'etat.
    const float flash = borner(1.0f - (temps - instantChangementEtat) / 0.8f, 0.0f, 1.0f);
    const sf::Color couleur = couleurEtat(etat);
    sf::RectangleShape badge({230.0f, 40.0f});
    badge.setOrigin({115.0f, 20.0f});
    badge.setPosition({X_PANNEAU + LARGEUR_PANNEAU - 135.0f, 92.0f});
    badge.setScale({1.0f + 0.08f * flash, 1.0f + 0.08f * flash});
    badge.setFillColor(melanger(melanger(FOND_CARTE_PANNEAU, couleur, 0.35f), sf::Color::White, 0.5f * flash));
    badge.setOutlineThickness(2.0f);
    badge.setOutlineColor(couleur);
    cible.draw(badge);
    ecrire(cible, libelleEtat(etat), badge.getPosition(), 18, sf::Color::White, true, true);

    // Precision sur la phase en cours.
    std::string detail;
    switch (etat)
    {
    case EtatDrone::Eteint:      detail = "Appuyez sur D pour démarrer"; break;
    case EtatDrone::Repos:       detail = "Prêt · P pour préparer le vol"; break;
    case EtatDrone::Preparation: detail = "Moteurs armés · ESPACE pour décoller"; break;
    case EtatDrone::EnVol:
        detail = drone.estStabilise() ? "Vol stationnaire · flèches pour se déplacer"
                                      : formater("Montée : %.0f / %.0f m", drone.getAltitude(), Drone::ALTITUDE_SECURITE);
        break;
    case EtatDrone::EnMission:
        if (agent.estCoordinateur())
            detail = drone.getCase() == simulation.getCarte().getPointRelais()
                         ? "Coordination de l'équipe · poste relais"
                         : "Vol vers le point relais";
        else if (const auto& tache = agent.getTacheCourante())
            detail = (simulation.getProgressionObservation() >= 0.0f ? "" : "Vol · ")
                     + libelleTache(*tache)
                     + (simulation.getProgressionObservation() >= 0.0f ? "…" : "");
        else if (agent.estEnVeille())
            detail = "Veille : toutes les tâches sont à jour";
        else
            detail = "En attente d'une tâche";
        break;
    case EtatDrone::Retour:
        detail = formater("Retour : %.0f case(s) restante(s)",
                          static_cast<double>(drone.getChemin().size() + (drone.estEnSegment() ? 1 : 0)));
        break;
    case EtatDrone::Atterrissage: detail = formater("Descente : %.0f m", drone.getAltitude()); break;
    case EtatDrone::Recharge:     detail = "Recharge sur la base…"; break;
    case EtatDrone::Defaut:
        detail = drone.estEnDescenteUrgence() ? "Descente d'urgence en cours"
                                              : "Posé · T = récupération logicielle";
        break;
    }
    if (drone.estEnAttente())
        detail = "En attente : un autre drone occupe la case suivante";
    if (agent.estEnAttenteReseau())
        detail = formater("Connexion perdue · attente du réseau (%.0f s)",
                          std::max(0.0, static_cast<double>(AgentDrone::ATTENTE_RECONNEXION
                                                            - (simulation.getTemps() - agent.getDebutAttenteReseau()))));
    ecrire(cible, detail, {x, 128.0f}, 14, couleur);

    // --- Telemetrie ---------------------------------------------------------
    dessinerCarteFond(cible, {{X_PANNEAU, 164.0f}, {LARGEUR_PANNEAU, 148.0f}});
    const float batterie = drone.getBatterie();
    ecrire(cible, "Batterie", {x, 172.0f}, 14, TEXTE_SECONDAIRE);

    const sf::Vector2f positionJauge{x, 194.0f};
    const float largeurJauge = 330.0f;
    sf::RectangleShape jauge({largeurJauge, 20.0f});
    jauge.setPosition(positionJauge);
    jauge.setFillColor(sf::Color(55, 62, 74));
    cible.draw(jauge);

    sf::Color couleurBatterie = batterie > 50.0f
        ? melanger(sf::Color(230, 170, 60), sf::Color(70, 190, 110), (batterie - 50.0f) / 50.0f)
        : melanger(sf::Color(220, 65, 65), sf::Color(230, 170, 60), (batterie - 25.0f) / 25.0f);
    const bool enVol = drone.getAltitude() > 0.0f;
    if (batterie <= Drone::SEUIL_BATTERIE_FAIBLE && enVol && std::sin(temps * 9.0f) < 0.0f)
        couleurBatterie = melanger(couleurBatterie, sf::Color::White, 0.35f);
    sf::RectangleShape niveau({largeurJauge * batterie / 100.0f, 20.0f});
    niveau.setPosition(positionJauge);
    niveau.setFillColor(couleurBatterie);
    cible.draw(niveau);

    // Repere : energie necessaire pour rentrer a la base.
    const float besoin = borner(simulation.getBesoinRetour(), 0.0f, 100.0f);
    sf::RectangleShape repere({2.0f, 28.0f});
    repere.setPosition(positionJauge + sf::Vector2f(largeurJauge * besoin / 100.0f - 1.0f, -4.0f));
    repere.setFillColor(sf::Color::White);
    cible.draw(repere);

    ecrire(cible, formater("%.0f %%", batterie), {x + largeurJauge + 12.0f, 190.0f}, 18, TEXTE_PRINCIPAL, true);
    ecrire(cible, formater("réserve retour %.0f %%", besoin), {x + largeurJauge + 76.0f, 194.0f}, 13, TEXTE_SECONDAIRE);

    const float vitesseMs = drone.getVitesse() * 10.0f;   // 1 case = 10 m
    ecrire(cible, formater("Altitude  %.1f m", drone.getAltitude()), {x, 224.0f}, 15, TEXTE_PRINCIPAL);
    ecrire(cible, formater("Vitesse  %.1f m/s", vitesseMs), {x + 175.0f, 224.0f}, 15, TEXTE_PRINCIPAL);
    ecrire(cible, formater("Cap  %03.0f° ", drone.getCap()) + pointCardinal(drone.getCap()),
           {x + 355.0f, 224.0f}, 15, TEXTE_PRINCIPAL);

    const Point2 p = drone.getPositionAffichee();
    ecrire(cible, formater("Position  x = %.0f m   y = %.0f m", p.x * 10.0, p.y * 10.0) + "   (case "
                      + std::to_string(drone.getPositionX()) + ", " + std::to_string(drone.getPositionY()) + ")",
           {x, 252.0f}, 15, TEXTE_PRINCIPAL);
    // TD7 : taches de l'equipe realisees il y a moins du delai de surveillance.
    int tachesAJour = 0;
    for (const Tache& tache : simulation.getTaches())
        if (tache.derniereRealisation >= 0.0f
            && simulation.getTemps() - tache.derniereRealisation < Simulation::DELAI_REOBSERVATION)
            ++tachesAJour;
    ecrire(cible, "Tâches à jour  " + std::to_string(tachesAJour) + " / "
                      + std::to_string(simulation.getTaches().size()),
           {x + 380.0f, 252.0f}, 15, TEXTE_PRINCIPAL);

    // --- Capteurs (TD5) : dernieres mesures recues par la centrale ----------
    ecrire(cible, "Capteurs", {x, 282.0f}, 14, TEXTE_SECONDAIRE, true);
    float xCapteur = x + 85.0f;
    for (const Mesure& mesure : simulation.getCapteurs().getMesures())
    {
        const bool chaud = mesure.valide && mesure.unite == "°C"
                           && mesure.valeur >= Simulation::SEUIL_TEMPERATURE - 5.0;
        sf::CircleShape voyant(5.0f);
        voyant.setOrigin({5.0f, 5.0f});
        voyant.setPosition({xCapteur, 292.0f});
        voyant.setFillColor(!mesure.valide ? sf::Color(220, 65, 65)
                                           : (chaud ? sf::Color(230, 170, 60) : sf::Color(70, 190, 110)));
        cible.draw(voyant);

        const std::string nom = mesure.nom == "Temperature" ? "Température" : mesure.nom;
        const std::string texte = mesure.valide ? nom + "  " + formater("%.1f ", mesure.valeur) + mesure.unite
                                                : nom + "  PANNE";
        sf::Color couleurTexte = TEXTE_PRINCIPAL;
        if (!mesure.valide)
            couleurTexte = std::sin(temps * 8.0f) < 0.0f ? sf::Color(240, 110, 100) : sf::Color(200, 80, 75);
        ecrire(cible, texte, {xCapteur + 12.0f, 282.0f}, 15, couleurTexte, !mesure.valide);
        xCapteur += 225.0f;
    }

    // --- Vue laterale (V1) --------------------------------------------------
    dessinerVueLaterale(cible, {{X_PANNEAU, 320.0f}, {LARGEUR_PANNEAU, 172.0f}});

    // --- TD8 : BFS et A* compares sur le trajet en cours --------------------
    {
        const bool aEtoile = simulation.getAlgorithme() == Algorithme::AEtoile;
        std::string texte = "Itinéraire : " + nomAlgorithme(simulation.getAlgorithme());
        if (!drone.getChemin().empty())
        {
            const Carte& carte = simulation.getCarte();
            const Case depart = drone.getCase();
            const Case arrivee = drone.getChemin().back();
            const ResultatRecherche bfs = carte.rechercherBFS(depart, arrivee);
            const ResultatRecherche etoile = carte.rechercherAEtoile(depart, arrivee);
            if (bfs.chemin && etoile.chemin)
                texte += formater(" · %.0f cases · explorées : A* %.0f / BFS %.0f",
                                  static_cast<double>(etoile.chemin->size()),
                                  etoile.casesExplorees, bfs.casesExplorees);
        }
        const float largeur = sf::Text(policeGras, utf8(texte), 13).getLocalBounds().size.x;
        ecrire(cible, texte, {X_PANNEAU + LARGEUR_PANNEAU - largeur - 14.0f, 326.0f}, 13,
               aEtoile ? sf::Color(120, 210, 240) : TEXTE_SECONDAIRE, true);
    }

    // --- Journal ------------------------------------------------------------
    dessinerCarteFond(cible, {{X_PANNEAU, 500.0f}, {LARGEUR_PANNEAU, 116.0f}});
    ecrire(cible, "Journal", {x, 504.0f}, 14, TEXTE_SECONDAIRE, true);
    // TD7 : qui coordonne l'equipe en ce moment.
    const std::string coordinateur = simulation.getCoordinateur();
    const bool parDelta = coordinateur != IDENTIFIANT_BASE;
    ecrire(cible, std::string("Coordinateur : ") + (parDelta ? "Delta" : "la base"),
           {x + 380.0f, 505.0f}, 13, parDelta ? couleurIdentite(3) : TEXTE_SECONDAIRE, true);
    float yJournal = 524.0f;
    const auto& journal = simulation.getJournal();
    const std::size_t debut = journal.size() > 5 ? journal.size() - 5 : 0;
    for (std::size_t i = debut; i < journal.size(); ++i)
    {
        const bool dernier = i + 1 == journal.size();
        const bool refus = journal[i].find("Refuse") != std::string::npos;
        sf::Color c = refus ? sf::Color(240, 140, 120) : (dernier ? TEXTE_PRINCIPAL : TEXTE_SECONDAIRE);
        // Ligne trop longue (quatre drones, messages detailles) : on la coupe.
        std::string ligne = journal[i];
        if (ligne.size() > 84)
            ligne = ligne.substr(0, 81) + "...";
        ecrire(cible, ligne, {x, yJournal}, 13, c);
        yJournal += 17.0f;
    }

    dessinerCommandes(cible);
}

// =============================================================================
//  TD9 : tableau de bord de la plateforme centrale
// =============================================================================
namespace
{
// Couleurs d'etat (reservees : jamais utilisees pour identifier un drone),
// toujours accompagnees d'un texte.
const sf::Color ETAT_BON(70, 190, 110);
const sf::Color ETAT_ATTENTION(230, 170, 60);
const sf::Color ETAT_CRITIQUE(225, 75, 70);

bool alerteCritique(TypeAlerte type)
{
    return type == TypeAlerte::Defaut || type == TypeAlerte::PanneReseau
           || type == TypeAlerte::CapteurEnPanne || type == TypeAlerte::ConnexionPerdue;
}

std::string accentuerAlerte(TypeAlerte type)
{
    switch (type)
    {
    case TypeAlerte::Defaut:      return "Défaut";
    case TypeAlerte::PanneReseau: return "Panne réseau";
    default:                      return nomAlerte(type);
    }
}

std::string couper(const std::string& texte, std::size_t longueur)
{
    return texte.size() > longueur ? texte.substr(0, longueur - 3) + "..." : texte;
}
} // namespace

void InterfaceSFML::dessinerTableauDeBord(sf::RenderTarget& cible)
{
    const PlateformeCentrale& p = simulation.getPlateforme();
    const float x = X_PANNEAU + 16.0f;
    auto nomDrone = [&p](const std::string& identifiant) {
        const FicheDrone* fiche = p.trouverDrone(identifiant);
        return fiche ? fiche->nom : identifiant;
    };

    // --- Titre ----------------------------------------------------------------
    dessinerCarteFond(cible, {{X_PANNEAU, 64.0f}, {LARGEUR_PANNEAU, 40.0f}});
    ecrire(cible, "PLATEFORME CENTRALE · tableau de bord", {x, 72.0f}, 17, TEXTE_PRINCIPAL, true);
    ecrire(cible, "V : retour au pilotage", {X_PANNEAU + LARGEUR_PANNEAU - 160.0f, 76.0f}, 12,
           TEXTE_SECONDAIRE);

    // --- Indicateurs : cinq tuiles de chiffres ------------------------------
    struct Tuile
    {
        int valeur;
        const char* libelle;
        bool alerte;
    };
    const Tuile tuiles[] = {
        {p.getNombreDrones(), "Drones\nenregistrés", false},
        {p.getNombreDisponibles(), "Drones\ndisponibles", false},
        {p.getNombreMissions(StatutMission::EnCours), "Missions\nen cours", false},
        {p.getNombreMissions(StatutMission::Terminee), "Missions\nterminées", false},
        {p.getNombreAlertes(), "Alertes\n(total)", true},
    };
    const float ecart = 8.0f;
    const float largeurTuile = (LARGEUR_PANNEAU - 4.0f * ecart) / 5.0f;
    for (std::size_t i = 0; i < 5; ++i)
    {
        const sf::Vector2f coin{X_PANNEAU + i * (largeurTuile + ecart), 112.0f};
        dessinerCarteFond(cible, {coin, {largeurTuile, 78.0f}});
        if (tuiles[i].alerte && tuiles[i].valeur > 0)
        {
            sf::RectangleShape bande({largeurTuile, 3.0f});
            bande.setPosition(coin);
            bande.setFillColor(ETAT_ATTENTION);
            cible.draw(bande);
        }
        ecrire(cible, std::to_string(tuiles[i].valeur), coin + sf::Vector2f(12.0f, 6.0f), 28,
               TEXTE_PRINCIPAL, true);
        ecrire(cible, tuiles[i].libelle, coin + sf::Vector2f(12.0f, 42.0f), 12, TEXTE_SECONDAIRE);
    }

    // --- Niveaux de batterie ------------------------------------------------
    dessinerCarteFond(cible, {{X_PANNEAU, 198.0f}, {LARGEUR_PANNEAU, 118.0f}});
    ecrire(cible, "Niveaux de batterie", {x, 203.0f}, 14, TEXTE_SECONDAIRE, true);
    const float xBarre = x + 80.0f;
    const float largeurBarre = 290.0f;
    float y = 228.0f;
    for (const FicheDrone& d : p.getDrones())
    {
        ecrire(cible, d.nom, {x, y - 3.0f}, 14, TEXTE_PRINCIPAL, true);
        sf::RectangleShape fond({largeurBarre, 10.0f});
        fond.setPosition({xBarre, y + 2.0f});
        fond.setFillColor(sf::Color(55, 62, 74));
        cible.draw(fond);
        const sf::Color couleur = d.batterie > 50.0f ? ETAT_BON
                                  : (d.batterie > Drone::SEUIL_BATTERIE_FAIBLE ? ETAT_ATTENTION : ETAT_CRITIQUE);
        sf::RectangleShape niveau({largeurBarre * borner(d.batterie, 0.0f, 100.0f) / 100.0f, 10.0f});
        niveau.setPosition({xBarre, y + 2.0f});
        niveau.setFillColor(couleur);
        cible.draw(niveau);
        // Repere du seuil de batterie faible.
        sf::RectangleShape seuil({2.0f, 16.0f});
        seuil.setPosition({xBarre + largeurBarre * Drone::SEUIL_BATTERIE_FAIBLE / 100.0f - 1.0f, y - 1.0f});
        seuil.setFillColor(TEXTE_SECONDAIRE);
        cible.draw(seuil);

        ecrire(cible, formater("%.0f %%", d.batterie), {xBarre + largeurBarre + 10.0f, y - 3.0f}, 14,
               TEXTE_PRINCIPAL, true);
        ecrire(cible, libelleEtat(d.etat) + (d.disponible ? " · disponible" : ""),
               {xBarre + largeurBarre + 62.0f, y - 1.0f}, 12, TEXTE_SECONDAIRE);
        y += 21.0f;
    }

    // --- Alertes (situations anormales) -------------------------------------
    dessinerCarteFond(cible, {{X_PANNEAU, 324.0f}, {LARGEUR_PANNEAU, 128.0f}});
    ecrire(cible, "Alertes récentes", {x, 329.0f}, 14, TEXTE_SECONDAIRE, true);
    const auto& alertes = p.getAlertes();
    if (alertes.empty())
        ecrire(cible, "Aucune situation anormale.", {x, 354.0f}, 13, TEXTE_SECONDAIRE);
    y = 352.0f;
    for (std::size_t n = 0; n < 5 && n < alertes.size(); ++n)
    {
        const Alerte& a = alertes[alertes.size() - 1 - n];   // la plus recente d'abord
        const sf::Color couleur = alerteCritique(a.type) ? ETAT_CRITIQUE : ETAT_ATTENTION;
        // Icone : pastille avec "!" (la couleur n'est jamais seule).
        sf::CircleShape icone(7.0f);
        icone.setOrigin({7.0f, 7.0f});
        icone.setPosition({x + 7.0f, y + 9.0f});
        icone.setFillColor(couleur);
        cible.draw(icone);
        ecrire(cible, "!", {x + 7.0f, y + 8.0f}, 12, sf::Color::White, true, true);
        ecrire(cible, "[" + texteDate(a.date) + "]  " + accentuerAlerte(a.type), {x + 22.0f, y}, 13,
               TEXTE_PRINCIPAL, true);
        const std::string qui = a.drone.empty() ? "système" : nomDrone(a.drone);
        ecrire(cible, couper(qui + " · " + a.description, 52), {x + 200.0f, y + 1.0f}, 12, TEXTE_SECONDAIRE);
        y += 19.0f;
    }

    // --- Rapports recus -------------------------------------------------------
    dessinerCarteFond(cible, {{X_PANNEAU, 460.0f}, {LARGEUR_PANNEAU, 100.0f}});
    const auto& rapports = p.getRapports();
    ecrire(cible, "Derniers rapports reçus (" + std::to_string(rapports.size()) + ")", {x, 465.0f}, 14,
           TEXTE_SECONDAIRE, true);
    if (rapports.empty())
        ecrire(cible, "Aucun rapport : lancez une mission (M ou J).", {x, 490.0f}, 13, TEXTE_SECONDAIRE);
    y = 488.0f;
    for (std::size_t n = 0; n < 4 && n < rapports.size(); ++n)
    {
        const FicheRapport& r = rapports[rapports.size() - 1 - n];
        const bool anomalie = r.resultat.find("ANOMALIE") != std::string::npos;
        ecrire(cible, "[" + texteDate(r.dateTransmission) + "]  " + r.mission + " · " + nomDrone(r.drone),
               {x, y}, 13, TEXTE_PRINCIPAL);
        ecrire(cible, couper(r.resultat, 48), {x + 190.0f, y}, 13,
               anomalie ? sf::Color(240, 150, 90) : TEXTE_SECONDAIRE, anomalie);
        y += 17.0f;
    }

    // --- Module d'analyse -----------------------------------------------------
    dessinerCarteFond(cible, {{X_PANNEAU, 568.0f}, {LARGEUR_PANNEAU, 48.0f}});
    std::string zones;
    for (const Case& c : p.getZonesASurveiller())
        zones += " (" + std::to_string(c.x) + ", " + std::to_string(c.y) + ")";
    ecrire(cible,
           formater("Analyse : %.0f %% d'anomalies (%.0f / %.0f observations)", p.getTauxAnomalies() * 100.0,
                    p.getNombreAnomalies(), p.getNombreObservations())
               + "   ·   Zones à surveiller :" + (zones.empty() ? " aucune" : zones),
           {x, 573.0f}, 13, TEXTE_PRINCIPAL);
    ecrire(cible,
           "Base de données : " + std::to_string(p.getMissions().size()) + " missions, "
               + std::to_string(p.getHistorique().size())
               + " opérations · sauvegarde auto (30 s et à la fermeture) · S = maintenant",
           {x, 593.0f}, 12, TEXTE_SECONDAIRE);
}

void InterfaceSFML::dessinerCommandes(sf::RenderTarget& cible)
{
    const float x = X_PANNEAU + 16.0f;
    dessinerCarteFond(cible, {{X_PANNEAU, 624.0f}, {LARGEUR_PANNEAU, 80.0f}});
    ecrire(cible, "D démarrer   X arrêter   P préparer   ESPACE décoller / atterrir   V tableau de bord   S export",
           {x, 630.0f}, 13, TEXTE_SECONDAIRE);
    ecrire(cible, "TAB / 1-4 choisir   Flèches déplacer   M mission   J équipe   R retour   C recharger",
           {x, 652.0f}, 13, TEXTE_SECONDAIRE);
    ecrire(cible, "F défaut   T récup.   K capteur   N panne réseau   E statut   A BFS / A*   ÉCHAP quitter",
           {x, 674.0f}, 13, TEXTE_SECONDAIRE);
}

// Vue de cote : la scene de la V1 (plateforme, ombre, drone qui s'eleve)
// conservee telle quelle, a l'echelle, avec une echelle d'altitude.
void InterfaceSFML::dessinerVueLaterale(sf::RenderTarget& cible, sf::FloatRect zone)
{
    dessinerCarteFond(cible, zone);
    ecrire(cible, "Vue latérale · représentation V1", {zone.position.x + 16.0f, zone.position.y + 6.0f},
           14, TEXTE_SECONDAIRE, true);

    const Drone& drone = simulation.getDrone();
    const float sol = zone.position.y + zone.size.y - 46.0f;
    const sf::Vector2f centre{zone.position.x + 170.0f, sol};
    const float echelle = 0.30f;
    // L'echelle 0..40 m occupe toute la hauteur disponible sous le titre.
    const float pixelsParMetre = (zone.size.y - 46.0f - 30.0f) / 40.0f;

    sf::Transform scene;
    scene.translate(centre).scale({echelle, echelle});
    dessinerPlateformeV1(cible, sf::RenderStates(scene));

    // Ombre de la V1 : reste sur la plateforme, s'estompe avec l'altitude.
    const float altitude = drone.getAltitude();
    sf::CircleShape ombre(43.0f);
    ombre.setOrigin({43.0f, 43.0f});
    ombre.setPosition({0.0f, 35.0f});
    ombre.setFillColor(sf::Color(0, 0, 0, static_cast<std::uint8_t>(75.0f - altitude)));
    cible.draw(ombre, sf::RenderStates(scene));

    sf::Transform transformDrone;
    transformDrone.translate(centre + sf::Vector2f(0.0f, -altitude * pixelsParMetre)).scale({echelle, echelle});
    const std::size_t indice = simulation.getIndiceSelection();
    dessinerQuadricoptere(cible, sf::RenderStates(transformDrone), angleHelices[indice], vitesseHelices[indice],
                          couleurVoyant(drone), couleurIdentite(indice));

    // Echelle d'altitude graduee.
    const float xEchelle = zone.position.x + 330.0f;
    trait(cible, {xEchelle, sol}, {xEchelle, sol - 40.0f * pixelsParMetre}, 2.0f, TEXTE_SECONDAIRE);
    for (int m = 0; m <= 40; m += 10)
    {
        const float y = sol - m * pixelsParMetre;
        trait(cible, {xEchelle - 6.0f, y}, {xEchelle + 6.0f, y}, 2.0f, TEXTE_SECONDAIRE);
        ecrire(cible, std::to_string(m) + " m", {xEchelle + 12.0f, y - 9.0f}, 12, TEXTE_SECONDAIRE);
    }
    // Altitude de securite.
    const float ySecurite = sol - Drone::ALTITUDE_SECURITE * pixelsParMetre;
    for (float xs = zone.position.x + 70.0f; xs < xEchelle - 8.0f; xs += 12.0f)
        trait(cible, {xs, ySecurite}, {xs + 6.0f, ySecurite}, 1.5f, avecAlpha(JAUNE_BASE, 0.6f));

    // Curseur d'altitude actuelle.
    sf::ConvexShape curseur(3);
    curseur.setPoint(0, {0.0f, 0.0f});
    curseur.setPoint(1, {-12.0f, -7.0f});
    curseur.setPoint(2, {-12.0f, 7.0f});
    curseur.setPosition({xEchelle - 4.0f, sol - altitude * pixelsParMetre});
    curseur.setFillColor(couleurEtat(drone.getEtat()));
    cible.draw(curseur);

    // Informations verticales.
    const float xInfo = zone.position.x + 410.0f;
    ecrire(cible, formater("%.1f m", altitude), {xInfo, zone.position.y + 50.0f}, 26, TEXTE_PRINCIPAL, true);
    const float vz = drone.getVitesseVerticale();
    ecrire(cible, vz > 0.05f ? formater("montée %.1f m/s", vz)
                             : (vz < -0.05f ? formater("descente %.1f m/s", -vz) : std::string("stable")),
           {xInfo, zone.position.y + 88.0f}, 15, TEXTE_SECONDAIRE);
    ecrire(cible, formater("sécurité %.0f m", Drone::ALTITUDE_SECURITE),
           {xInfo, zone.position.y + 112.0f}, 13, avecAlpha(JAUNE_BASE, 0.9f));
    ecrire(cible, formater("hélices %.0f %%", vitesseHelices[indice] * 100.0f),
           {xInfo, zone.position.y + 134.0f}, 13, TEXTE_SECONDAIRE);
}

// =============================================================================
//  Mode capture : scenario automatique + images + controle de continuite
// =============================================================================
int InterfaceSFML::capturer(const std::string& dossier)
{
    // Sortie non tamponnee : le rapport s'affiche meme si le pilote OpenGL
    // termine le processus avant le vidage normal des tampons.
    std::cout << std::unitbuf;

    sf::ContextSettings reglages;
    reglages.antiAliasingLevel = 4;
    sf::RenderTexture rendu;
    if (!rendu.resize({LARGEUR_FENETRE, HAUTEUR_FENETRE}, reglages))
    {
        std::cerr << "Erreur : rendu hors ecran impossible.\n";
        return 1;
    }

    const Drone& drone = simulation.getDrone();
    int imagesEnregistrees = 0;

    auto photo = [&](const std::string& nom) {
        rendu.clear();
        dessiner(rendu);
        rendu.display();
        const std::string chemin = dossier + "/" + nom + ".png";
        if (rendu.getTexture().copyToImage().saveToFile(chemin))
        {
            ++imagesEnregistrees;
            std::cout << "  image : " << chemin << '\n';
        }
    };
    auto immobile = [&drone]() { return drone.estStabilise() && !drone.estEnDeplacement(); };

    // Etapes du scenario (executees dans l'ordre, chacune quand sa condition est vraie).
    struct Etape
    {
        std::function<bool()> condition;
        std::function<void()> action;
    };
    int nbDeplacements = 0;
    const Direction trajetManuel[] = {Direction::Nord, Direction::Nord, Direction::Est,
                                      Direction::Est, Direction::Est, Direction::Est};
    // Comme une fleche maintenue : etape suivante ajoutee avant la fin de la case.
    auto pretPourEtapeSuivante = [&]() {
        return drone.getEtat() == EtatDrone::EnVol && drone.estStabilise() && drone.getChemin().empty()
               && (!drone.estEnSegment() || drone.getProgressionSegment() > 0.55f);
    };

    std::vector<Etape> scenario = {
        {[&] { return temps > 0.4f; }, [&] { simulation.demarrer(); }},
        {[&] { return temps > 0.9f; }, [&] { simulation.preparer(); }},
        {[&] { return temps > 1.6f; }, [&] { photo("00_preparation"); simulation.decoller(); }},
    };
    for (int i = 0; i < 6; ++i)
        scenario.push_back({pretPourEtapeSuivante, [&, i] {
                                if (simulation.deplacer(trajetManuel[i]))
                                    ++nbDeplacements;
                            }});
    scenario.insert(scenario.end(), {
        {immobile, [&] { photo("05_fin_vol_manuel"); simulation.demanderRetour(); }},
        {[&] { return drone.getEtat() == EtatDrone::Repos; }, [&] { simulation.preparer(); }},
        {[&] { return drone.getEtat() == EtatDrone::Preparation; }, [&] { simulation.decoller(); }},
        {immobile, [&] { simulation.lancerMission(); }},
        {[&] { return simulation.getObservations().size() >= 3 && drone.estEnSegment()
                      && drone.getProgressionSegment() > 0.4f; },
         [&] { simulation.simulerDefaut(); }},
        {[&] { return drone.getAltitude() <= 0.0f; },
         [&] { photo("12_defaut_au_sol"); simulation.recupererDrone(); photo("13_recuperation_logicielle"); }},
    });

    // Fin du scenario (TD7) : touche J, l'equipe decolle et s'organise seule.
    std::size_t realisationsAvant = 0;
    scenario.insert(scenario.end(), {
        {[&] { return simulation.getTemps() - simulation.getInstantRecuperation() > 3.5f; },
         [&] {
             realisationsAvant = simulation.getHistorique().size();
             simulation.lancerScenarioEquipe();
             simulation.selectionner(3);   // Delta selectionne pour la photo
         }},
        {[&] { return simulation.getHistorique().size() >= realisationsAvant + 4
                      && simulation.getCoordinateur() != IDENTIFIANT_BASE; },
         [&] { photo("14_equipe_td7"); simulation.selectionner(0); simulation.demanderStatut(); }},
        // TD6 : panne du reseau, puis procedure de securite.
        {[&] { return simulation.getTemps() - simulation.getInstantRecuperation() > 40.0f; },
         [&] { simulation.basculerReseau(); }},
        {[&] { return simulation.getAgent(0).estEnAttenteReseau(); },
         [&] { photo("16_connexion_perdue"); }},
        {[&] { return simulation.getTemps() - simulation.getAgent(0).getDebutAttenteReseau() > 2.0f; },
         [&] { simulation.basculerReseau(); }},
        // TD7 : Gamma rentre, ses taches sont redistribuees.
        {[&] { return !simulation.getAgent(0).estEnAttenteReseau()
                      && simulation.getAgent(2).getTacheCourante().has_value(); },
         [&] { simulation.selectionner(2); simulation.demanderRetour(); }},
        {[&] {
             for (const std::string& ligne : simulation.getJournal())
                 if (ligne.find("reorganisation") != std::string::npos)
                     return true;
             return false;
         },
         [&] {
             photo("17_reorganisation");
             vuePlateforme = true;   // TD9 : la plateforme centrale
             photo("18_tableau_de_bord");
             vuePlateforme = false;
         }},
    });

    // Photos declenchees au bon moment, independamment des etapes.
    std::vector<std::pair<std::function<bool()>, std::string>> photos = {
        {[&] { return drone.getAltitude() > 3.0f; }, "01_decollage_3m"},
        {[&] { return drone.getAltitude() > 15.0f; }, "02_montee_15m"},
        {[&] { return drone.estEnSegment() && drone.getCap() > 35.0f && drone.getCap() < 60.0f; },
         "03_virage_nord_vers_est"},
        {[&] { return drone.getPositionAffichee().x > 2.5f; }, "04_deplacement_est"},
        {[&] { return drone.getEtat() == EtatDrone::Retour && drone.getPositionAffichee().x < 2.5f; },
         "06_retour_en_cours"},
        {[&] { return drone.getEtat() == EtatDrone::Atterrissage && drone.getAltitude() < 14.0f; },
         "07_atterrissage"},
        {[&] { return drone.getEtat() == EtatDrone::Recharge && drone.getBatterie() > 99.0f; },
         "08_recharge"},
        {[&] { return drone.getEtat() == EtatDrone::EnMission && drone.getVitesse() > 1.5f; },
         "09_mission_en_route"},
        {[&] { return simulation.getProgressionObservation() > 0.5f; }, "10_observation"},
        {[&] { return drone.getEtat() == EtatDrone::Defaut && drone.getAltitude() < 18.0f; },
         "11_descente_urgence"},
        {[&] {
             for (const Transmission& t : simulation.getReseau().getTransmissions())
                 if (t.message.type == TypeMessage::Alerte && t.statut == Transmission::Statut::EnCours
                     && simulation.getTemps() - t.depart > 0.15f)
                     return true;
             return false;
         },
         "15_alerte_diffusee"},
    };
    std::vector<bool> photoPrise(photos.size(), false);

    // Boucle a pas fixe (60 images/s) avec mesure des sauts.
    const float dt = 1.0f / 60.0f;
    Point2 precedente = drone.getPositionAffichee();
    float altitudePrecedente = drone.getAltitude();
    float capPrecedent = drone.getCap();
    float sautMaxPosition = 0.0f, sautMaxAltitude = 0.0f, sautMaxCap = 0.0f;
    std::size_t etape = 0;

    while (etape < scenario.size() && temps < 300.0f)
    {
        while (etape < scenario.size() && scenario[etape].condition())
            scenario[etape++].action();

        for (std::size_t i = 0; i < photos.size(); ++i)
        {
            if (!photoPrise[i] && photos[i].first())
            {
                photoPrise[i] = true;
                photo(photos[i].second);
            }
        }

        avancer(dt);

        const Point2 p = drone.getPositionAffichee();
        const bool teleportation = drone.getEtat() == EtatDrone::Eteint;   // recuperation logicielle
        if (!teleportation)
        {
            sautMaxPosition = std::max(sautMaxPosition, std::hypot(p.x - precedente.x, p.y - precedente.y));
            sautMaxAltitude = std::max(sautMaxAltitude, std::fabs(drone.getAltitude() - altitudePrecedente));
            const float dCap = std::fabs(std::fmod(drone.getCap() - capPrecedent + 540.0f, 360.0f) - 180.0f);
            sautMaxCap = std::max(sautMaxCap, dCap);
        }
        precedente = p;
        altitudePrecedente = drone.getAltitude();
        capPrecedent = drone.getCap();
    }

    const float limitePosition = Drone::VITESSE_MAX * dt * 1.01f;
    const float limiteAltitude = Drone::VITESSE_VERTICALE_MAX * dt * 1.01f;
    const float limiteCap = Drone::VITESSE_ROTATION * dt * 1.01f;

    std::cout << "\nScenario termine : " << etape << " / " << scenario.size() << " etapes, "
              << imagesEnregistrees << " images, " << nbDeplacements << " deplacements manuels, "
              << "temps simule " << temps << " s\n";
    std::cout << "Plus grand saut par image : position " << sautMaxPosition << " case (limite "
              << limitePosition << "), altitude " << sautMaxAltitude << " m (limite " << limiteAltitude
              << "), cap " << sautMaxCap << " deg (limite " << limiteCap << ")\n";

    const bool fluide = sautMaxPosition <= limitePosition && sautMaxAltitude <= limiteAltitude
                        && sautMaxCap <= limiteCap;
    std::cout << (fluide ? "Mouvements continus : OK\n" : "ATTENTION : saut detecte\n");
    return (etape == scenario.size() && fluide) ? 0 : 1;
}
