// =============================================================================
//  Carte.cpp - Carte virtuelle et recherche de chemin (BFS et A*).
// =============================================================================
#include "Carte.hpp"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <queue>

Carte::Carte()
    : lignes{{
          "..AA...X..",   // y = 0 (nord)
          "..AA...X..",
          "......OO..",
          ".OO.......",
          ".O...AA.O.",
          ".....AA.O.",
          "..XX......",
          "......O...",
          "BB.....AA.",
          "BB.....AA.",   // y = 9 (sud)
      }}
{
    // Les plateformes sont lues dans la grille (symbole B), du sud vers le
    // nord puis d'ouest en est : (0,9), (1,9), (0,8), (1,8).
    // La premiere est la base principale (celle d'Alpha).
    for (int y = HAUTEUR - 1; y >= 0; --y)
        for (int x = 0; x < LARGEUR; ++x)
            if (lignes[y][x] == 'B')
                bases.push_back({x, y});

    // TD7 : points de releve repartis sur toute la parcelle (cartographie).
    pointsCartographie = {{1, 1}, {5, 1}, {9, 1}, {3, 4}, {9, 7}, {4, 8}};
    // TD7 : cases libres collees a un obstacle ou a une zone interdite.
    zonesDifficiles = {{6, 1}, {9, 4}, {0, 4}, {2, 7}, {5, 7}};
    // Poste du coordinateur, au centre de la parcelle.
    pointRelais = {5, 6};
}

bool Carte::estDansLimites(Case c) const
{
    return c.x >= 0 && c.x < LARGEUR && c.y >= 0 && c.y < HAUTEUR;
}

TypeCase Carte::getType(Case c) const
{
    if (!estDansLimites(c))
        return TypeCase::Obstacle;

    switch (lignes[c.y][c.x])
    {
    case 'A': return TypeCase::Agricole;
    case 'O': return TypeCase::Obstacle;
    case 'B': return TypeCase::Base;
    case 'X': return TypeCase::Interdite;
    default:  return TypeCase::Libre;
    }
}

bool Carte::estAccessible(Case c) const
{
    const TypeCase type = getType(c);
    return estDansLimites(c) && type != TypeCase::Obstacle
           && type != TypeCase::Interdite;
}

bool Carte::peutAtterrir(Case c) const
{
    return estAccessible(c);
}

Case Carte::getBase() const
{
    return bases.empty() ? Case{0, 0} : bases.front();
}

bool Carte::estBase(Case c) const
{
    return std::find(bases.begin(), bases.end(), c) != bases.end();
}

std::vector<Case> Carte::getZonesAgricoles() const
{
    std::vector<Case> zones;
    for (int y = 0; y < HAUTEUR; ++y)
        for (int x = 0; x < LARGEUR; ++x)
            if (lignes[y][x] == 'A')
                zones.push_back({x, y});
    return zones;
}

// -----------------------------------------------------------------------------
// Recherche de chemin (TD3, puis TD8 exercice 2 : BFS et A*)
// -----------------------------------------------------------------------------
std::string nomAlgorithme(Algorithme algorithme)
{
    return algorithme == Algorithme::AEtoile ? "A*" : "BFS";
}

namespace
{
using Grille = std::array<std::array<Case, Carte::LARGEUR>, Carte::HAUTEUR>;

const Direction DIRECTIONS[] = {Direction::Nord, Direction::Est, Direction::Sud, Direction::Ouest};

bool estDans(const std::vector<Case>& cases, Case c)
{
    return std::find(cases.begin(), cases.end(), c) != cases.end();
}

// On remonte de l'arrivee vers le depart grace a "precedent", puis on inverse.
std::vector<Case> reconstruire(const Grille& precedent, Case depart, Case arrivee)
{
    std::vector<Case> chemin;
    for (Case c = arrivee; c != depart; c = precedent[c.y][c.x])
        chemin.push_back(c);
    std::reverse(chemin.begin(), chemin.end());
    return chemin;
}
} // namespace

std::optional<std::vector<Case>> Carte::cheminBFS(Case depart, Case arrivee,
                                                  const std::vector<Case>& aEviter) const
{
    return rechercherBFS(depart, arrivee, aEviter).chemin;
}

ResultatRecherche Carte::rechercher(Algorithme algorithme, Case depart, Case arrivee,
                                    const std::vector<Case>& aEviter) const
{
    return algorithme == Algorithme::AEtoile ? rechercherAEtoile(depart, arrivee, aEviter)
                                             : rechercherBFS(depart, arrivee, aEviter);
}

// BFS : une FILE ; on explore les cases par distance croissante au depart,
// dans toutes les directions a la fois, jusqu'a rencontrer l'arrivee.
ResultatRecherche Carte::rechercherBFS(Case depart, Case arrivee,
                                       const std::vector<Case>& aEviter) const
{
    ResultatRecherche resultat;
    if (!estAccessible(arrivee) || !estDansLimites(depart))
        return resultat;
    if (depart == arrivee)
    {
        resultat.chemin = std::vector<Case>{};
        return resultat;
    }

    // precedent[y][x] : case par laquelle on est arrive (x = -1 : non visitee).
    Grille precedent;
    for (auto& ligne : precedent)
        ligne.fill({-1, -1});

    std::queue<Case> file;
    file.push(depart);
    precedent[depart.y][depart.x] = depart;

    while (!file.empty())
    {
        const Case courante = file.front();
        file.pop();
        ++resultat.casesExplorees;

        if (courante == arrivee)
            break;

        for (Direction d : DIRECTIONS)
        {
            const Case voisine = caseVoisine(courante, d);
            if (estAccessible(voisine) && !estDans(aEviter, voisine)
                && precedent[voisine.y][voisine.x].x < 0)
            {
                precedent[voisine.y][voisine.x] = courante;
                file.push(voisine);
            }
        }
    }

    if (precedent[arrivee.y][arrivee.x].x >= 0)
        resultat.chemin = reconstruire(precedent, depart, arrivee);
    return resultat;
}

// A* : une FILE DE PRIORITE ordonnee par f = g + h, ou
//   g = nombre de cases deja parcourues depuis le depart ;
//   h = distance de Manhattan jusqu'a l'arrivee (estimation optimiste : on ne
//       peut pas faire mieux sans diagonales). Elle ne surestime jamais, donc
//       le chemin trouve est aussi court que celui du BFS.
// A f egal, on prefere la case la plus proche de l'arrivee (h le plus petit).
ResultatRecherche Carte::rechercherAEtoile(Case depart, Case arrivee,
                                           const std::vector<Case>& aEviter) const
{
    ResultatRecherche resultat;
    if (!estAccessible(arrivee) || !estDansLimites(depart))
        return resultat;
    if (depart == arrivee)
    {
        resultat.chemin = std::vector<Case>{};
        return resultat;
    }

    auto heuristique = [&arrivee](Case c) {
        return std::abs(c.x - arrivee.x) + std::abs(c.y - arrivee.y);
    };

    struct Noeud
    {
        int f;
        int h;
        Case c;
    };
    // Le "plus petit" noeud doit sortir en premier : on inverse la comparaison.
    auto plusTard = [](const Noeud& a, const Noeud& b) {
        return a.f != b.f ? a.f > b.f : a.h > b.h;
    };
    std::priority_queue<Noeud, std::vector<Noeud>, decltype(plusTard)> ouverts(plusTard);

    constexpr int INFINI = 1000000;
    std::array<std::array<int, LARGEUR>, HAUTEUR> g;
    for (auto& ligne : g)
        ligne.fill(INFINI);
    std::array<std::array<bool, LARGEUR>, HAUTEUR> ferme{};
    Grille precedent;
    for (auto& ligne : precedent)
        ligne.fill({-1, -1});

    g[depart.y][depart.x] = 0;
    precedent[depart.y][depart.x] = depart;
    ouverts.push({heuristique(depart), heuristique(depart), depart});

    while (!ouverts.empty())
    {
        const Case courante = ouverts.top().c;
        ouverts.pop();
        if (ferme[courante.y][courante.x])
            continue;   // deja examinee par un meilleur chemin
        ferme[courante.y][courante.x] = true;
        ++resultat.casesExplorees;

        if (courante == arrivee)
            break;

        for (Direction d : DIRECTIONS)
        {
            const Case voisine = caseVoisine(courante, d);
            if (!estAccessible(voisine) || estDans(aEviter, voisine) || ferme[voisine.y][voisine.x])
                continue;
            const int nouveauG = g[courante.y][courante.x] + 1;
            if (nouveauG < g[voisine.y][voisine.x])
            {
                g[voisine.y][voisine.x] = nouveauG;
                precedent[voisine.y][voisine.x] = courante;
                const int h = heuristique(voisine);
                ouverts.push({nouveauG + h, h, voisine});
            }
        }
    }

    if (ferme[arrivee.y][arrivee.x])
        resultat.chemin = reconstruire(precedent, depart, arrivee);
    return resultat;
}

int Carte::distance(Case depart, Case arrivee) const
{
    const auto chemin = cheminBFS(depart, arrivee);
    return chemin ? static_cast<int>(chemin->size()) : -1;
}

char Carte::getSymbole(Case c) const
{
    return estDansLimites(c) ? lignes[c.y][c.x] : ' ';
}

void Carte::afficherConsole(Case positionDrone) const
{
    afficherConsole(std::vector<Case>{positionDrone});
}

void Carte::afficherConsole(const std::vector<Case>& positionsDrones) const
{
    std::cout << "\n--- CARTE VIRTUELLE (10 x 10) ---\n";
    for (int y = 0; y < HAUTEUR; ++y)
    {
        for (int x = 0; x < LARGEUR; ++x)
        {
            const Case c{x, y};
            const bool drone = std::find(positionsDrones.begin(), positionsDrones.end(), c)
                               != positionsDrones.end();
            std::cout << (drone ? 'D' : getSymbole(c)) << ' ';
        }
        std::cout << '\n';
    }
    std::cout << "D drone  A agricole  O obstacle  B base  X interdite  . libre\n";
}
