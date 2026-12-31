// =============================================================================
//  Carte.cpp - Carte virtuelle et recherche de chemin (BFS).
// =============================================================================
#include "Carte.hpp"

#include <algorithm>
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

std::optional<std::vector<Case>> Carte::cheminBFS(Case depart, Case arrivee,
                                                  const std::vector<Case>& aEviter) const
{
    auto estEvitee = [&aEviter](Case c) {
        return std::find(aEviter.begin(), aEviter.end(), c) != aEviter.end();
    };

    if (!estAccessible(arrivee) || !estDansLimites(depart))
        return std::nullopt;
    if (depart == arrivee)
        return std::vector<Case>{};

    // precedent[y][x] : case par laquelle on est arrive (x = -1 : non visitee).
    std::array<std::array<Case, LARGEUR>, HAUTEUR> precedent;
    for (auto& ligne : precedent)
        ligne.fill({-1, -1});

    std::queue<Case> file;
    file.push(depart);
    precedent[depart.y][depart.x] = depart;

    const Direction directions[] = {Direction::Nord, Direction::Est,
                                    Direction::Sud, Direction::Ouest};

    while (!file.empty())
    {
        const Case courante = file.front();
        file.pop();

        if (courante == arrivee)
            break;

        for (Direction d : directions)
        {
            const Case voisine = caseVoisine(courante, d);
            if (estAccessible(voisine) && !estEvitee(voisine)
                && precedent[voisine.y][voisine.x].x < 0)
            {
                precedent[voisine.y][voisine.x] = courante;
                file.push(voisine);
            }
        }
    }

    if (precedent[arrivee.y][arrivee.x].x < 0)
        return std::nullopt;

    // On remonte de l'arrivee vers le depart, puis on inverse.
    std::vector<Case> chemin;
    for (Case c = arrivee; c != depart; c = precedent[c.y][c.x])
        chemin.push_back(c);
    std::reverse(chemin.begin(), chemin.end());
    return chemin;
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
