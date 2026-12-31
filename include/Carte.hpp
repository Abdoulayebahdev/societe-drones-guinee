#pragma once
// =============================================================================
//  Carte.hpp - Carte virtuelle 10 x 10 de l'exploitation agricole (TD3).
//
//  Symboles (TD3, exercice 1) :
//    D : drone   A : zone agricole   O : obstacle
//    B : base    X : zone interdite  . : zone libre
// =============================================================================
#include <array>
#include <optional>
#include <string>
#include <vector>

#include "Types.hpp"

enum class TypeCase
{
    Libre,
    Agricole,
    Obstacle,
    Base,
    Interdite
};

class Carte
{
public:
    static constexpr int LARGEUR = 10;
    static constexpr int HAUTEUR = 10;

    Carte();

    bool estDansLimites(Case c) const;
    TypeCase getType(Case c) const;      // hors de la carte : Obstacle
    bool estAccessible(Case c) const;    // dans la carte, ni obstacle ni zone interdite
    bool peutAtterrir(Case c) const;

    Case getBase() const;
    std::vector<Case> getZonesAgricoles() const;

    // Plus court chemin (parcours en largeur, BFS) en contournant obstacles et
    // zones interdites. Le chemin n'inclut pas la case de depart mais inclut
    // l'arrivee. std::nullopt si l'arrivee est inaccessible.
    std::optional<std::vector<Case>> cheminBFS(Case depart, Case arrivee) const;

    // Nombre de cases du plus court chemin, -1 si inaccessible.
    int distance(Case depart, Case arrivee) const;

    char getSymbole(Case c) const;
    void afficherConsole(Case positionDrone) const;

private:
    std::array<std::string, HAUTEUR> lignes;
    Case base;
};
