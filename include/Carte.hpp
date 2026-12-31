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

    // Plateformes d'atterrissage (une par drone). getBase() = base principale.
    const std::vector<Case>& getBases() const { return bases; }
    Case getBase() const;
    bool estBase(Case c) const;
    std::vector<Case> getZonesAgricoles() const;

    // TD7 : lieux des autres taches de l'equipe.
    const std::vector<Case>& getPointsCartographie() const { return pointsCartographie; }
    const std::vector<Case>& getZonesDifficiles() const { return zonesDifficiles; }
    Case getPointRelais() const { return pointRelais; }   // poste du coordinateur

    // Plus court chemin (parcours en largeur, BFS) en contournant obstacles et
    // zones interdites, ainsi que les cases "aEviter" (occupees par d'autres
    // drones, par exemple). Le chemin n'inclut pas la case de depart mais
    // inclut l'arrivee. std::nullopt si l'arrivee est inaccessible.
    std::optional<std::vector<Case>> cheminBFS(Case depart, Case arrivee,
                                               const std::vector<Case>& aEviter = {}) const;

    // Nombre de cases du plus court chemin, -1 si inaccessible.
    int distance(Case depart, Case arrivee) const;

    char getSymbole(Case c) const;
    void afficherConsole(Case positionDrone) const;
    void afficherConsole(const std::vector<Case>& positionsDrones) const;

private:
    std::array<std::string, HAUTEUR> lignes;
    std::vector<Case> bases;
    std::vector<Case> pointsCartographie;
    std::vector<Case> zonesDifficiles;
    Case pointRelais;
};
