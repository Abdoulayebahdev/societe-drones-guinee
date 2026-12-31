#pragma once
// =============================================================================
//  Types.hpp - Types communs a la logique du drone (sans SFML).
// =============================================================================
#include <cmath>

// Une case de la carte (coordonnees entieres). y = 0 correspond au nord.
struct Case
{
    int x = 0;
    int y = 0;
};

inline bool operator==(const Case& a, const Case& b)
{
    return a.x == b.x && a.y == b.y;
}

inline bool operator!=(const Case& a, const Case& b)
{
    return !(a == b);
}

// Un point continu, exprime en cases (sert a l'animation des deplacements).
struct Point2
{
    float x = 0.0f;
    float y = 0.0f;
};

// Les quatre directions de deplacement du TD3.
enum class Direction
{
    Nord,
    Sud,
    Est,
    Ouest
};

// Case voisine dans une direction donnee.
inline Case caseVoisine(Case depart, Direction direction)
{
    switch (direction)
    {
    case Direction::Nord:  return {depart.x, depart.y - 1};
    case Direction::Sud:   return {depart.x, depart.y + 1};
    case Direction::Est:   return {depart.x + 1, depart.y};
    case Direction::Ouest: return {depart.x - 1, depart.y};
    }
    return depart;
}

// Cap (en degres) correspondant a un deplacement : 0 = nord, 90 = est,
// 180 = sud, 270 = ouest (sens des aiguilles d'une montre, comme une boussole).
inline float capVers(int dx, int dy)
{
    const float degres = std::atan2(static_cast<float>(dx),
                                    static_cast<float>(-dy)) * 57.2957795f;
    return degres < 0.0f ? degres + 360.0f : degres;
}
