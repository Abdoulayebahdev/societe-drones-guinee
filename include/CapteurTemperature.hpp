#pragma once
// =============================================================================
//  CapteurTemperature.hpp - Capteur de temperature des moteurs (TD5, exercice 2).
//
//  Il lit la temperature des moteurs du drone et y ajoute un petit bruit de
//  mesure aleatoire, comme un vrai capteur (valeur jamais parfaitement exacte).
//  La graine du generateur est fixee : les tests sont reproductibles.
// =============================================================================
#include <random>

#include "Drone.hpp"
#include "ICapteur.hpp"

class CapteurTemperature : public ICapteur
{
public:
    static constexpr const char* NOM = "Temperature";
    static constexpr double BRUIT = 0.3;   // ecart-type du bruit, en degres C

    explicit CapteurTemperature(const Drone& drone, unsigned graine = 5);

    double mesurer() override;
    std::string getNom() const override { return NOM; }
    std::string getUnite() const override { return "°C"; }

private:
    const Drone& drone;
    std::mt19937 generateur;
    std::normal_distribution<double> bruit;
};
