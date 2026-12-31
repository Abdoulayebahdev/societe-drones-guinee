#pragma once
// =============================================================================
//  CapteurBatterie.hpp - Capteur du niveau de batterie (TD5, exercice 2).
//
//  Il lit le niveau d'energie du drone qu'il surveille, en pourcentage.
//  Il garde une reference CONSTANTE au drone : il observe sans rien modifier.
// =============================================================================
#include "Drone.hpp"
#include "ICapteur.hpp"

class CapteurBatterie : public ICapteur
{
public:
    static constexpr const char* NOM = "Batterie";

    explicit CapteurBatterie(const Drone& drone);

    double mesurer() override;
    std::string getNom() const override { return NOM; }
    std::string getUnite() const override { return "%"; }

private:
    const Drone& drone;
};
