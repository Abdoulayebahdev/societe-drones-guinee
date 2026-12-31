#pragma once
// =============================================================================
//  CentraleCapteurs.hpp - Centrale de mesure (TD5, exercice 3).
//
//  Elle possede tous les capteurs du drone, les interroge regulierement et
//  met leurs dernieres mesures a disposition du systeme de decision
//  (la Simulation).
//
//  Les capteurs sont ranges dans un std::vector<std::unique_ptr<ICapteur>> :
//    - la centrale ne connait PAS leur type exact, seulement l'interface
//      ICapteur : l'appel capteur->mesurer() choisit a l'execution la bonne
//      methode (polymorphisme) ;
//    - std::unique_ptr libere automatiquement chaque capteur (pas de delete).
//
//  Aucune dependance a SFML.
// =============================================================================
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "ICapteur.hpp"

// Derniere mesure d'un capteur.
struct Mesure
{
    std::string nom;
    std::string unite;
    double valeur = 0.0;
    bool valide = false;   // false si le capteur est defaillant
};

class CentraleCapteurs
{
public:
    CentraleCapteurs() = default;

    // Ajoute un capteur (la centrale en devient proprietaire).
    void ajouter(std::unique_ptr<ICapteur> capteur);

    // Remplace le capteur qui porte le meme nom que "nouveau" (ou l'ajoute
    // s'il n'existe pas). Renvoie l'ancien capteur (nullptr s'il n'y en avait pas).
    std::unique_ptr<ICapteur> remplacer(std::unique_ptr<ICapteur> nouveau);

    // Interroge tous les capteurs et memorise leurs mesures.
    void relever();

    // --- Consultation -------------------------------------------------------
    const std::vector<Mesure>& getMesures() const { return mesures; }
    std::optional<double> getValeur(const std::string& nom) const;   // vide si invalide
    std::vector<std::string> getCapteursDefaillants() const;
    std::size_t getNombreCapteurs() const { return capteurs.size(); }

    ICapteur* trouver(const std::string& nom);
    const ICapteur* trouver(const std::string& nom) const;

private:
    std::vector<std::unique_ptr<ICapteur>> capteurs;
    std::vector<Mesure> mesures;
};
