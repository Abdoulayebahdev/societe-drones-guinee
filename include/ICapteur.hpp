#pragma once
// =============================================================================
//  ICapteur.hpp - Interface commune a tous les capteurs du drone (TD5).
//
//  C'est une classe ABSTRAITE : elle possede une methode virtuelle pure
//  (mesurer() = 0), on ne peut donc pas creer d'objet ICapteur directement.
//  Chaque capteur concret (batterie, temperature, ...) en herite et donne
//  SA propre facon de mesurer.
//
//  Le reste du programme ne manipule que des ICapteur : on peut ajouter ou
//  remplacer un capteur sans modifier le code qui les utilise (polymorphisme).
//
//  Aucune dependance a SFML.
// =============================================================================
#include <string>

class ICapteur
{
public:
    // Destructeur virtuel : indispensable pour detruire correctement un
    // capteur concret a travers un pointeur ICapteur (std::unique_ptr).
    virtual ~ICapteur() = default;

    // Methode virtuelle pure (exigee par le sujet) : renvoie la valeur mesuree.
    virtual double mesurer() = 0;

    // Description du capteur (pour le journal et l'affichage).
    virtual std::string getNom() const = 0;
    virtual std::string getUnite() const = 0;

    // Etat de fonctionnement, commun a tous les capteurs.
    bool estDefaillant() const { return defaillant; }
    void simulerPanne() { defaillant = true; }
    void reparer() { defaillant = false; }

private:
    bool defaillant = false;
};
