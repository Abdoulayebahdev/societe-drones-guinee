// =============================================================================
//  CentraleCapteurs.cpp - Interrogation polymorphe des capteurs.
// =============================================================================
#include "CentraleCapteurs.hpp"

#include <utility>

void CentraleCapteurs::ajouter(std::unique_ptr<ICapteur> capteur)
{
    if (capteur)
        capteurs.push_back(std::move(capteur));
}

std::unique_ptr<ICapteur> CentraleCapteurs::remplacer(std::unique_ptr<ICapteur> nouveau)
{
    if (!nouveau)
        return nullptr;

    for (auto& capteur : capteurs)
    {
        if (capteur->getNom() == nouveau->getNom())
        {
            // On echange : "capteur" recoit le nouveau, "nouveau" garde l'ancien.
            std::swap(capteur, nouveau);
            return nouveau;
        }
    }
    capteurs.push_back(std::move(nouveau));
    return nullptr;
}

void CentraleCapteurs::relever()
{
    mesures.clear();
    for (const auto& capteur : capteurs)
    {
        Mesure mesure;
        mesure.nom = capteur->getNom();       // appels virtuels : la bonne
        mesure.unite = capteur->getUnite();   // methode est choisie a l'execution
        mesure.valide = !capteur->estDefaillant();
        if (mesure.valide)
            mesure.valeur = capteur->mesurer();
        mesures.push_back(mesure);
    }
}

std::optional<double> CentraleCapteurs::getValeur(const std::string& nom) const
{
    for (const Mesure& mesure : mesures)
        if (mesure.nom == nom && mesure.valide)
            return mesure.valeur;
    return std::nullopt;
}

std::vector<std::string> CentraleCapteurs::getCapteursDefaillants() const
{
    std::vector<std::string> noms;
    for (const auto& capteur : capteurs)
        if (capteur->estDefaillant())
            noms.push_back(capteur->getNom());
    return noms;
}

ICapteur* CentraleCapteurs::trouver(const std::string& nom)
{
    for (auto& capteur : capteurs)
        if (capteur->getNom() == nom)
            return capteur.get();
    return nullptr;
}

const ICapteur* CentraleCapteurs::trouver(const std::string& nom) const
{
    for (const auto& capteur : capteurs)
        if (capteur->getNom() == nom)
            return capteur.get();
    return nullptr;
}
