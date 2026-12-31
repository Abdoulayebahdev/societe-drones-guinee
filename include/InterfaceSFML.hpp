#pragma once
// =============================================================================
//  InterfaceSFML.hpp - Vue graphique (SFML 3.1) de la simulation.
//
//  L'interface lit l'etat de la Simulation (accesseurs const) et lui transmet
//  les commandes du clavier. Toute la logique reste dans DroneCore.
//  Le dessin du quadricoptere reprend celui de la V1 (bras en X, quatre
//  helices animees, ombre), ameliore et oriente selon le cap du drone.
// =============================================================================
#include <SFML/Graphics.hpp>

#include <array>
#include <string>

#include "Simulation.hpp"

class InterfaceSFML
{
public:
    static constexpr unsigned LARGEUR_FENETRE = 1280;
    static constexpr unsigned HAUTEUR_FENETRE = 720;

    explicit InterfaceSFML(Simulation& simulation);

    bool estPrete() const { return policeChargee && fondPret; }

    // Fenetre interactive.
    int executer();

    // Scenario automatique : enregistre des images PNG de l'application dans
    // "dossier" et mesure la continuite des mouvements (aucun saut).
    int capturer(const std::string& dossier);

private:
    void avancer(float deltaTemps);
    void traiterTouche(sf::Keyboard::Key touche);
    void gererTouchesMaintenues();

    void dessiner(sf::RenderTarget& cible);
    bool preparerFondCarte();
    void dessinerEntete(sf::RenderTarget& cible);
    void dessinerElementsCarte(sf::RenderTarget& cible);
    void dessinerDroneSurCarte(sf::RenderTarget& cible, std::size_t indice);
    void dessinerEtiquette(sf::RenderTarget& cible, std::size_t indice);
    void dessinerMessages(sf::RenderTarget& cible);
    void dessinerBandeauDrones(sf::RenderTarget& cible);
    void dessinerPanneau(sf::RenderTarget& cible);
    void dessinerVueLaterale(sf::RenderTarget& cible, sf::FloatRect zone);
    // TD9 : tableau de bord de la plateforme centrale (touche V).
    void dessinerTableauDeBord(sf::RenderTarget& cible);
    void dessinerCommandes(sf::RenderTarget& cible);

    void ecrire(sf::RenderTarget& cible, const std::string& texte, sf::Vector2f position,
                unsigned taille, sf::Color couleur, bool gras = false,
                bool centre = false) const;

    sf::Color couleurVoyant(const Drone& drone) const;

    Simulation& simulation;
    sf::Font police;
    sf::Font policeGras;
    bool policeChargee = false;
    bool fondPret = false;
    sf::RenderTexture fondCarte;

    // Etat purement visuel (animation des helices de chaque drone,
    // changement d'etat du drone selectionne).
    float temps = 0.0f;
    std::array<float, Simulation::NOMBRE_DRONES> angleHelices{};
    std::array<float, Simulation::NOMBRE_DRONES> vitesseHelices{};
    std::size_t selectionAffichee = 0;
    EtatDrone etatAffiche = EtatDrone::Eteint;
    float instantChangementEtat = -10.0f;
    bool vuePlateforme = false;   // panneau droit : pilotage ou tableau de bord
};
