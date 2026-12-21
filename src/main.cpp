#include <SFML/Graphics.hpp>
 
#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
 
#include "Drone.hpp"
 
int main()
{
    sf::RenderWindow fenetre(
        sf::VideoMode({1000u, 700u}),
        "Projet Drone - Version 2"
    );
    fenetre.setFramerateLimit(60);
 
    sf::Font police;
    if (!police.openFromFile("C:/Windows/Fonts/arial.ttf"))
        return 1;
 
    Drone drone;
    sf::Clock horloge;
 
    auto afficherTexte = [&](const std::string& contenu,
                             float x, float y, unsigned int taille)
    {
        sf::Text texte(police, contenu, taille);
        texte.setFillColor(sf::Color::White);
        texte.setPosition({x, y});
        fenetre.draw(texte);
    };
 
    while (fenetre.isOpen())
    {
        while (const std::optional evenement = fenetre.pollEvent())
        {
            if (evenement->is<sf::Event::Closed>())
                fenetre.close();
 
            if (const auto* touche = evenement->getIf<sf::Event::KeyPressed>())
            {
                switch (touche->code)
                {
                case sf::Keyboard::Key::Escape:
                    fenetre.close();
                    break;
                case sf::Keyboard::Key::D:
                    drone.demarrer();
                    break;
                case sf::Keyboard::Key::P:
                    drone.preparer();
                    break;
                case sf::Keyboard::Key::Space:
                    drone.decoller();
                    break;
                case sf::Keyboard::Key::M:
                    drone.commencerMission();
                    break;
                case sf::Keyboard::Key::R:
                    drone.commencerRetour();
                    break;
                case sf::Keyboard::Key::L:
                    drone.atterrir();
                    break;
                case sf::Keyboard::Key::C:
                    drone.commencerRecharge();
                    break;
                case sf::Keyboard::Key::F:
                    drone.simulerDefaut();
                    break;
                case sf::Keyboard::Key::T:
                    drone.reinitialiserDefaut();
                    break;
                default:
                    break;
                }
            }
        }
 
        const float deltaTemps = horloge.restart().asSeconds();
        drone.mettreAJour(deltaTemps);
 
        fenetre.clear(sf::Color(20, 28, 40));
 
        for (int x = 0; x < 1000; x += 50)
        {
            sf::RectangleShape ligne({1.0f, 700.0f});
            ligne.setPosition({static_cast<float>(x), 0.0f});
            ligne.setFillColor(sf::Color(38, 49, 64));
            fenetre.draw(ligne);
        }
        for (int y = 0; y < 700; y += 50)
        {
            sf::RectangleShape ligne({1000.0f, 1.0f});
            ligne.setPosition({0.0f, static_cast<float>(y)});
            ligne.setFillColor(sf::Color(38, 49, 64));
            fenetre.draw(ligne);
        }
 
        afficherTexte("SIMULATION DE DRONE - V2", 35.0f, 25.0f, 27);
        afficherTexte("ETAT : " + drone.getNomEtat(), 40.0f, 100.0f, 22);
 
        const int batterie = static_cast<int>(std::round(drone.getBatterie()));
        afficherTexte("BATTERIE : " + std::to_string(batterie) + " %",
                      40.0f, 150.0f, 20);
 
        sf::RectangleShape fondBatterie({300.0f, 22.0f});
        fondBatterie.setPosition({40.0f, 185.0f});
        fondBatterie.setFillColor(sf::Color(70, 75, 85));
        fenetre.draw(fondBatterie);
 
        sf::RectangleShape niveauBatterie({3.0f * drone.getBatterie(), 22.0f});
        niveauBatterie.setPosition({40.0f, 185.0f});
        niveauBatterie.setFillColor(
            drone.getBatterie() <= 25.0f
                ? sf::Color(220, 65, 65)
                : sf::Color(70, 190, 110)
        );
        fenetre.draw(niveauBatterie);
 
        afficherTexte("ALTITUDE : " +
                      std::to_string(static_cast<int>(drone.getAltitude())) +
                      " m", 40.0f, 230.0f, 20);
 
        const float positionY =
            490.0f - std::min(drone.getAltitude(), 100.0f) * 1.2f;
 
        sf::RectangleShape corps({130.0f, 24.0f});
        corps.setOrigin({65.0f, 12.0f});
        corps.setPosition({650.0f, positionY});
        corps.setFillColor(sf::Color(90, 160, 220));
        fenetre.draw(corps);
 
        sf::CircleShape centre(18.0f);
        centre.setOrigin({18.0f, 18.0f});
        centre.setPosition({650.0f, positionY + 12.0f});
        centre.setFillColor(sf::Color(225, 230, 235));
        fenetre.draw(centre);
 
        for (int i = 0; i < 4; ++i)
        {
            const float dx = (i % 2 == 0) ? -65.0f : 65.0f;
            const float dy = (i < 2) ? -24.0f : 24.0f;
 
            sf::CircleShape moteur(12.0f);
            moteur.setOrigin({12.0f, 12.0f});
            moteur.setPosition({650.0f + dx, positionY + dy});
            moteur.setFillColor(sf::Color(230, 170, 70));
            fenetre.draw(moteur);
        }
 
        afficherTexte("COMMANDES", 40.0f, 330.0f, 20);
        afficherTexte("D : demarrer   P : preparation", 40.0f, 370.0f, 16);
        afficherTexte("ESPACE : decoller   M : mission", 40.0f, 400.0f, 16);
        afficherTexte("R : retour   L : atterrir", 40.0f, 430.0f, 16);
        afficherTexte("C : recharge   F : defaut   T : reinitialiser",
                      40.0f, 460.0f, 16);
        afficherTexte("ECHAP : quitter", 40.0f, 490.0f, 16);
        afficherTexte("Retour automatique lorsque la batterie atteint 25 %.",
                      40.0f, 550.0f, 16);
 
        fenetre.display();
    }
 
    return 0;
}
