#include <SFML/Graphics.hpp>
#include <optional>
#include <string>
#include <cmath>

#include "Drone.hpp"

void dessinerHelice(sf::RenderWindow& fenetre,
                    sf::Vector2f position,
                    float angle)
{
    sf::CircleShape contour(19.0f);
    contour.setOrigin({19.0f, 19.0f});
    contour.setPosition(position);
    contour.setFillColor(sf::Color(20, 45, 75));
    contour.setOutlineThickness(3.0f);
    contour.setOutlineColor(sf::Color(40, 190, 255));
    fenetre.draw(contour);

    sf::RectangleShape pale({34.0f, 5.0f});
    pale.setOrigin({17.0f, 2.5f});
    pale.setPosition(position);
    pale.setRotation(sf::degrees(angle));
    pale.setFillColor(sf::Color(120, 225, 255));
    fenetre.draw(pale);

    pale.setRotation(sf::degrees(angle + 90.0f));
    fenetre.draw(pale);

    sf::CircleShape centre(4.0f);
    centre.setOrigin({4.0f, 4.0f});
    centre.setPosition(position);
    centre.setFillColor(sf::Color::White);
    fenetre.draw(centre);
}

void dessinerDrone(sf::RenderWindow& fenetre,
                   sf::Vector2f centre,
                   float altitude,
                   float temps)
{
    // L'ombre reste au sol pendant que le drone s'élève à l'écran.
    sf::CircleShape ombre(43.0f);
    ombre.setOrigin({43.0f, 43.0f});
    ombre.setPosition(centre + sf::Vector2f(0.0f, 35.0f));
    ombre.setFillColor(sf::Color(0, 0, 0, 75));
    fenetre.draw(ombre);

    // L'altitude est représentée par l'écart entre le drone et son ombre.
    sf::Vector2f positionDrone = centre + sf::Vector2f(0.0f, -altitude * 0.45f);

    sf::Color bras(185, 205, 220);
    sf::RectangleShape brasDiagonal({145.0f, 11.0f});
    brasDiagonal.setOrigin({72.5f, 5.5f});
    brasDiagonal.setPosition(positionDrone);
    brasDiagonal.setRotation(sf::degrees(45.0f));
    brasDiagonal.setFillColor(bras);
    fenetre.draw(brasDiagonal);

    brasDiagonal.setRotation(sf::degrees(-45.0f));
    fenetre.draw(brasDiagonal);

    float animationHelices = std::fmod(temps * 720.0f, 360.0f);

    dessinerHelice(fenetre, positionDrone + sf::Vector2f(-52.0f, -52.0f), animationHelices);
    dessinerHelice(fenetre, positionDrone + sf::Vector2f(52.0f, -52.0f), -animationHelices);
    dessinerHelice(fenetre, positionDrone + sf::Vector2f(-52.0f, 52.0f), -animationHelices);
    dessinerHelice(fenetre, positionDrone + sf::Vector2f(52.0f, 52.0f), animationHelices);

    sf::CircleShape corps(25.0f);
    corps.setOrigin({25.0f, 25.0f});
    corps.setPosition(positionDrone);
    corps.setFillColor(sf::Color(225, 235, 245));
    corps.setOutlineThickness(3.0f);
    corps.setOutlineColor(sf::Color(35, 155, 230));
    fenetre.draw(corps);

    sf::CircleShape voyant(6.0f);
    voyant.setOrigin({6.0f, 6.0f});
    voyant.setPosition(positionDrone);
    voyant.setFillColor(sf::Color(0, 220, 255));
    fenetre.draw(voyant);
}

int main()
{
    sf::RenderWindow fenetre(
        sf::VideoMode({1000u, 700u}),
        "Simulation de drone - C++ / SFML"
    );

    fenetre.setFramerateLimit(60);

    sf::Font police;
    if (!police.openFromFile("C:/Windows/Fonts/arial.ttf"))
    {
        return 1;
    }

    Drone drone;
    sf::Clock horloge;
    float tempsTotal = 0.0f;

    sf::Text titre(police, "SIMULATION DE DRONE", 28);
    titre.setPosition({30.0f, 22.0f});
    titre.setFillColor(sf::Color(225, 245, 255));

    sf::Text aide(police, "ESPACE : decoller / atterrir     ECHAP : quitter", 18);
    aide.setPosition({30.0f, 635.0f});
    aide.setFillColor(sf::Color(180, 215, 235));

    sf::Text etat(police, "", 22);
    etat.setPosition({30.0f, 90.0f});
    etat.setFillColor(sf::Color::White);

    sf::Text altitudeTexte(police, "", 22);
    altitudeTexte.setPosition({30.0f, 130.0f});
    altitudeTexte.setFillColor(sf::Color(80, 225, 255));

    sf::Vector2f centre(500.0f, 355.0f);

    while (fenetre.isOpen())
    {
        float deltaTemps = horloge.restart().asSeconds();
        tempsTotal += deltaTemps;

        while (const std::optional evenement = fenetre.pollEvent())
        {
            if (evenement->is<sf::Event::Closed>())
            {
                fenetre.close();
            }

            if (const auto* touche = evenement->getIf<sf::Event::KeyPressed>())
            {
                if (touche->code == sf::Keyboard::Key::Escape)
                {
                    fenetre.close();
                }
                else if (touche->code == sf::Keyboard::Key::Space)
                {
                    if (drone.estEnVol())
                    {
                        drone.atterrir();
                    }
                    else
                    {
                        drone.decoller();
                    }
                }
            }
        }

        drone.mettreAJour(deltaTemps);

        fenetre.clear(sf::Color(18, 35, 55));

        // Sol simple avec un quadrillage discret.
        for (int x = 0; x < 1000; x += 50)
        {
            sf::RectangleShape ligne({1.0f, 570.0f});
            ligne.setPosition({static_cast<float>(x), 65.0f});
            ligne.setFillColor(sf::Color(35, 58, 78));
            fenetre.draw(ligne);
        }

        for (int y = 65; y < 635; y += 50)
        {
            sf::RectangleShape ligne({1000.0f, 1.0f});
            ligne.setPosition({0.0f, static_cast<float>(y)});
            ligne.setFillColor(sf::Color(35, 58, 78));
            fenetre.draw(ligne);
        }

        // Plateforme de départ.
        sf::RectangleShape plateforme({260.0f, 210.0f});
        plateforme.setOrigin({130.0f, 105.0f});
        plateforme.setPosition(centre + sf::Vector2f(0.0f, 35.0f));
        plateforme.setFillColor(sf::Color(38, 58, 76));
        plateforme.setOutlineThickness(4.0f);
        plateforme.setOutlineColor(sf::Color(230, 185, 55));
        fenetre.draw(plateforme);

        sf::CircleShape zone(82.0f);
        zone.setOrigin({82.0f, 82.0f});
        zone.setPosition(centre + sf::Vector2f(0.0f, 35.0f));
        zone.setFillColor(sf::Color::Transparent);
        zone.setOutlineThickness(4.0f);
        zone.setOutlineColor(sf::Color(230, 185, 55));
        fenetre.draw(zone);

        dessinerDrone(fenetre, centre, drone.getAltitude(), tempsTotal);

        etat.setString(drone.estEnVol() ? "Etat : EN VOL" : "Etat : AU REPOS");
        altitudeTexte.setString(
            "Altitude simulee : " + std::to_string(
                static_cast<int>(drone.getAltitude())
            ) + " m"
        );

        fenetre.draw(titre);
        fenetre.draw(etat);
        fenetre.draw(altitudeTexte);
        fenetre.draw(aide);

        fenetre.display();
    }

    return 0;
}
