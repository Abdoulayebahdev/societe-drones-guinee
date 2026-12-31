// =============================================================================
//  main.cpp - Point d'entree de la simulation de drone agricole (V2).
//
//  ProjetDrone.exe                    : fenetre interactive
//  ProjetDrone.exe --capture DOSSIER  : scenario automatique, images PNG et
//                                       controle de la continuite des mouvements
// =============================================================================
#include <iostream>
#include <string>

#include "InterfaceSFML.hpp"
#include "Simulation.hpp"

int main(int argc, char* argv[])
{
    Simulation simulation;
    InterfaceSFML interface(simulation);

    if (!interface.estPrete())
    {
        std::cerr << "L'interface graphique n'a pas pu etre initialisee.\n";
        return 1;
    }

    if (argc >= 3 && std::string(argv[1]) == "--capture")
        return interface.capturer(argv[2]);

    return interface.executer();
}
