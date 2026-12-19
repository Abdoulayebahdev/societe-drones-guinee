#include <iostream>
#include <string>
using namespace std;

// Les etats du drone
enum EtatDrone {
    Eteint,
    Repos,
    Preparation,
    EnVol,
    EnMission,
    Retour,
    Atterrissage,
    Recharge,
    Defaut
};

class Drone {
private:
    string nom;
    string identifiant;
    int positionX;
    int positionY;
    int altitude;
    int batterie;
    EtatDrone etat;

    // Effectuer un deplacement
    void effectuerDeplacement(int dx, int dy) {
        if (etat != EnVol && etat != EnMission) {
            cout << "Le drone ne peut pas se deplacer." << endl;
            return;
        }

        if (batterie <= 20) {
            etat = Retour;
            cout << "Batterie faible ! Retour obligatoire." << endl;
            return;
        }

        int nouvelleX = positionX + dx;
        int nouvelleY = positionY + dy;

        if (nouvelleX < 0 || nouvelleX > 4 ||
            nouvelleY < 0 || nouvelleY > 4) {
            cout << "Deplacement impossible : limite de la carte." << endl;
            return;
        }

        positionX = nouvelleX;
        positionY = nouvelleY;
        batterie -= 5;
        etat = EnMission;

        cout << "Deplacement effectue !" << endl;

        if (batterie <= 20) {
            etat = Retour;
            cout << "Batterie faible ! Retour obligatoire." << endl;
        }

        afficherCarte();
        afficherInformations();
    }

public:
    // Constructeur
    Drone(string n, string id) {
        nom = n;
        identifiant = id;
        positionX = 0;
        positionY = 0;
        altitude = 0;
        batterie = 100;
        etat = Eteint;
    }

    // Accesseur : recuperer le niveau de batterie
    int getBatterie() {
        return batterie;
    }

    // Afficher les informations
    void afficherInformations() {
        cout << "--- INFORMATIONS DU DRONE ---" << endl;
        cout << "Nom : " << nom << endl;
        cout << "Identifiant : " << identifiant << endl;
        cout << "Position X : " << positionX << endl;
        cout << "Position Y : " << positionY << endl;
        cout << "Altitude : " << altitude << endl;
        cout << "Batterie : " << batterie << "%" << endl;
    }

    // Afficher la carte virtuelle
    void afficherCarte() {
        cout << "\\n--- CARTE VIRTUELLE ---" << endl;

        for (int y = 4; y >= 0; y--) {
            for (int x = 0; x < 5; x++) {
                if (positionX == x && positionY == y) {
                    cout << "[Drone] ";
                } else {
                    cout << "[.] ";
                }
            }
            cout << endl;
        }

        cout << "Drone = Position du drone" << endl;
    }

    // Demarrer
    void demarrer() {
        if (etat == Eteint) {
            etat = Repos;
            cout << "Demarrage du drone." << endl;
        }
    }

    // Preparer la mission
    void preparerMission() {
        if (etat == Repos) {
            etat = Preparation;
            cout << "Preparation de la mission..." << endl;
        }
    }

    // Decoller
    void decoller() {
        if (etat == Preparation) {
            etat = EnVol;
            altitude = 10;
            cout << "Le drone a decolle !" << endl;
        }
    }

    // Avancer
    void avancer() {
        effectuerDeplacement(1, 0);
    }

    // Reculer
    void reculer() {
        effectuerDeplacement(-1, 0);
    }

    // Se deplacer vers le haut de la carte
    void monter() {
        effectuerDeplacement(0, 1);
    }

    // Se deplacer vers le bas de la carte
    void descendre() {
        effectuerDeplacement(0, -1);
    }

    // Atterrir
    void atterrir() {
        if (etat == Retour || etat == EnVol || etat == EnMission) {
            etat = Atterrissage;
            altitude = 0;
            etat = Repos;
            cout << "Le drone a atterri." << endl;
        }
    }

    // Recharger
    void recharger() {
        if (altitude == 0) {
            batterie = 100;
            etat = Recharge;
            cout << "Drone recharge a 100%." << endl;
            etat = Repos;
        } else {
            cout << "Le drone doit atterrir avant de recharger." << endl;
        }
    }

    // Arreter
    void arreter() {
        if (altitude == 0) {
            etat = Eteint;
            cout << "Arret du drone." << endl;
        }
    }
};

// Programme principal
int main() {
    Drone droneA("Alpha", "D001");
    int choix;

    cout << "===== SIMULATION DE DRONE =====" << endl;

    droneA.afficherInformations();
    droneA.demarrer();
    droneA.preparerMission();
    droneA.decoller();
    droneA.afficherCarte();

    // Menu de deplacement
    while (true) {
        if (droneA.getBatterie() <= 20) {
            break;
        }

        cout << "===== MENU DE DEPLACEMENT =====\\n" << endl;
		 cout << "===== Piloter votre drone =====" << endl;
        cout << "1. Avancer" << endl;
        cout << "2. Reculer" << endl;
        cout << "3. Monter sur la carte" << endl;
        cout << "4. Descendre sur la carte" << endl;
        cout << "5. Atterrir" << endl;
        cout << "0. Quitter la simulation" << endl;
        cout << "Votre choix : ";
        cin >> choix;

        if (choix == 1) {
            droneA.avancer();
        } else if (choix == 2) {
            droneA.reculer();
        } else if (choix == 3) {
            droneA.monter();
        } else if (choix == 4) {
            droneA.descendre();
        } else if (choix == 5) {
            droneA.atterrir();
            break;
        } else if (choix == 0) {
            break;
        } else {
            cout << "Choix invalide." << endl;
        }
    }

    droneA.atterrir();
    droneA.afficherInformations();

    return 0;
}
