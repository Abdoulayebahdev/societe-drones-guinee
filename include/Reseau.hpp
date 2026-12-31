#pragma once
// =============================================================================
//  Reseau.hpp - Reseau de communication sans fil simule (TD6).
//
//  Notions du TD6 :
//    - adresse / identifiant : chaque noeud (drone ou base) est enregistre
//      sous son identifiant ; un emetteur inconnu est REJETE ;
//    - emetteur / destinataire : le message est depose dans la boite de
//      reception du destinataire (ou de tous les noeuds actifs : "TOUS") ;
//    - transmission non instantanee : LATENCE secondes de trajet ;
//    - perte de message, pour trois raisons :
//        1) reseau indisponible (panne),
//        2) destinataire hors de portee radio, ou eteint,
//        3) perte aleatoire (interferences) ;
//    - securite : un message modifie en route (somme de controle fausse)
//      est rejete a la reception.
//
//  Aucune dependance a SFML.
// =============================================================================
#include <deque>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "Message.hpp"
#include "Types.hpp"

// Un message en route vers UN destinataire (une diffusion en cree plusieurs).
struct Transmission
{
    enum class Statut { EnCours, Livree, Perdue, Rejetee };

    Message message;
    std::string cible;          // noeud qui doit recevoir cette copie
    float depart = 0.0f;
    float arrivee = 0.0f;
    bool pertePrevue = false;   // portee ou interference : perdue a mi-chemin
    Statut statut = Statut::EnCours;
    float instantFin = 0.0f;    // livraison ou perte
    std::string raisonPerte;
};

class Reseau
{
public:
    static constexpr float LATENCE = 0.3f;          // s
    static constexpr float PORTEE = 14.0f;          // cases (140 m)
    static constexpr double PROBA_PERTE = 0.02;     // interferences : 2 %
    static constexpr float DUREE_TRACE = 0.6f;      // s d'affichage apres la fin

    explicit Reseau(unsigned graine = 7);

    // --- Noeuds --------------------------------------------------------------
    void enregistrer(const std::string& identifiant, Point2 position = {0.0f, 0.0f});
    bool estEnregistre(const std::string& identifiant) const;
    // Position (pour la portee) et etat : un noeud inactif (drone eteint) ne recoit rien.
    void definirNoeud(const std::string& identifiant, Point2 position, bool actif);
    Point2 getPosition(const std::string& identifiant) const;

    // --- Etat du reseau ------------------------------------------------------
    void definirDisponible(bool disponible);
    bool estDisponible() const { return disponible; }
    void definirProbabilitePerte(double probabilite) { probabilitePerte = probabilite; }

    // --- Echanges ------------------------------------------------------------
    // Envoie un message. Si son numero de sequence vaut 0, le reseau de
    // l'emetteur le numerote, le date et le signe. Renvoie false si l'emetteur
    // est inconnu (message rejete).
    bool envoyer(Message message, float maintenant);
    void mettreAJour(float maintenant);
    std::vector<Message> relever(const std::string& identifiant);   // vide la boite

    // --- Consultation --------------------------------------------------------
    const std::deque<Transmission>& getTransmissions() const { return transmissions; }
    int getNombreEnvoyes() const { return envoyes; }
    int getNombreLivres() const { return livres; }
    int getNombrePerdus() const { return perdus; }
    int getNombreRejetes() const { return rejetes; }

private:
    struct Noeud
    {
        Point2 position;
        bool actif = true;
        unsigned sequence = 0;
        std::vector<Message> boite;
    };

    void ajouterTransmission(const Message& message, const std::string& cible, float maintenant);
    void terminer(Transmission& t, Transmission::Statut statut, float maintenant,
                  const std::string& raison = "");

    std::map<std::string, Noeud> noeuds;
    std::deque<Transmission> transmissions;
    bool disponible = true;
    double probabilitePerte = PROBA_PERTE;
    std::mt19937 generateur;
    int envoyes = 0;
    int livres = 0;
    int perdus = 0;
    int rejetes = 0;
};
