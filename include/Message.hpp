#pragma once
// =============================================================================
//  Message.hpp - Message echange entre les drones et la base (TD6).
//
//  Exercice 1 : un message contient
//    - l'identifiant de l'emetteur      (ex. "D001") ;
//    - l'identifiant du destinataire    (ex. "D002", ou "TOUS" pour diffuser) ;
//    - le type de message               (INFORMATION, ALERTE, ...) ;
//    - le contenu                       (ex. "MISSION TERMINEE") ;
//    - un numero de sequence et une date (instant d'envoi).
//
//  Exercice 2 : la structure demandee par le sujet (emetteur, destinataire,
//  contenu), completee par le type, la sequence, l'instant et une somme de
//  controle.
//
//  PROTECTION DES ECHANGES (version pedagogique) :
//  la somme de controle permet de DETECTER un message modifie en route
//  (integrite). Ce n'est PAS un chiffrement : le contenu reste lisible.
//  Un vrai systeme utiliserait un chiffrement et une signature
//  cryptographique (cles secretes).
// =============================================================================
#include <string>

enum class TypeMessage
{
    Information,   // rapport, resultat d'observation
    Alerte,        // evenement important a diffuser (anomalie, panne)
    Demande,       // question qui attend une reponse (ex. "STATUT ?")
    Reponse,       // reponse a une demande
    Presence       // signal periodique "je suis la" (balise)
};

// Destinataire special : le message est diffuse a tous les noeuds actifs.
inline const std::string DESTINATAIRE_TOUS = "TOUS";
// Identifiant de la station au sol (base / plateforme centrale).
inline const std::string IDENTIFIANT_BASE = "BASE";
// Contenu d'une demande de statut.
inline const std::string DEMANDE_STATUT = "STATUT ?";

struct Message
{
    std::string emetteur;
    std::string destinataire;
    std::string contenu;
    TypeMessage type = TypeMessage::Information;
    unsigned numeroSequence = 0;   // attribue a l'envoi (propre a chaque emetteur)
    float instant = 0.0f;          // date d'envoi (s de simulation)
    unsigned controle = 0;         // somme de controle (integrite)
};

std::string nomType(TypeMessage type);

// Somme de controle calculee sur tous les champs du message (sauf elle-meme).
unsigned calculerControle(const Message& message);
void signer(Message& message);              // remplit le champ "controle"
bool estIntegre(const Message& message);    // false si le message a ete modifie

// Forme lisible : "D001 -> D002 [DEMANDE #3] STATUT ?"
std::string decrire(const Message& message);
