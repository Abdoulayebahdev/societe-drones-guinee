// =============================================================================
//  Message.cpp - Type, somme de controle et affichage d'un message.
// =============================================================================
#include "Message.hpp"

#include <cstdint>
#include <cstring>

std::string nomType(TypeMessage type)
{
    switch (type)
    {
    case TypeMessage::Information: return "INFORMATION";
    case TypeMessage::Alerte:      return "ALERTE";
    case TypeMessage::Demande:     return "DEMANDE";
    case TypeMessage::Reponse:     return "REPONSE";
    case TypeMessage::Presence:    return "PRESENCE";
    }
    return "?";
}

namespace
{
// Melange les octets d'un texte dans la somme (algorithme FNV-1a, 32 bits).
void melanger(std::uint32_t& somme, const std::string& texte)
{
    for (unsigned char c : texte)
    {
        somme ^= c;
        somme *= 16777619u;
    }
    somme ^= 0xFFu;   // separateur : "AB"+"C" ne donne pas la meme somme que "A"+"BC"
    somme *= 16777619u;
}
} // namespace

unsigned calculerControle(const Message& message)
{
    std::uint32_t somme = 2166136261u;
    melanger(somme, message.emetteur);
    melanger(somme, message.destinataire);
    melanger(somme, message.contenu);
    melanger(somme, nomType(message.type));
    melanger(somme, std::to_string(message.numeroSequence));

    std::uint32_t bitsInstant = 0;
    static_assert(sizeof(bitsInstant) == sizeof(message.instant), "float sur 32 bits");
    std::memcpy(&bitsInstant, &message.instant, sizeof(bitsInstant));
    melanger(somme, std::to_string(bitsInstant));
    return somme;
}

void signer(Message& message)
{
    message.controle = calculerControle(message);
}

bool estIntegre(const Message& message)
{
    return message.controle == calculerControle(message);
}

std::string decrire(const Message& message)
{
    return message.emetteur + " -> " + message.destinataire + " [" + nomType(message.type) + " #"
           + std::to_string(message.numeroSequence) + "] " + message.contenu;
}
