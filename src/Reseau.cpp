// =============================================================================
//  Reseau.cpp - Transmission, latence, pertes et boites de reception.
// =============================================================================
#include "Reseau.hpp"

#include <cmath>

Reseau::Reseau(unsigned graine)
    : generateur(graine)
{
}

// -----------------------------------------------------------------------------
// Noeuds
// -----------------------------------------------------------------------------
void Reseau::enregistrer(const std::string& identifiant, Point2 position)
{
    Noeud& noeud = noeuds[identifiant];
    noeud.position = position;
    noeud.actif = true;
}

bool Reseau::estEnregistre(const std::string& identifiant) const
{
    return noeuds.count(identifiant) > 0;
}

void Reseau::definirNoeud(const std::string& identifiant, Point2 position, bool actif)
{
    const auto it = noeuds.find(identifiant);
    if (it == noeuds.end())
        return;
    it->second.position = position;
    it->second.actif = actif;
    if (!actif)
        it->second.boite.clear();   // radio coupee : rien n'est conserve
}

Point2 Reseau::getPosition(const std::string& identifiant) const
{
    const auto it = noeuds.find(identifiant);
    return it == noeuds.end() ? Point2{0.0f, 0.0f} : it->second.position;
}

void Reseau::definirDisponible(bool etat)
{
    disponible = etat;
}

// -----------------------------------------------------------------------------
// Envoi
// -----------------------------------------------------------------------------
bool Reseau::envoyer(Message message, float maintenant)
{
    // Identifiant inconnu : on n'accepte pas un message d'un intrus.
    const auto it = noeuds.find(message.emetteur);
    if (it == noeuds.end())
    {
        ++rejetes;
        return false;
    }

    // Le module radio de l'emetteur numerote, date et signe le message.
    if (message.numeroSequence == 0)
    {
        message.numeroSequence = ++it->second.sequence;
        message.instant = maintenant;
        signer(message);
    }

    if (message.destinataire == DESTINATAIRE_TOUS)
    {
        // Diffusion : une copie pour chaque autre noeud actif.
        for (const auto& [identifiant, noeud] : noeuds)
            if (identifiant != message.emetteur && noeud.actif)
                ajouterTransmission(message, identifiant, maintenant);
    }
    else
    {
        ajouterTransmission(message, message.destinataire, maintenant);
    }
    return true;
}

void Reseau::ajouterTransmission(const Message& message, const std::string& cible, float maintenant)
{
    Transmission t;
    t.message = message;
    t.cible = cible;
    t.depart = maintenant;
    t.arrivee = maintenant + LATENCE;
    ++envoyes;

    const auto emetteur = noeuds.find(message.emetteur);
    const auto destination = noeuds.find(cible);
    if (destination == noeuds.end())
    {
        t.pertePrevue = true;
        t.raisonPerte = "destinataire inconnu";
    }
    else
    {
        const Point2 a = emetteur->second.position;
        const Point2 b = destination->second.position;
        std::uniform_real_distribution<double> tirage(0.0, 1.0);
        if (std::hypot(b.x - a.x, b.y - a.y) > PORTEE)
        {
            t.pertePrevue = true;
            t.raisonPerte = "hors de portee";
        }
        else if (tirage(generateur) < probabilitePerte)
        {
            t.pertePrevue = true;
            t.raisonPerte = "interferences";
        }
    }
    transmissions.push_back(t);
}

// -----------------------------------------------------------------------------
// Acheminement
// -----------------------------------------------------------------------------
void Reseau::terminer(Transmission& t, Transmission::Statut statut, float maintenant,
                      const std::string& raison)
{
    t.statut = statut;
    t.instantFin = maintenant;
    if (!raison.empty())
        t.raisonPerte = raison;
    if (statut == Transmission::Statut::Livree)
        ++livres;
    else if (statut == Transmission::Statut::Perdue)
        ++perdus;
    else
        ++rejetes;
}

void Reseau::mettreAJour(float maintenant)
{
    for (Transmission& t : transmissions)
    {
        if (t.statut != Transmission::Statut::EnCours)
            continue;

        // Panne du reseau : tout ce qui est en route est perdu.
        if (!disponible)
        {
            terminer(t, Transmission::Statut::Perdue, maintenant, "reseau indisponible");
            continue;
        }
        // Portee ou interference : le signal s'eteint a mi-chemin.
        if (t.pertePrevue && maintenant >= t.depart + LATENCE * 0.5f)
        {
            terminer(t, Transmission::Statut::Perdue, maintenant);
            continue;
        }
        if (maintenant < t.arrivee)
            continue;

        auto destination = noeuds.find(t.cible);
        if (destination == noeuds.end() || !destination->second.actif)
            terminer(t, Transmission::Statut::Perdue, maintenant, "destinataire eteint");
        else if (!estIntegre(t.message))
            terminer(t, Transmission::Statut::Rejetee, maintenant, "message modifie");
        else
        {
            destination->second.boite.push_back(t.message);
            terminer(t, Transmission::Statut::Livree, maintenant);
        }
    }

    // On garde les transmissions terminees un court instant (affichage).
    while (!transmissions.empty() && transmissions.front().statut != Transmission::Statut::EnCours
           && maintenant - transmissions.front().instantFin > DUREE_TRACE)
        transmissions.pop_front();
    // Securite : la file ne grossit jamais indefiniment.
    while (transmissions.size() > 400)
        transmissions.pop_front();
}

std::vector<Message> Reseau::relever(const std::string& identifiant)
{
    const auto it = noeuds.find(identifiant);
    if (it == noeuds.end())
        return {};
    std::vector<Message> messages;
    messages.swap(it->second.boite);
    return messages;
}
