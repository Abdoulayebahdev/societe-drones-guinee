# Documentation technique – Simulation de drone agricole (V2)

**Projet** : TD de C++ et de programmation orientée objet, « Conception d'une société de drones intelligents et coopératifs au service de la Guinée »
**Version documentée** : V2 (un seul drone, interface graphique SFML), thème *Projet A – Agriculture*
**Langage et outils** : C++17, SFML 3.1, CMake 3.28 ou plus, MinGW GCC 14.2 (Windows)

---

## Sommaire

1. [Présentation du projet](#1-présentation-du-projet)
2. [Organisation des fichiers](#2-organisation-des-fichiers)
3. [Architecture générale](#3-architecture-générale)
4. [Compiler, lancer, tester](#4-compiler-lancer-tester)
5. [`CMakeLists.txt`](#5-cmakeliststxt)
6. [`include/Types.hpp`](#6-includetypeshpp)
7. [`include/Carte.hpp` et `src/Carte.cpp`](#7-includecartehpp-et-srccartecpp)
8. [`include/Drone.hpp` et `src/Drone.cpp`](#8-includedronehpp-et-srcdronecpp)
9. [`include/Simulation.hpp` et `src/Simulation.cpp`](#9-includesimulationhpp-et-srcsimulationcpp)
10. [`include/InterfaceSFML.hpp` et `src/InterfaceSFML.cpp`](#10-includeinterfacesfmlhpp-et-srcinterfacesfmlcpp)
11. [`src/main.cpp`](#11-srcmaincpp)
12. [`tests/TestsDrone.cpp`](#12-teststestsdronecpp)
13. [Fichiers annexes et archives](#13-fichiers-annexes-et-archives)
14. [Machine à états complète](#14-machine-à-états-complète)
15. [Formules et calculs utilisés](#15-formules-et-calculs-utilisés)
16. [Commandes clavier](#16-commandes-clavier)
17. [Correspondance avec le sujet du professeur](#17-correspondance-avec-le-sujet-du-professeur)
18. [Notions de C++ utilisées](#18-notions-de-c-utilisées)
19. [Limites actuelles et évolutions prévues](#19-limites-actuelles-et-évolutions-prévues)

---

## 1. Présentation du projet

Le programme simule un **drone de surveillance agricole** qui vole au-dessus d'une exploitation représentée par une **carte de 10 × 10 cases**. L'opérateur pilote le drone au clavier : il le démarre, le prépare, le fait décoller, le déplace case par case, lance une mission d'observation automatique, le fait revenir à sa base, le recharge, et peut simuler une panne.

La V2 couvre les trois premières parties du sujet :

| Partie du sujet | Ce qui est réalisé |
|---|---|
| **TD1** – Premier drone virtuel | Classe `Drone` avec nom, identifiant, modèle, position, altitude, batterie et état ; méthodes `afficherInformations`, `demarrer`, `arreter`, `decoller`, `atterrir`, `recharger` ; création de trois drones (Alpha, Beta, Gamma) dans les tests. |
| **TD2** – États, déplacements, énergie | Énumération `EtatDrone` à 9 états, transitions contrôlées, batterie qui part de 100 %, consommation à chaque action, retour anticipé quand la batterie devient faible, batterie jamais négative, décollage interdit en défaut. |
| **TD3** – Carte et mission | Grille 10 × 10 avec les symboles D, A, O, B, X et « . », déplacements nord, sud, est, ouest sans sortir de la carte ni entrer dans une zone interdite, mission « quitter la base, aller sur une zone agricole, observer, revenir ». |
| **TD8** (niveau 1) | Règles de décision simples : batterie suffisante → mission autorisée ; batterie faible → retour ; défaut → mission suspendue. Recherche du plus court chemin par **BFS**. |

L'objectif de la V2 est aussi visuel : le drone est un **vrai quadricoptère animé** (repris de la V1), qui monte, descend, se déplace et tourne **progressivement**, sans téléportation.

### Aperçu de l'application

Ces images sont produites par l'application elle-même, avec le mode `--capture` (voir §10.14).

![Vol manuel : le drone pivote vers l'est en plein virage](images/vol-manuel-virage.png)
*Vol manuel : en plein virage, le drone pivote vers l'est (cap 35° NE). L'ombre portée reste au sol. La vue latérale reprend la scène de la V1.*

![Retour à la base](images/retour-base.png)
*Retour à la base : le drone suit son trajet case par case (pointillés orange) jusqu'à la plateforme.*

![Mission agricole : observation d'une zone](images/mission-observation.png)
*Mission agricole : vol stationnaire au-dessus d'une zone, avec l'anneau de progression de l'observation.*

![Défaut : descente d'urgence](images/descente-urgence.png)
*Défaut simulé : descente d'urgence (hélices à 45 %). Les zones déjà observées portent une coche verte (culture saine) ou un « ! » orange (anomalie).*

---

## 2. Organisation des fichiers

```
MonProjetDrone1/
├── CMakeLists.txt            Configuration de la compilation (3 cibles)
├── .gitignore                Fichiers que Git doit ignorer (build, .exe…)
├── include/                  En-têtes (.hpp) : déclarations des classes
│   ├── Types.hpp             Types communs : Case, Point2, Direction
│   ├── Carte.hpp             Classe Carte (grille 10 × 10, BFS)
│   ├── Drone.hpp             Classe Drone (états, énergie, mouvements)
│   ├── Simulation.hpp        Classe Simulation (règles, mission, journal)
│   └── InterfaceSFML.hpp     Classe InterfaceSFML (fenêtre et dessin)
├── src/                      Sources (.cpp) : définitions des méthodes
│   ├── Carte.cpp
│   ├── Drone.cpp
│   ├── Simulation.cpp
│   ├── InterfaceSFML.cpp
│   └── main.cpp              Point d'entrée du programme
├── tests/
│   └── TestsDrone.cpp        Tests de la logique, sans interface graphique
├── docs/
│   ├── DOCUMENTATION.md      Ce document (source Markdown)
│   ├── Documentation_Projet_Drone_V2.pdf   Version PDF à remettre
│   └── images/               Captures de l'application (mode --capture)
├── Drone-1.cpp               Archive : version console d'origine (V0)
├── CMakeLists_ancien.txt     Archive : configuration CMake de la V0
└── build/                    Dossier généré par CMake (non versionné)
```

**Pourquoi séparer `.hpp` et `.cpp` ?** Le fichier `.hpp` (en-tête) **déclare** ce qu'une classe sait faire : ses attributs et la signature de ses méthodes. Le fichier `.cpp` **définit** comment elle le fait. Les autres fichiers n'incluent que l'en-tête : ils connaissent l'interface de la classe sans dépendre de son implémentation. C'est l'application directe de l'**encapsulation**.

---

## 3. Architecture générale

### 3.1 Les quatre classes et leurs responsabilités

```
            ProjetDrone.exe                        TestsDrone.exe
   main.cpp ──► InterfaceSFML  (SFML)              tests/TestsDrone.cpp
                     │  lit (const) / commande             │
                     └─────────────────┬───────────────────┘
                                       ▼
                        DroneCore (bibliothèque, SANS SFML)
                 ┌─────────────────────────────────────────┐
                 │  Simulation ── possède ──► Drone         │
                 │      │                   ──► Carte       │
                 │      └── journal, observations, hasard   │
                 │  Types.hpp : Case, Point2, Direction     │
                 └─────────────────────────────────────────┘
```

| Classe | Rôle | Elle **ne fait pas** |
|---|---|---|
| `Carte` | Connaît le terrain : type de chaque case, base, zones agricoles. Calcule les plus courts chemins. | Elle ne connaît pas le drone. |
| `Drone` | Modèle du drone : identité, état, batterie, altitude, position, cap. Simule la **physique** (montée, descente, déplacement, rotation, consommation). | Il ne connaît pas la carte : il suit les chemins qu'on lui donne. |
| `Simulation` | Le « cerveau » : vérifie les commandes en fonction de la carte, calcule les trajets, décide des retours, gère la mission et le journal. | Elle ne dessine rien et n'utilise pas SFML. |
| `InterfaceSFML` | La « vue » : ouvre la fenêtre, lit le clavier, dessine la carte, le drone et le panneau. | Elle ne prend aucune décision sur le vol. |

### 3.2 Pourquoi cette séparation ?

1. **Testabilité.** `Drone`, `Carte` et `Simulation` forment la bibliothèque `DroneCore`, qui ne dépend pas de SFML. On peut donc vérifier toute la logique en console (`TestsDrone.exe`), sans ouvrir de fenêtre.
2. **Garantie par la compilation.** `TestsDrone` n'est pas lié à SFML. Si quelqu'un ajoutait par erreur un `#include <SFML/...>` dans la logique, la compilation des tests échouerait. La séparation est donc **vérifiée automatiquement**.
3. **Évolutivité.** Pour les TD suivants (plusieurs drones, communication, multi-agents), on réutilisera `Drone` et `Carte` tels quels, et seule la `Simulation` s'enrichira.
4. **Conformité au sujet** (TD4, partie 3) : le sujet demande de ne pas confondre « l'application de mission » et le « contrôle du vol ». Ici, `Simulation` joue le rôle de l'application de mission et `Drone` celui du contrôleur de vol.

### 3.3 Déroulement d'une image (60 fois par seconde)

```
InterfaceSFML::executer()
 ├─ lire les événements clavier ─► traiterTouche() ─► Simulation::xxx() ─► Drone::xxx()
 ├─ gererTouchesMaintenues()          (flèche gardée enfoncée)
 ├─ avancer(dt)
 │    ├─ Simulation::mettreAJour(dt)
 │    │    ├─ Drone::mettreAJour(dt)   altitude, translation, rotation, énergie, transitions
 │    │    ├─ gererMission(dt)         si EN MISSION
 │    │    ├─ verifierBatterie()       retour anticipé si nécessaire
 │    │    └─ journal des changements d'état
 │    └─ animation des hélices (purement visuelle)
 └─ dessiner()                         carte, drone, panneau
```

---

## 4. Compiler, lancer, tester

### 4.1 Pré-requis

- **Compilateur** : MinGW **GCC 14.2** (winlibs), le **même** que celui qui a servi à compiler SFML 3.1. Un autre GCC (le 16.2 présent dans le PATH, par exemple) risquerait de provoquer des erreurs de DLL au lancement.
- **SFML 3.1** pour GCC 14.2 (64 bits).
- **CMake** 3.28 ou plus.

### 4.2 Commandes

```bash
# 1. Configuration (une seule fois)
cmake -S . -B build -G "MinGW Makefiles" -DCMAKE_CXX_COMPILER="<chemin>/winlibs-...-gcc-14.2.0-.../mingw64/bin/c++.exe"

# 2. Compilation de toutes les cibles
cmake --build build

# 3. Tests de la logique
ctest --test-dir build --output-on-failure     # ou directement : build/TestsDrone.exe

# 4. Lancement de la simulation
build/ProjetDrone.exe

# 5. Scénario automatique avec images et contrôle de fluidité
build/ProjetDrone.exe --capture <dossier>
```

Le chemin de SFML est trouvé automatiquement sur ce poste (voir le `CMakeLists.txt`). Sur une autre machine, on ajoute `-DSFML_DIR=<chemin>/SFML-3.1.0/lib/cmake/SFML`.

### 4.3 Les trois cibles produites

| Cible | Type | Contenu | Dépend de SFML ? |
|---|---|---|---|
| `DroneCore` | bibliothèque statique (`libDroneCore.a`) | `Drone.cpp`, `Carte.cpp`, `Simulation.cpp` | Non |
| `ProjetDrone` | exécutable | `main.cpp`, `InterfaceSFML.cpp` + `DroneCore` | Oui |
| `TestsDrone` | exécutable console | `tests/TestsDrone.cpp` + `DroneCore` | Non |

---

## 5. `CMakeLists.txt`

[Voir le fichier](../CMakeLists.txt)

CMake est un **générateur de projets** : à partir de ce fichier, il produit les Makefiles qui compilent le code.

| Partie | Explication |
|---|---|
| `cmake_minimum_required(VERSION 3.28)` | Version minimale de CMake. La 3.28 gère bien SFML 3 et les expressions `$<TARGET_RUNTIME_DLLS>`. |
| `project(ProjetDrone VERSION 2.0 LANGUAGES CXX)` | Nom du projet, version 2.0, langage C++. |
| `CMAKE_CXX_STANDARD 17`, `..._REQUIRED ON`, `CMAKE_CXX_EXTENSIONS OFF` | Impose le **C++17 standard** (sans extensions propres à GCC). SFML 3 exige au moins C++17. |
| `CMAKE_RUNTIME_OUTPUT_DIRECTORY` | Place tous les `.exe` à la racine de `build/`, à côté des DLL. |
| `SFML_DIR_PAR_DEFAUT` + `if(NOT SFML_DIR ...)` | Si l'utilisateur ne précise pas où est SFML, on utilise le chemin connu de ce poste, à condition qu'il existe. |
| `find_package(SFML 3.1 REQUIRED COMPONENTS Graphics Window System)` | Cherche SFML 3.1 et ses trois modules. La configuration s'arrête avec une erreur claire s'il est introuvable. |
| `function(activer_avertissements cible)` | Petite fonction CMake qui ajoute `-Wall -Wextra` (avertissements du compilateur) à une cible. Le projet compile **sans aucun avertissement**. |
| `add_library(DroneCore STATIC ...)` | Crée la bibliothèque de logique. `target_include_directories(DroneCore PUBLIC include)` : toute cible qui utilise `DroneCore` voit aussi le dossier `include/`. |
| `add_executable(ProjetDrone ...)` + `target_link_libraries(... DroneCore SFML::Graphics ...)` | L'application graphique : la logique plus SFML. |
| `add_executable(TestsDrone ...)` + `target_link_libraries(TestsDrone PRIVATE DroneCore)` | Les tests : la logique **seule**. |
| `enable_testing()` + `add_test(...)` | Déclare les tests pour `ctest`. Un code de retour 0 signifie « réussi », 1 signifie « échec ». |
| Bloc `if(WIN32)` | Après chaque compilation, copie à côté des exécutables : les DLL de SFML (`$<TARGET_RUNTIME_DLLS:ProjetDrone>`), puis les DLL du compilateur (`libstdc++-6.dll`, `libgcc_s_seh-1.dll`, `libwinpthread-1.dll`). Les `.exe` se lancent ainsi par double-clic, même si SFML n'est pas dans le PATH. |

> Le type de build n'étant pas précisé, CMake utilise les **DLL de débogage** de SFML (`sfml-graphics-d-3.dll`…). C'est adapté au développement.

---

## 6. `include/Types.hpp`

[Voir le fichier](../include/Types.hpp)

Ce fichier regroupe les **petits types partagés** par toutes les classes. Grâce à lui, `Drone` n'a pas besoin d'inclure `Carte.hpp` : les deux classes restent indépendantes.

### `struct Case`
```cpp
struct Case { int x = 0; int y = 0; };
```
Une case de la grille, en coordonnées **entières**. `x` va de 0 (ouest) à 9 (est), `y` de 0 (**nord**, en haut de l'écran) à 9 (sud). Les valeurs par défaut (`= 0`) garantissent qu'une `Case` n'est jamais non initialisée.

Les opérateurs `==` et `!=` (fonctions `inline`) permettent d'écrire `drone.getCase() == base`. Le mot-clé `inline` est obligatoire pour une fonction définie dans un en-tête inclus par plusieurs fichiers : sans lui, l'éditeur de liens trouverait plusieurs définitions.

### `struct Point2`
Un point **continu** (`float`), exprimé en cases. Il sert à la **position affichée** du drone pendant un déplacement : par exemple `{0.5, 9.0}` quand le drone est à mi-chemin entre (0, 9) et (1, 9).

### `enum class Direction { Nord, Sud, Est, Ouest }`
Les quatre déplacements du TD3. Un `enum class` (énumération « fortement typée ») évite les confusions avec des entiers : on doit écrire `Direction::Nord`, et on ne peut pas comparer une direction à un nombre par erreur.

### `caseVoisine(Case depart, Direction direction)`
Renvoie la case adjacente : Nord → `y - 1`, Sud → `y + 1`, Est → `x + 1`, Ouest → `x - 1`. Le `switch` couvre les 4 cas ; le `return depart;` final est une sécurité qui évite un avertissement du compilateur.

### `capVers(int dx, int dy)`
Convertit un déplacement en **cap** (angle en degrés), comme sur une boussole : 0° = nord, 90° = est, 180° = sud, 270° = ouest.
- Formule : `atan2(dx, -dy)` en radians, multiplié par 57,2957795 (soit 180/π) pour obtenir des degrés.
- On utilise `-dy` parce que l'axe `y` de l'écran est orienté **vers le bas** : aller au nord, c'est `dy = -1`.
- Si le résultat est négatif (par exemple −90° pour l'ouest), on ajoute 360 pour rester entre 0 et 360.

| Déplacement | dx | dy | Cap |
|---|---|---|---|
| Nord | 0 | −1 | 0° |
| Est | +1 | 0 | 90° |
| Sud | 0 | +1 | 180° |
| Ouest | −1 | 0 | 270° |

---

## 7. `include/Carte.hpp` et `src/Carte.cpp`

[En-tête](../include/Carte.hpp) · [Source](../src/Carte.cpp)

### 7.1 Rôle
La classe `Carte` représente l'exploitation agricole du **TD3, exercice 1** : une grille de 10 × 10 cases avec les symboles imposés.

| Symbole | `TypeCase` | Signification | Le drone peut-il y aller ? |
|---|---|---|---|
| `.` | `Libre` | zone libre | oui |
| `A` | `Agricole` | zone agricole à observer | oui |
| `B` | `Base` | base de départ et de recharge | oui |
| `O` | `Obstacle` | obstacle (bosquet d'arbres) | **non** |
| `X` | `Interdite` | zone interdite | **non** |
| `D` | – | position du drone (affichage console seulement) | – |

### 7.2 Attributs (privés)
- `std::array<std::string, HAUTEUR> lignes` : les 10 lignes de la carte, une chaîne de 10 caractères par ligne. `std::array` est un tableau de taille fixe, plus sûr qu'un tableau C.
- `Case base` : position de la base.
- Constantes publiques `LARGEUR = 10` et `HAUTEUR = 10` (`static constexpr` : connues à la compilation et partagées par toutes les cartes).

### 7.3 Le constructeur `Carte::Carte()` ([Carte.cpp:10](../src/Carte.cpp#L10))
La carte est écrite « en dessin », ce qui la rend très lisible :
```
y=0  ..AA...X..
y=1  ..AA...X..
y=2  ......OO..
y=3  .OO.......
y=4  .O...AA.O.
y=5  .....AA.O.
y=6  ..XX......
y=7  ......O...
y=8  .......AA.
y=9  B......AA.
```
- **12 cases agricoles** réparties en trois champs de 2 × 2.
- **8 obstacles** et **4 cases interdites**, placés pour obliger parfois le drone à faire un détour.
- La boucle double qui suit **relit la grille** pour trouver le `B` : si on déplace la base dans le dessin, le code s'adapte tout seul.

### 7.4 Méthodes

| Méthode | Ligne | Explication |
|---|---|---|
| `estDansLimites(Case c)` | [32](../src/Carte.cpp#L32) | Vrai si `0 ≤ x < 10` et `0 ≤ y < 10`. Empêche de sortir de la carte (TD3, ex. 2). |
| `getType(Case c)` | [37](../src/Carte.cpp#L37) | Convertit le caractère de la grille en `TypeCase`. **Une case hors carte est considérée comme un obstacle** : les autres méthodes n'ont donc jamais à traiter ce cas à part. |
| `estAccessible(Case c)` | [52](../src/Carte.cpp#L52) | Dans la carte, et ni obstacle ni zone interdite. C'est la règle centrale qui répond à la question du TD3 « comment éviter qu'un drone entre dans une zone interdite ? ». |
| `peutAtterrir(Case c)` | [59](../src/Carte.cpp#L59) | Pour l'instant identique à `estAccessible`. Elle existe séparément pour pouvoir durcir la règle plus tard (par exemple interdire l'atterrissage dans les cultures). |
| `getBase()` | [64](../src/Carte.cpp#L64) | Renvoie la case de la base. |
| `getZonesAgricoles()` | [69](../src/Carte.cpp#L69) | Parcourt la grille et renvoie la liste (`std::vector<Case>`) des cases `A`. |
| `cheminBFS(depart, arrivee)` | [79](../src/Carte.cpp#L79) | **Plus court chemin** (voir 7.5). |
| `distance(depart, arrivee)` | [128](../src/Carte.cpp#L128) | Nombre de cases du plus court chemin, ou −1 si l'arrivée est inaccessible. |
| `getSymbole(Case c)` | [134](../src/Carte.cpp#L134) | Le caractère de la grille (espace si hors carte). |
| `afficherConsole(Case positionDrone)` | [139](../src/Carte.cpp#L139) | Affiche la grille en texte, avec `D` à la place du drone, comme demandé au TD3. |

### 7.5 L'algorithme BFS (parcours en largeur) en détail

Le **BFS** (*Breadth-First Search*) explore la carte **par cercles de distance croissante** : d'abord les cases à 1 pas, puis à 2 pas, etc. Toutes les cases coûtent un pas, donc la première fois qu'on atteint l'arrivée, on a forcément trouvé un **plus court chemin**. C'est l'algorithme cité au TD8, exercice 2.

Étapes du code :

1. **Cas particuliers** : si l'arrivée n'est pas accessible, ou si le départ est hors carte, on renvoie `std::nullopt` (« pas de résultat »). Si départ et arrivée sont identiques, on renvoie un chemin **vide** (il n'y a rien à parcourir).
2. **Tableau `precedent[y][x]`** : pour chaque case, il retient la case d'où l'on venait. La valeur `{-1, -1}` signifie « pas encore visitée ».
3. **File d'attente** (`std::queue<Case>`) : on y place le départ. Tant qu'elle n'est pas vide :
   - on retire la case en tête ;
   - si c'est l'arrivée, on s'arrête ;
   - sinon, pour chacune des 4 voisines (dans l'ordre N, E, S, O) **accessible et non visitée**, on note sa case précédente et on l'ajoute en fin de file.
4. **Arrivée jamais atteinte** (`precedent` vaut toujours −1) : on renvoie `std::nullopt`.
5. **Reconstruction** : on part de l'arrivée et on remonte les « précédents » jusqu'au départ. On obtient le chemin à l'envers, qu'on inverse avec `std::reverse`.

**Résultat** : un vecteur de cases, **sans** la case de départ mais **avec** l'arrivée. Chaque case est voisine de la précédente : le drone n'a qu'à les suivre dans l'ordre.

**Pourquoi `std::optional` ?** Le type de retour `std::optional<std::vector<Case>>` distingue clairement deux situations qu'un simple vecteur vide confondrait :
- « pas de chemin possible » : `nullopt` ;
- « déjà arrivé » : vecteur vide.

---

## 8. `include/Drone.hpp` et `src/Drone.cpp`

[En-tête](../include/Drone.hpp) · [Source](../src/Drone.cpp)

C'est la classe principale du TD1 et du TD2. Elle **n'utilise pas SFML**.

### 8.1 L'énumération `EtatDrone`
```cpp
enum class EtatDrone { Eteint, Repos, Preparation, EnVol, EnMission,
                       Retour, Atterrissage, Recharge, Defaut };
```
Les 9 états exigés par le TD2, exercice 1. À chaque instant, le drone est dans **un seul** état, et les méthodes vérifient l'état courant avant d'agir. C'est ce qui rend les transitions sûres : on ne peut pas, par exemple, décoller depuis ETEINT.

### 8.2 Les constantes de vol (publiques, `static constexpr`)

| Constante | Valeur | Rôle |
|---|---|---|
| `ALTITUDE_SECURITE` | 30 m | Altitude de croisière, atteinte après le décollage (TD2 : « atteindre une altitude de sécurité »). |
| `SEUIL_BATTERIE_FAIBLE` | 25 % | Seuil de sécurité : en dessous, retour obligatoire. |
| `BATTERIE_MIN_DECOLLAGE` | 15 % | Batterie minimale pour préparer et décoller. |
| `VITESSE_MAX` | 2 cases/s | Vitesse de croisière (1 case = 10 m, soit 20 m/s). |
| `ACCELERATION` / `DECELERATION` | 2,5 cases/s² | Rapidité avec laquelle le drone prend et perd de la vitesse. |
| `VITESSE_VIRAGE` | 0,8 case/s | Vitesse à laquelle le drone ralentit avant un virage. |
| `VITESSE_MIN` | 0,2 case/s | Vitesse plancher pour être sûr de finir un segment. |
| `VITESSE_ROTATION` | 300 °/s | Vitesse de pivotement (changement de cap). |
| `VITESSE_VERTICALE_MAX` | 7 m/s | Vitesse maximale de montée et de descente. |
| `ACCELERATION_VERTICALE` | 5 m/s² | Accélération et freinage verticaux. |
| `VITESSE_DESCENTE_URGENCE` | 4 m/s | Vitesse de descente limitée en cas de défaut. |
| `CONSO_STATIONNAIRE` | 0,5 %/s | Consommation pour rester en l'air. |
| `CONSO_DEPLACEMENT` | 0,6 %/s | Supplément à pleine vitesse (proportionnel à la vitesse). |
| `CONSO_MONTEE` | 0,8 %/s | Supplément en montée (proportionnel à la vitesse verticale). |
| `COUT_PREPARATION` | 1 % | Coût unique de la préparation. |
| `VITESSE_RECHARGE` | 12 %/s | Vitesse de recharge sur la base. |

Elles sont **publiques** pour que la `Simulation`, l'interface et les tests utilisent exactement les mêmes valeurs. Il n'y a ainsi aucun « nombre magique » recopié à plusieurs endroits.

### 8.3 Les attributs (privés : encapsulation)

| Groupe | Attributs | Explication |
|---|---|---|
| Identité (TD1) | `nom`, `identifiant`, `modele` | Par défaut : « Alpha », « D001 », « AgriScan X4 ». |
| Position logique (TD1) | `positionX`, `positionY` (`int`) | La case où se trouve le drone, **ou vers laquelle il se dirige** (la case est « réservée » dès le départ du déplacement). |
| Position affichée | `positionAffichee` (`Point2`) | Position continue qui avance petit à petit : c'est elle qu'on dessine. |
| Vol vertical | `altitude`, `altitudeCible`, `vitesseVerticale` | L'altitude se rapproche progressivement de `altitudeCible`. |
| Énergie et état | `batterie` (`float`, 0 à 100), `etat` | `batterie` est un `float` pour une consommation continue. Elle est affichée arrondie. |
| Orientation | `cap`, `capCible` | Le cap tourne progressivement vers `capCible`. |
| Déplacement | `vitesse`, `chemin` (`std::deque<Case>`), `enSegment`, `caseDepart`, `caseArrivee`, `progression` | Un **segment** est le passage d'une case à sa voisine. `progression` va de 0 (départ) à 1 (arrivée). `chemin` est la file des cases suivantes. |
| Drapeaux | `atterrissageSurBase`, `descenteUrgence` | Le premier indique que l'atterrissage suit un retour (il déclenchera la recharge). Le second que le drone descend en urgence. |

**Pourquoi `std::deque` pour le chemin ?** On retire les cases **par l'avant** (`pop_front`) au fur et à mesure qu'on les atteint, et on en ajoute **par l'arrière** (`push_back`). La `deque` fait ces deux opérations efficacement, contrairement au `vector`.

### 8.4 Le constructeur ([Drone.cpp:32](../src/Drone.cpp#L32))
```cpp
explicit Drone(std::string nom = "Alpha", std::string identifiant = "D001",
               std::string modele = "AgriScan X4", Case depart = {0, 0});
```
- Les **paramètres par défaut** permettent d'écrire `Drone drone;` (comme dans le premier test) ou `Drone droneB("Beta", "D002");` (TD1, exercice 4).
- `explicit` empêche une conversion implicite, par exemple d'un texte en drone.
- `std::move` **déplace** les chaînes reçues au lieu de les recopier, ce qui est plus efficace.
- Les autres attributs reçoivent leur valeur initiale directement dans la déclaration (`float batterie = 100.0f;`) : batterie à 100 % (TD2, règle a), état ÉTEINT, altitude 0.

### 8.5 Méthodes du TD1

| Méthode | Ligne | Condition | Effet |
|---|---|---|---|
| `afficherInformations() const` | [42](../src/Drone.cpp#L42) | toujours | Affiche en console le nom, l'identifiant, le modèle, la position, l'altitude, la batterie et l'état. `const` signifie qu'elle **ne modifie pas** le drone. |
| `demarrer()` | [54](../src/Drone.cpp#L54) | ÉTEINT | → REPOS |
| `arreter()` | [62](../src/Drone.cpp#L62) | REPOS ou PRÉPARATION | REPOS → ÉTEINT ; PRÉPARATION → REPOS (**annulation** de la préparation) |
| `preparer()` | [77](../src/Drone.cpp#L77) | REPOS et batterie ≥ 15 % | Consomme 1 % → PRÉPARATION |
| `decoller()` | [86](../src/Drone.cpp#L86) | PRÉPARATION et batterie ≥ 15 % | → EN VOL, `altitudeCible = 30`. **L'altitude ne change pas ici** : c'est `mettreAJour` qui la fait monter petit à petit. |
| `atterrir()` | [97](../src/Drone.cpp#L97) | EN VOL, drone immobile | → ATTERRISSAGE, `altitudeCible = 0` (descente progressive). |
| `recharger()` | [107](../src/Drone.cpp#L107) | REPOS et batterie < 100 % | → RECHARGE |

Toutes ces méthodes renvoient un **`bool`** : `true` si la commande a été acceptée, `false` si elle a été refusée. L'appelant sait ainsi toujours si l'action a eu lieu.

> **Question 3 du TD2** (« peut-on décoller lorsqu'un défaut est détecté ? ») : non. `decoller()` n'accepte **que** l'état PRÉPARATION, et un drone en DÉFAUT ne peut pas être préparé.

### 8.6 Méthodes du TD2

| Méthode | Ligne | Explication |
|---|---|---|
| `commencerMission()` | [118](../src/Drone.cpp#L118) | EN VOL, stabilisé à 30 m et immobile → EN MISSION. |
| `commencerRetour(chemin)` | [126](../src/Drone.cpp#L126) | Depuis EN VOL ou EN MISSION → RETOUR. Le chemin calculé par la Simulation **remplace** le trajet prévu. Le segment en cours se termine normalement, puis le drone suit le nouveau chemin. `atterrissageSurBase = true` prépare la recharge automatique. |
| `ajouterEtape(Case)` | [137](../src/Drone.cpp#L137) | Vol manuel : ajoute une case en fin de chemin (EN VOL uniquement). |
| `definirChemin(chemin)` | [145](../src/Drone.cpp#L145) | Mission : remplace le chemin (EN MISSION uniquement). |
| `simulerDefaut()` | [153](../src/Drone.cpp#L153) | Refusé si ÉTEINT ou déjà en DÉFAUT ; sinon appelle `declencherDefaut()`. |
| `declencherDefaut()` (privée) | [161](../src/Drone.cpp#L161) | → DÉFAUT, chemin effacé, `altitudeCible = 0`, `descenteUrgence = true` si le drone est en l'air. Le segment en cours se termine en freinant : le drone ne s'arrête jamais *entre* deux cases. |
| `reinitialiserDefaut(Case base)` | [172](../src/Drone.cpp#L172) | **Récupération logicielle** (touche T). Uniquement en DÉFAUT, au sol, sans segment en cours. Le drone est replacé sur la base, ÉTEINT, cap au nord, vitesses à zéro. La batterie n'est pas modifiée. Ce n'est **pas un vol** : la position est remise à jour par le logiciel, comme si un technicien rapportait le drone. |
| `estStabilise()` | [191](../src/Drone.cpp#L191) | Vrai si le drone est EN VOL, EN MISSION ou en RETOUR, à 30 m (à 5 cm près) **et** avec une vitesse verticale nulle (montée vraiment terminée). |

### 8.7 La simulation physique : `mettreAJour(float deltaTemps)` ([Drone.cpp:201](../src/Drone.cpp#L201))

Elle est appelée à chaque image avec `deltaTemps`, la durée écoulée en secondes (environ 1/60 s). Elle enchaîne **cinq étapes, toujours dans cet ordre** :

```cpp
mettreAJourAltitude(dt);     // 1. monter / descendre
mettreAJourTranslation(dt);  // 2. avancer sur la carte
mettreAJourRotation(dt);     // 3. tourner vers la direction suivie
mettreAJourEnergie(dt);      // 4. consommer / recharger
mettreAJourTransitions();    // 5. changements d'état automatiques
```

Toutes les grandeurs sont multipliées par `dt`. La simulation va donc **à la même vitesse quel que soit le nombre d'images par seconde**.

#### 1) `mettreAJourAltitude` ([ligne 213](../src/Drone.cpp#L213)) : montée et descente progressives
- On calcule l'**écart** entre l'altitude visée et l'altitude actuelle. S'il est inférieur à 1 cm, on se cale exactement sur la cible et on arrête.
- `sens` vaut +1 (monter) ou −1 (descendre).
- `vitesseMax` vaut 7 m/s, ou 4 m/s en descente d'urgence.
- `vitesseFreinage = √(2 × a × |écart|)` : la vitesse la plus élevée qui permet encore de **s'arrêter pile** à l'altitude visée avec la décélération `a`. C'est la formule physique de la distance de freinage (voir §15).
- La vitesse retenue est la plus petite de trois valeurs : `vitesse actuelle + a × dt` (accélération progressive), `vitesseMax` et `vitesseFreinage`. On impose un minimum de 0,3 m/s pour être sûr d'atteindre la cible.
- On avance : `altitude += vitesseVerticale × dt`. Si on dépasse la cible, on se cale dessus.

**Résultat** : le drone accélère doucement au décollage, monte à 7 m/s, puis **ralentit en approchant de 30 m**. La montée dure environ 5 à 6 secondes. L'atterrissage suit le même principe à l'envers.

#### 2) `mettreAJourTranslation` ([ligne 290](../src/Drone.cpp#L290)) : déplacement sur la carte
1. **Démarrer un segment** : si aucun segment n'est en cours, qu'il reste des cases dans `chemin` et que le drone est à son altitude de croisière (`peutCommencerSegment`, [ligne 243](../src/Drone.cpp#L243)), on appelle `commencerSegment` ([ligne 248](../src/Drone.cpp#L248)), qui :
   - retire la case suivante du chemin ;
   - met **immédiatement** à jour la position logique (`positionX/Y`). La case est « réservée », ce qui permet à la Simulation de calculer un trajet depuis la destination ;
   - calcule le nouveau `capCible` avec `capVers`.
2. **Pivot avant de partir** : si le drone est presque arrêté (vitesse < 0,05) et mal orienté (plus de 15° d'écart), il **tourne d'abord sur place**, puis avance. C'est ce qui donne l'effet « le drone s'oriente puis part ».
3. **Distance avant le prochain virage** (`distanceAvantVirage`, [ligne 265](../src/Drone.cpp#L265)) : la fin du segment en cours, plus toutes les cases suivantes **dans la même direction**. Si une case change de direction, `continueApres` vaut vrai.
4. **Vitesse** : on applique le même principe que pour l'altitude :
   `vitesse = min(vitesse + accélération × dt, VITESSE_MAX, √(vFin² + 2 × décélération × distance))`.
   `vFin` vaut 0,8 avant un virage, ou 0 à la fin du trajet. Le drone **freine donc avant les virages et avant l'arrivée**, et garde de l'élan dans les lignes droites.
5. **Avancer** : `progression += vitesse × dt`.
6. **Fin de segment** (`progression ≥ 1`) : la position affichée se cale exactement sur le centre de la case d'arrivée. S'il reste des cases, le segment suivant démarre **avec le surplus de progression** (`surplus`), donc sans perte de mouvement. Sinon, le drone s'arrête (vitesse 0).
7. **Position affichée** : interpolation linéaire entre la case de départ et la case d'arrivée :
   `position = départ + (arrivée − départ) × progression`.

#### 3) `mettreAJourRotation` ([ligne 336](../src/Drone.cpp#L336)) : orientation
- `ecartAngle(cap, capCible)` ([ligne 14](../src/Drone.cpp#L14)) calcule le **plus petit** angle à parcourir, entre −180° et +180°. Par exemple, pour passer de 350° à 10°, il vaut +20° et non −340°.
- Le cap tourne d'au plus 300 °/s × dt dans le bon sens. Quand il reste moins d'un pas, il se cale sur la cible.
- `normaliserAngle` ([ligne 19](../src/Drone.cpp#L19)) garde le cap entre 0 et 360°.

#### 4) `mettreAJourEnergie` ([ligne 346](../src/Drone.cpp#L346)) : batterie
- En vol (EN VOL, EN MISSION, RETOUR, ATTERRISSAGE) :
  `consommation = 0,5 + 0,6 × (vitesse / vitesse max) + 0,8 × (vitesse verticale / vitesse verticale max, seulement en montée)`, en % par seconde.
- `batterie = max(0, batterie − consommation × dt)` : la batterie **ne peut jamais être négative** (TD2, règle e).
- En RECHARGE : `batterie = min(100, batterie + 12 × dt)`.
- En DÉFAUT : aucune consommation. La descente d'urgence reste possible même à 0 %.

#### 5) `mettreAJourTransitions` ([ligne 369](../src/Drone.cpp#L369)) : changements d'état automatiques
- **Réflexe de sécurité** : si la batterie atteint 0 % alors que le drone est en l'air, `declencherDefaut()` : DÉFAUT et descente d'urgence. Le drone ne peut donc **plus rester bloqué en l'air** (c'était un bug de l'ancienne version).
- **RETOUR** : quand le trajet est terminé (drone sur la base), → ATTERRISSAGE.
- **ATTERRISSAGE** : à altitude 0, → RECHARGE si l'atterrissage suit un retour et que la batterie n'est pas pleine (enchaînement RETOUR → ATTERRISSAGE → RECHARGE du sujet), sinon → REPOS.
- **RECHARGE** : à 100 %, → REPOS.
- **DÉFAUT** : à altitude 0, la descente d'urgence est terminée.

### 8.8 `nomEtat(EtatDrone)` ([ligne 416](../src/Drone.cpp#L416))
Méthode **statique** (elle n'a pas besoin d'un drone précis) qui convertit un état en texte : « ETEINT », « EN VOL », etc. La Simulation l'utilise pour écrire « Etat : EN VOL -> EN MISSION » dans le journal. `getNomEtat()` renvoie le nom de l'état courant.

### 8.9 Les fonctions de l'espace de noms anonyme
En haut de `Drone.cpp`, `namespace { ... }` contient `ecartAngle`, `normaliserAngle` et `estEtatDeVol`. Un **espace de noms anonyme** rend ces fonctions **invisibles hors du fichier**. Ce sont des outils internes, qui ne font pas partie de l'interface de la classe.

---

## 9. `include/Simulation.hpp` et `src/Simulation.cpp`

[En-tête](../include/Simulation.hpp) · [Source](../src/Simulation.cpp)

La `Simulation` relie le drone et la carte. C'est ici que se trouvent les **règles** et les **décisions**.

### 9.1 La structure `Observation`
```cpp
struct Observation { Case zone; bool anomalie = false; float instant = 0.0f; };
```
Le résultat d'une observation simulée (TD3, exercice 3, étape 3) : la zone observée, la présence ou non d'une anomalie visuelle, et l'instant de l'observation.

### 9.2 Constantes
| Constante | Valeur | Rôle |
|---|---|---|
| `DUREE_OBSERVATION` | 1,2 s | Durée du vol stationnaire au-dessus d'une zone. |
| `MARGE_RETOUR` | 5 % | Marge de sécurité ajoutée au calcul du retour. |
| `TAILLE_JOURNAL` | 6 | Nombre de messages conservés dans le journal. |

### 9.3 Attributs (privés)
- `carte`, `drone` : la Simulation **possède** une carte et un drone (relation de **composition**). **L'ordre de déclaration compte** : `carte` est déclarée avant `drone`, car le drone est construit avec `carte.getBase()`. En C++, les attributs sont toujours construits dans l'ordre où ils sont déclarés.
- `journal` (`std::deque<std::string>`) : les derniers messages.
- `observations` (`std::vector<Observation>`) : les zones déjà observées.
- `zoneCible` (`std::optional<Case>`) : la zone visée par la mission, ou « aucune ».
- `minuterieObservation` : temps passé à observer, −1 si aucune observation n'est en cours.
- `generateur` (`std::mt19937`) : générateur de nombres pseudo-aléatoires, initialisé avec une **graine** (2026 par défaut). Avec la même graine, on obtient toujours les mêmes résultats, ce qui rend les tests **reproductibles**.
- `temps` : temps simulé écoulé.
- `instantRecuperation` : instant de la dernière récupération logicielle (pour afficher le bandeau).
- `etatPrecedent` : pour détecter les changements d'état et les écrire dans le journal.

### 9.4 Le constructeur ([Simulation.cpp:18](../src/Simulation.cpp#L18))
Il crée la carte, puis le drone « Alpha », « D001 », « AgriScan X4 » **posé sur la base**, initialise le générateur et écrit le premier message du journal.

### 9.5 `mettreAJour(deltaTemps)` ([ligne 30](../src/Simulation.cpp#L30)) : la boucle de simulation
1. Avance le temps.
2. `drone.mettreAJour(dt)` : la physique du drone.
3. Si le drone est EN MISSION, `gererMission(dt)`.
4. `verifierBatterie()` : la décision de retour anticipé.
5. Si l'état du drone a changé depuis l'image précédente, écrit « Etat : ANCIEN -> NOUVEAU » dans le journal (et « Batterie vide : descente d'urgence automatique » si c'est la batterie qui a provoqué le défaut). Toutes les transitions sont donc **visibles** dans l'interface.

### 9.6 Gestion intelligente de la batterie (TD2, exercice 3, et TD8)

| Méthode | Ligne | Explication |
|---|---|---|
| `coutTrajet(n)` | [58](../src/Simulation.cpp#L58) | Énergie pour parcourir `n` cases : durée `n / 2` s multipliée par la consommation en vol à pleine vitesse (0,5 + 0,6 = 1,1 %/s). Soit **0,55 % par case**. |
| `besoinRetourDepuis(case)` | [64](../src/Simulation.cpp#L64) | Énergie nécessaire pour rentrer : `coutTrajet(distance BFS jusqu'à la base)` + coût de l'atterrissage (30 m à une vitesse moyenne prudente de 0,6 × 7 m/s, soit environ 3,6 %) + marge de 5 %. Si la base est inaccessible, on renvoie 100 %. |
| `getBesoinRetour()` | [76](../src/Simulation.cpp#L76) | Le même calcul depuis la position actuelle. Affiché dans le panneau (« réserve retour ») et matérialisé par un trait blanc sur la jauge. |
| `verifierBatterie()` | [81](../src/Simulation.cpp#L81) | Appelée à chaque image, en vol stabilisé ou en mission. Si `batterie ≤ besoin de retour` **ou** `batterie ≤ 25 %`, elle déclenche `lancerRetour` avec le message « Batterie faible (x %) : retour anticipé ». Une fois le drone en RETOUR, elle ne revérifie plus, ce qui évite les déclenchements en boucle. |
| `lancerRetour(raison)` | [98](../src/Simulation.cpp#L98) | Calcule le chemin BFS de la position actuelle à la base, le transmet au drone (`commencerRetour`), annule la zone visée et écrit la raison dans le journal, avec le nombre de cases. |

**Réponse à la question du TD2 « pourquoi le retour doit-il être anticipé ? »** : on ne peut pas attendre que la batterie soit presque vide, car le trajet du retour consomme lui-même de l'énergie. Le programme calcule **en permanence** ce que coûterait le retour depuis la position actuelle, et rentre **avant** que la batterie passe sous cette valeur.

### 9.7 La mission agricole (TD3, exercice 3)

| Méthode | Ligne | Explication |
|---|---|---|
| `lancerMission()` | [308](../src/Simulation.cpp#L308) | Le drone doit être EN VOL, stabilisé et immobile. Si toutes les zones ont déjà été observées, la liste est remise à zéro (« nouvelle mission »). On cherche une première zone atteignable avec la batterie disponible : sinon, refus. Puis → EN MISSION, zone visée et chemin transmis au drone. |
| `trouverZoneSuivante(...)` | [113](../src/Simulation.cpp#L113) | Parmi les zones agricoles **non observées** et **atteignables** (chemin BFS existant), elle garde celles pour lesquelles `aller + observation + retour depuis la zone ≤ batterie`, puis choisit **la plus proche**. C'est une **planification simple** (TD8, niveau 2 : « choisir une mission en fonction de la distance et de l'énergie »). `resteDesZones` distingue « plus rien à observer » de « des zones restent, mais la batterie ne suffit pas ». |
| `gererMission(dt)` | [146](../src/Simulation.cpp#L146) | Appelée à chaque image en mission. Elle ne fait rien tant que le drone se déplace. Une fois le drone arrivé sur la zone : elle démarre la minuterie (« Observation de la zone… »), attend 1,2 s, puis enregistre une `Observation` (anomalie avec une probabilité de 25 %) et l'écrit dans le journal (« culture saine » ou « ANOMALIE visuelle détectée »). Ensuite, elle choisit la zone suivante, ou lance le retour : « Mission terminée » ou « Batterie insuffisante ». |
| `estObservee(zone)` | [193](../src/Simulation.cpp#L193) | Vrai si la zone figure dans `observations` (`std::any_of` avec une **lambda**). |
| `getProgressionObservation()` | [199](../src/Simulation.cpp#L199) | Avancement de l'observation entre 0 et 1 (−1 hors observation). Sert à dessiner l'anneau de progression autour du drone. |
| `getNombreZones()` | [206](../src/Simulation.cpp#L206) | Nombre de zones agricoles (12). |

### 9.8 Les commandes de l'opérateur

Chaque commande vérifie d'abord les règles qui **dépendent de la carte ou de la batterie**, puis délègue au drone. En cas de refus, elle écrit dans le journal un message qui commence par « Refuse : » et **explique pourquoi**. L'interface affiche ces messages en rouge clair.

| Commande | Ligne | Vérifications propres à la Simulation |
|---|---|---|
| `demarrer()` | [214](../src/Simulation.cpp#L214) | – |
| `arreter()` | [222](../src/Simulation.cpp#L222) | – |
| `preparer()` | [230](../src/Simulation.cpp#L230) | Batterie ≥ 15 %, sinon « recharger avec C ». |
| `decoller()` | [244](../src/Simulation.cpp#L244) | Le drone doit être en PRÉPARATION (message spécifique s'il est en défaut), et la batterie doit permettre de voler **puis de rentrer** (`max(15 %, besoin de retour)`). |
| `atterrir()` | [262](../src/Simulation.cpp#L262) | Seulement en vol libre (en mission, il faut utiliser R), drone immobile, case où l'atterrissage est autorisé. |
| `deplacer(direction, journaliserRefus)` | [282](../src/Simulation.cpp#L282) | Le drone doit être EN VOL et stabilisé, sans étape déjà en attente, et la case visée doit être dans la carte, sans obstacle ni zone interdite. Le paramètre `journaliserRefus = false` permet à l'interface de tester une flèche **maintenue** sans remplir le journal de refus. |
| `demanderRetour()` | [339](../src/Simulation.cpp#L339) | EN VOL ou EN MISSION. |
| `recharger()` | [351](../src/Simulation.cpp#L351) | Le drone doit être **sur la base**. |
| `simulerDefaut()` | [365](../src/Simulation.cpp#L365) | Annule la mission en cours. Le message est différent selon que le drone est en l'air (descente d'urgence) ou au sol. |
| `recupererDrone()` | [380](../src/Simulation.cpp#L380) | Seulement en DÉFAUT et une fois posé (« attendre la fin de la descente d'urgence »). Note l'instant (pour le bandeau) et écrit « RECUPERATION LOGICIELLE » dans le journal. |

### 9.9 Le journal
- `journaliser(message)` ([ligne 400](../src/Simulation.cpp#L400)) : ajoute l'horodatage `[mm:ss]` du temps simulé, puis supprime les plus anciens messages au-delà de 6.
- `refuser(message)` ([ligne 411](../src/Simulation.cpp#L411)) : raccourci qui préfixe le message par « Refuse : ».

---

## 10. `include/InterfaceSFML.hpp` et `src/InterfaceSFML.cpp`

[En-tête](../include/InterfaceSFML.hpp) · [Source](../src/InterfaceSFML.cpp)

C'est la seule partie du projet qui utilise SFML. Elle **lit** la Simulation (par des méthodes `const`) et lui **transmet** les commandes du clavier.

### 10.1 Mise en page de la fenêtre (1280 × 720 pixels)

```
┌──────────────────────────────────────────┬───────────────────────────────┐
│ SIMULATION DE DRONE AGRICOLE   légende   │                  Temps 00:48  │
├──────────────────────────────────────────┼───────────────────────────────┤
│                                          │ Identité + badge d'état        │
│                                          ├───────────────────────────────┤
│        Carte 10 × 10                     │ Batterie, altitude, vitesse,   │
│        (cases de 64 px)                  │ cap, position, zones           │
│        origine (24, 64)                  ├───────────────────────────────┤
│                                          │ Vue latérale (scène de la V1)  │
│                                          ├───────────────────────────────┤
│                                          │ Journal (5 derniers messages)  │
│                                          ├───────────────────────────────┤
│                                          │ Aide des commandes             │
└──────────────────────────────────────────┴───────────────────────────────┘
```

### 10.2 Attributs de la classe

| Attribut | Rôle |
|---|---|
| `simulation` (référence) | La simulation affichée. Une **référence** (`Simulation&`) : l'interface ne possède pas la simulation, elle l'utilise. |
| `police`, `policeGras` | Polices de caractères (Segoe UI, sinon Arial ou Calibri). |
| `policeChargee`, `fondPret` | Indiquent si l'initialisation a réussi (`estPrete()`). |
| `fondCarte` (`sf::RenderTexture`) | Image du terrain **dessinée une seule fois** au démarrage, puis simplement recopiée à chaque image (plus rapide). |
| `temps`, `angleHelices`, `vitesseHelices` | État **purement visuel** : angle de rotation et vitesse des hélices. |
| `etatAffiche`, `instantChangementEtat` | Détectent un changement d'état pour faire « flasher » le badge. |

### 10.3 Fonctions utilitaires (espace de noms anonyme, en haut du fichier)

| Fonction | Ligne | Rôle |
|---|---|---|
| `utf8(texte)` | [29](../src/InterfaceSFML.cpp#L29) | Convertit un texte UTF-8 en `sf::String`. **Sans elle, les accents (é, è, à…) s'afficheraient mal**, car SFML interpréterait les octets avec le codage de Windows. |
| `borner(v, min, max)` | [34](../src/InterfaceSFML.cpp#L34) | Limite une valeur à un intervalle. |
| `melanger(a, b, t)` | [39](../src/InterfaceSFML.cpp#L39) | Mélange deux couleurs (t = 0 donne a, t = 1 donne b). Sert aux dégradés et aux flashs. |
| `avecAlpha(c, a)` | [48](../src/InterfaceSFML.cpp#L48) | Change la transparence d'une couleur. |
| `couleurEtat(etat)` | [54](../src/InterfaceSFML.cpp#L54) | Une couleur par état (vert en mission, orange en retour, rouge en défaut…), utilisée pour le badge, le voyant, le trajet et le curseur d'altitude. |
| `libelleEtat(etat)` | [71](../src/InterfaceSFML.cpp#L71) | Le nom de l'état en français accentué (« EN PRÉPARATION », « EN DÉFAUT »…). |
| `pointCardinal(cap)` | [88](../src/InterfaceSFML.cpp#L88) | Convertit un cap en N, NE, E, SE, S, SO, O ou NO (8 secteurs de 45°). |
| `formater(...)` | [95](../src/InterfaceSFML.cpp#L95) | Met en forme des nombres (`snprintf`), par exemple « 13.9 m ». |
| `versEcran(Point2)` / `versEcran(Case)` | [275](../src/InterfaceSFML.cpp#L275) | Convertit une position en cases en pixels : `origine + (x + 0,5) × 64`. Le `+ 0,5` vise le **centre** de la case. |
| `trait(a, b, épaisseur, couleur)` | [286](../src/InterfaceSFML.cpp#L286) | Dessine un segment épais (un rectangle tourné de l'angle `atan2`). Sert aux coches, aux graduations et aux pointillés. |
| `dessinerCarteFond(zone)` | [265](../src/InterfaceSFML.cpp#L265) | Fond et bordure des cartes du panneau. |

### 10.4 Le dessin du quadricoptère : reprise et amélioration de la V1

Le dessin vient **directement** de la V1 (commit `9ccb8c5`, fonctions `dessinerHelice` et `dessinerDrone`). Les formes, tailles et couleurs d'origine sont conservées, et des détails ont été ajoutés.

Toutes ces fonctions dessinent en **coordonnées locales** : le centre du drone est en (0, 0) et **l'avant pointe vers le haut**. Elles reçoivent un `sf::RenderStates` qui contient une **transformation** (`sf::Transform`) : déplacement à la bonne position, **rotation selon le cap**, mise à l'échelle. Le même dessin sert donc à la fois sur la carte (tourné, réduit) et dans la vue latérale.

| Fonction | Ligne | Éléments de la V1 conservés | Améliorations |
|---|---|---|---|
| `dessinerHelice` | [110](../src/InterfaceSFML.cpp#L110) | Carénage rond (rayon 19, bleu foncé, contour cyan), deux pales croisées 34 × 5 qui tournent, moyeu blanc. | **Disque de rotation translucide** qui apparaît quand les hélices tournent vite, et pales qui deviennent plus transparentes : c'est l'effet de flou d'une vraie hélice. |
| `dessinerQuadricoptere` | [174](../src/InterfaceSFML.cpp#L174) | Deux bras en diagonale 145 × 11 (±45°), quatre hélices aux coins (±52, ±52) avec **sens de rotation alternés**, corps rond (rayon 25, contour bleu), voyant central. | **Feux de navigation** (verts à l'avant, rouges à l'arrière, comme sur un vrai drone), **nacelle caméra** à l'avant, **chevron** de direction sur le corps, voyant **coloré selon l'état** (clignote en préparation et en défaut, pulse en recharge). Ces éléments rendent l'**orientation** du drone visible d'un coup d'œil. |
| `dessinerSilhouette` | [148](../src/InterfaceSFML.cpp#L148) | – | Silhouette pleine (bras, carénages, corps) utilisée pour l'**ombre portée** : l'ombre a la forme du drone et tourne avec lui. |
| `dessinerPlateformeV1` | [248](../src/InterfaceSFML.cpp#L248) | Plateforme de départ de la V1 : dalle 260 × 210, contour jaune, cercle jaune. | Réutilisée à l'échelle d'une case pour la base de la carte, et à l'échelle de la vue latérale. |

### 10.5 Construction ([ligne 302](../src/InterfaceSFML.cpp#L302))
1. Essaie de charger une police parmi Segoe UI, Arial et Calibri. En cas d'échec, affiche un **message d'erreur clair** (l'ancienne version se fermait sans rien dire).
2. Charge une police grasse (Segoe UI Bold ou Arial Bold), sinon réutilise la police normale.
3. Prépare le fond de la carte (`preparerFondCarte`).

### 10.6 La boucle interactive `executer()` ([ligne 332](../src/InterfaceSFML.cpp#L332))
- Crée la fenêtre 1280 × 720 avec un **anticrénelage ×4** (bords des formes lissés), non redimensionnable, limitée à 60 images par seconde.
- `setKeyRepeatEnabled(false)` : désactive la répétition automatique des touches de Windows, qui provoquait des à-coups. Le maintien d'une flèche est géré par `gererTouchesMaintenues`.
- À chaque image :
  1. traite les événements (fermeture, Échap, autres touches) ;
  2. calcule `deltaTemps`, **borné à 0,05 s**. Si la fenêtre est déplacée ou bloquée un moment, le drone ne fait pas de bond ;
  3. gère les flèches maintenues (seulement si la fenêtre a le focus) ;
  4. `avancer(dt)` ;
  5. dessine et affiche.

### 10.7 `avancer(deltaTemps)` ([ligne 373](../src/InterfaceSFML.cpp#L373))
- Fait avancer la simulation.
- **Animation des hélices** : une vitesse visée selon l'état (0 % au sol, 30 % en préparation, 100 % en vol, 85 % à l'atterrissage, 45 % en descente d'urgence). La vitesse réelle s'en approche **progressivement** (`vitesse += (cible − vitesse) × min(1, 2,2 × dt)`), ce qui donne une montée et une baisse de régime naturelles. L'angle avance de `vitesse × 1440 °/s × dt`.
- Détecte un changement d'état pour le flash du badge.

### 10.8 Le clavier
- `traiterTouche(touche)` ([ligne 401](../src/InterfaceSFML.cpp#L401)) : associe chaque touche à une commande de la Simulation (voir §16). Espace décolle depuis la préparation et atterrit en vol libre.
- `gererTouchesMaintenues()` ([ligne 433](../src/InterfaceSFML.cpp#L433)) : si une flèche est **maintenue** pendant un déplacement et que le drone a dépassé 55 % de la case en cours, la case suivante est ajoutée **avant** l'arrivée. Le drone enchaîne donc sans s'arrêter, et son freinage tient compte de la suite du trajet. La syntaxe `const auto& [touche, direction]` est une **liaison structurée** du C++17.

### 10.9 Le dessin de chaque image : `dessiner(cible)` ([ligne 492](../src/InterfaceSFML.cpp#L492))
`cible` est un `sf::RenderTarget&` : soit la **fenêtre**, soit une **image hors écran** (mode capture). Le même code de dessin sert dans les deux cas. Ordre de dessin (du fond vers l'avant) :

1. **En-tête** (`dessinerEntete`, [ligne 654](../src/InterfaceSFML.cpp#L654)) : titre, sous-titre, légende des couleurs, horloge.
2. **Fond de carte** pré-rendu.
3. **Éléments de la carte** (`dessinerElementsCarte`, [ligne 682](../src/InterfaceSFML.cpp#L682)) :
   - feux de la base qui clignotent pendant le retour et l'atterrissage ;
   - zones observées : pastille verte avec une coche (culture saine) ou pastille orange avec un « ! » (anomalie) ;
   - zone visée par la mission : cadre jaune qui pulse ;
   - **trajet prévu** en pointillés de la couleur de l'état, depuis la position actuelle jusqu'à la destination (marquée d'un cercle).
4. **Drone** (`dessinerDroneSurCarte`, [ligne 777](../src/InterfaceSFML.cpp#L777)), voir 10.11.
5. **Bandeau « RÉCUPÉRATION LOGICIELLE »** pendant 3 secondes après la touche T, qui s'estompe à la fin.
6. **Panneau** de droite (`dessinerPanneau`), voir 10.12.

### 10.10 `preparerFondCarte()` ([ligne 526](../src/InterfaceSFML.cpp#L526))
Dessine une seule fois, dans une texture de 640 × 640 :
- **Herbe** en damier léger, pour que l'œil perçoive la grille.
- **Cases agricoles** : sol brun et 4 rangées de cultures vertes avec un reflet.
- **Obstacles** : bosquet de trois arbres (feuillage sombre, reflet clair) avec une ombre.
- **Zones interdites** : fond rouge sombre, bordure rouge et **hachures diagonales**. Les hachures sont calculées pour rester dans la case : pour chaque diagonale `x + y = c`, les extrémités sont bornées au carré.
- **Base** : la plateforme de la V1 réduite, avec un « H » d'hélistation.
- **Quadrillage** discret, comme dans la V1.

### 10.11 `dessinerDroneSurCarte()` : rendre l'altitude visible en vue de dessus
Sur une carte vue du dessus, on ne peut pas faire « monter » le drone vers le haut de l'écran, comme dans la V1 : on croirait qu'il part vers le nord. L'altitude est donc rendue par trois effets :
1. **Taille** : l'échelle passe de 0,36 au sol à 0,48 à 30 m (le drone se rapproche de la « caméra »).
2. **Ombre portée** : elle reste au sol et s'écarte en diagonale de `(altitude × 0,55 ; altitude × 0,75)` pixels, en devenant plus pâle. C'est l'idée de l'ombre de la V1, adaptée à la vue de dessus.
3. **Souffle des hélices** : trois anneaux qui s'élargissent sous le drone quand il est entre 0 et 8 m, au décollage et à l'atterrissage.

Le drone est ensuite dessiné avec la transformation : translation à sa position, **rotation de son cap**, mise à l'échelle. Pendant une observation, un **anneau de 32 points** se remplit autour de lui.

### 10.12 `dessinerPanneau()` ([ligne 839](../src/InterfaceSFML.cpp#L839))
- **Identité** : nom, identifiant, modèle.
- **Badge d'état** : couleur de l'état ; à chaque changement, il grossit légèrement et s'éclaircit pendant 0,8 s (**flash**). En dessous, une phrase explique la phase en cours (« Montée : 15 / 30 m », « Retour : 3 case(s) restante(s) », « Posé · T = récupération logicielle »…).
- **Batterie** : jauge de 330 px en **dégradé** (vert au-dessus de 50 %, orange, puis rouge sous 25 %), qui **clignote** en vol quand elle est faible. Un **trait blanc** marque la réserve nécessaire au retour, et le pourcentage est écrit à côté.
- **Télémétrie** : altitude, vitesse en m/s (1 case = 10 m), cap en degrés avec le point cardinal, position en mètres et en case, nombre de zones observées.
- **Journal** : les 5 derniers messages ; le plus récent en clair, les refus en rouge clair.
- **Aide** : rappel de toutes les touches.

### 10.13 `dessinerVueLaterale()` ([ligne 968](../src/InterfaceSFML.cpp#L968)) : la scène de la V1
Cette zone **conserve la représentation de la V1** : la plateforme jaune, l'ombre ronde qui reste au sol, et le drone qui **s'élève verticalement** (3,4 pixels par mètre). On y ajoute :
- une **échelle graduée** de 0 à 40 m ;
- la ligne pointillée jaune de l'**altitude de sécurité** (30 m) ;
- un **curseur** coloré à l'altitude actuelle ;
- l'altitude en grand, la vitesse verticale (« montée 7.0 m/s », « descente », « stable ») et le régime des hélices.

### 10.14 Le mode capture `capturer(dossier)` ([ligne 1035](../src/InterfaceSFML.cpp#L1035))
C'est un outil de **vérification** : il joue automatiquement un scénario complet **sans ouvrir de fenêtre**, enregistre des images PNG de l'application, et mesure la fluidité des mouvements.

- **Rendu hors écran** : `sf::RenderTexture` de 1280 × 720, dessiné avec exactement le même code que la fenêtre.
- **Scénario** : une liste d'`Etape { condition, action }` exécutées dans l'ordre, chacune dès que sa condition devient vraie (fonctions **lambda** stockées dans des `std::function`). Il enchaîne : démarrage, préparation, décollage, 6 déplacements manuels avec virage, retour, atterrissage et recharge, nouveau décollage, mission, défaut en plein déplacement après 3 observations, descente d'urgence, récupération logicielle.
- **Photos** : une seconde liste de déclencheurs, vérifiés à chaque image, prend une photo au moment voulu (en plein virage, à mi-retour, pendant l'observation…). On obtient 14 images.
- **Contrôle de continuité** : la simulation avance par pas fixes de 1/60 s. On mesure à chaque pas le plus grand saut de position, d'altitude et de cap, et on le compare au maximum physiquement possible (vitesse maximale × 1/60 s). Le programme affiche « Mouvements continus : OK » et renvoie 0 si tout est correct.
- `std::cout << std::unitbuf` force l'affichage immédiat du texte. Sans cela, le rapport pouvait se perdre à la fermeture, à cause du pilote OpenGL.

---

## 11. `src/main.cpp`

[Voir le fichier](../src/main.cpp)

Le point d'entrée est volontairement très court :
1. crée la `Simulation` ;
2. crée l'`InterfaceSFML` en lui donnant la simulation ;
3. si l'interface n'a pas pu s'initialiser (police introuvable…), affiche une erreur et renvoie 1 ;
4. si le programme est lancé avec `--capture DOSSIER`, lance le scénario automatique ;
5. sinon, ouvre la fenêtre interactive.

`argc` et `argv` sont les **arguments de la ligne de commande** : `argv[1]` vaut `"--capture"` et `argv[2]` le dossier.

---

## 12. `tests/TestsDrone.cpp`

[Voir le fichier](../tests/TestsDrone.cpp)

### 12.1 Principe
Le programme de tests utilise **uniquement** `DroneCore` (aucune fenêtre). Il vérifie le comportement réel en faisant avancer la simulation image par image (pas de 1/60 s).

### 12.2 La macro `VERIFIER(condition, message)`
Elle compte les réussites et les échecs, et affiche le fichier et la ligne de chaque échec. On n'utilise pas `assert`, qui est **désactivé en mode Release** (`NDEBUG`) : les tests ne vérifieraient alors plus rien. Le programme renvoie 1 si au moins un test échoue, ce que `ctest` détecte.

La macro est écrite dans un `do { ... } while (false)` : c'est la façon classique de faire qu'une macro se comporte comme **une seule instruction**, même dans un `if` sans accolades.

### 12.3 Outils
- `avancerJusqua(drone, avancer, condition, continuite, imagesMax)` : fait avancer le temps jusqu'à ce que la condition soit vraie, avec une limite de sécurité (2 minutes simulées par défaut). À chaque pas, il mesure les sauts de position, d'altitude et de cap, ainsi que la batterie minimale. C'est un **modèle de fonction** (`template`), qui accepte n'importe quelle lambda.
- `verifierContinuite(c, contexte)` : vérifie qu'aucun saut n'a dépassé la vitesse maximale.
- `decollerEtStabiliser(sim, c)` : démarre, prépare, décolle et attend 30 m.

### 12.4 Liste des tests (59 vérifications)

| Test | Ce qui est vérifié |
|---|---|
| `testEtatInitial` | Le drone commence ÉTEINT, à 100 % de batterie, au sol. |
| `testCarte` | Base présente ; limites ; obstacle et zone interdite inaccessibles ; **toutes les zones agricoles accessibles depuis la base** ; le BFS contourne l'obstacle (1, 4) et avance case par case. |
| `testDecollageEtAtterrissageProgressifs` | Pas de décollage depuis ÉTEINT ; pas de défaut sur un drone éteint ; annulation de la préparation par X ; après une image, le drone vient à peine de quitter le sol ; la montée et la descente durent plus de 3 s ; arrêt pile à 30 m ; aucun saut. |
| `testDeplacementAnimeEtOrientation` | Pas de déplacement au sol ; refus de sortir de la carte ; à mi-chemin le drone est **entre deux cases** ; il est **orienté à l'est** ; il arrive exactement au centre de la case ; il pivote ensuite vers le nord ; aucun saut. |
| `testRetourProgressif` | Après 4 déplacements, le retour dure **plus de 2 s** (pas de téléportation) ; le drone arrive sur la base ; enchaînement RETOUR → ATTERRISSAGE → RECHARGE → REPOS à 100 % ; aucun saut. |
| `testDefautBatterieVide` | Un drone laissé en vol stationnaire jusqu'à 0 % passe en DÉFAUT ; la batterie vaut exactement 0 (jamais négative) ; la descente d'urgence a lieu **malgré 0 %** ; la récupération est refusée en l'air et acceptée au sol. |
| `testDefautPendantDeplacement` | Un défaut au milieu d'un déplacement : le drone **termine sa case** puis se pose ; la récupération logicielle le replace ÉTEINT sur la base. |
| `testMissionComplete` | La mission observe les **12 zones** puis revient à la base, sans que la batterie tombe à 0 ; aucun saut. |
| `testTroisDrones` | TD1, exercice 4 : création et affichage d'Alpha, Beta et Gamma ; identifiants uniques. |

---

## 13. Fichiers annexes et archives

| Fichier | Rôle |
|---|---|
| [`.gitignore`](../.gitignore) | Indique à Git d'ignorer les fichiers générés : `build/`, `*.exe`, `*.o`, `*.a`, `*.dll`, `.vscode/`. |
| [`Drone-1.cpp`](../Drone-1.cpp) | **Archive de la V0** : première version en console (classe `Drone` avec nom, identifiant, carte 5 × 5, menu de déplacement, retour à 20 %). Conservée pour l'historique, elle n'est plus compilée. |
| [`CMakeLists_ancien.txt`](../CMakeLists_ancien.txt) | **Archive** de la configuration CMake de la V0. |
| `Drone-1.exe` | Exécutable de la V0 (ignoré par Git, conservé sur le disque). |
| `build/` | Généré par CMake : Makefiles, fichiers objets, `ProjetDrone.exe`, `TestsDrone.exe`, DLL copiées. |

**Historique Git** :
- `1c3566d` : V0 console ;
- `9ccb8c5` (tag `v1.0.0`) : V1 graphique, source du dessin du drone ;
- `6541280` (tag `v2-avant-refonte`) : état de la V2 avant la refonte.

---

## 14. Machine à états complète

```
                 D                 P                    ESPACE
   ┌────────┐ ──────► ┌───────┐ ──────► ┌─────────────┐ ──────► ┌────────┐
   │ ÉTEINT │         │ REPOS │         │ PRÉPARATION │         │ EN VOL │◄── flèches
   └────────┘ ◄────── └───────┘ ◄────── └─────────────┘         └────────┘    (reste EN VOL)
       ▲          X      │  ▲        X (annuler)                  │  │  │
       │                 │C │ 100 %                           M   │  │R │ ESPACE / L
       │                 ▼  │                                     ▼  │  ▼
       │            ┌──────────┐                        ┌────────────┐ │ ┌──────────────┐
       │            │ RECHARGE │◄────────────────────── │ EN MISSION │ │ │ ATTERRISSAGE │
       │            └──────────┘  (après un retour)     └────────────┘ │ └──────────────┘
       │                 ▲                 zones finies,     │         │       │ sol
       │                 │                 batterie, R       ▼         ▼       ▼
       │            ┌──────────────┐   arrivé sur     ┌─────────┐   REPOS (hors retour)
       │            │ ATTERRISSAGE │◄─── la base ──── │ RETOUR  │
       │            └──────────────┘                  └─────────┘
       │ T (au sol)
   ┌────────┐   ◄── F depuis tout état sauf ÉTEINT, ou batterie à 0 % en l'air
   │ DÉFAUT │       (descente d'urgence jusqu'au sol)
   └────────┘
```

| État | Entrée | Sorties possibles |
|---|---|---|
| ÉTEINT | départ, récupération T | D → REPOS |
| REPOS | D, fin d'atterrissage, fin de recharge, X en préparation | X → ÉTEINT · P → PRÉPARATION · C (sur la base) → RECHARGE · F → DÉFAUT |
| PRÉPARATION | P | Espace → EN VOL · X → REPOS · F → DÉFAUT |
| EN VOL | Espace | flèches (reste EN VOL) · M → EN MISSION · R ou batterie faible → RETOUR · Espace / L → ATTERRISSAGE · F → DÉFAUT |
| EN MISSION | M | fin des zones, batterie insuffisante ou R → RETOUR · F → DÉFAUT |
| RETOUR | R, décision batterie, fin de mission | arrivée sur la base → ATTERRISSAGE · F → DÉFAUT |
| ATTERRISSAGE | Espace / L, fin du retour | sol + après un retour → RECHARGE ; sinon → REPOS · F → DÉFAUT |
| RECHARGE | C, fin d'un retour | 100 % → REPOS · F → DÉFAUT |
| DÉFAUT | F, batterie à 0 % en vol | descente automatique jusqu'au sol, puis T → ÉTEINT sur la base |

---

## 15. Formules et calculs utilisés

### 15.1 Vitesse avec freinage anticipé
Pour s'arrêter sur une distance `d` avec une décélération `a`, en partant d'une vitesse `v` et en arrivant à une vitesse `v_fin`, il faut :

```
v² = v_fin² + 2 · a · d      donc      v_max_autorisée = √(v_fin² + 2 · a · d)
```

À chaque image, la vitesse retenue est :

```
v = min( v + a·dt ,  V_MAX ,  √(v_fin² + 2·a·d) )
```

- **Loin de l'arrivée**, c'est `V_MAX` qui limite : le drone est en croisière.
- **Au démarrage**, c'est `v + a·dt` qui limite : le drone accélère.
- **En approchant**, c'est la racine qui limite : le drone freine juste ce qu'il faut.

Cette même formule sert pour l'altitude (`a = 5 m/s²`, `V_MAX = 7 m/s`) et pour les déplacements (`a = 2,5 cases/s²`, `V_MAX = 2 cases/s`, `v_fin = 0,8` avant un virage).

### 15.2 Interpolation de la position
```
position = départ + (arrivée − départ) × progression      avec progression ∈ [0 ; 1]
```

### 15.3 Plus petit angle entre deux caps
```
écart = ((cible − cap + 540) mod 360) − 180      donne un résultat entre −180° et +180°
```

### 15.4 Énergie
| Grandeur | Formule | Exemple |
|---|---|---|
| Consommation en vol | `0,5 + 0,6·(v/2) + 0,8·(vz/7 si montée)` en %/s | 1,1 %/s à pleine vitesse horizontale |
| Coût d'un trajet | `n / 2 × 1,1` | 0,55 % par case |
| Coût de l'atterrissage | `30 / (7 × 0,6) × 0,5` | ≈ 3,6 % |
| Besoin de retour | `coût trajet + coût atterrissage + 5 %` | ≈ 8,6 % depuis la base, ≈ 18 % depuis la case la plus éloignée |
| Retour anticipé si | `batterie ≤ besoin de retour` **ou** `batterie ≤ 25 %` | |

### 15.5 Conversion de positions
- 1 case = 10 m : la vitesse affichée vaut `vitesse (cases/s) × 10` m/s.
- Pixel = `origine + (case + 0,5) × 64`.

---

## 16. Commandes clavier

| Touche | Action | État requis |
|---|---|---|
| **D** | Démarrer | ÉTEINT |
| **X** | Arrêter / annuler la préparation | REPOS / PRÉPARATION |
| **P** | Préparer le vol | REPOS, batterie ≥ 15 % |
| **Espace** | Décoller / atterrir sur place | PRÉPARATION / EN VOL |
| **L** | Atterrir sur place | EN VOL, immobile |
| **Flèches** | Se déplacer d'une case (maintenir pour enchaîner) | EN VOL, à 30 m |
| **M** | Lancer la mission agricole | EN VOL, à 30 m, immobile |
| **R** | Retour à la base | EN VOL ou EN MISSION |
| **C** | Recharger | REPOS, sur la base |
| **F** | Simuler un défaut | tout état sauf ÉTEINT |
| **T** | Récupération logicielle | DÉFAUT, au sol |
| **Échap** | Quitter | – |

---

## 17. Correspondance avec le sujet du professeur

| Exigence du sujet | Où dans le code |
|---|---|
| TD1 ex. 1 et 3 : attributs nom, identifiant, modèle, positionX/Y, altitude, batterie, état | `Drone.hpp`, attributs privés |
| TD1 ex. 3 : `afficherInformations`, `demarrer`, `arreter`, `decoller`, `atterrir`, `recharger` | `Drone.cpp`, lignes 42 à 107 |
| TD1 ex. 4 : trois drones Alpha, Beta, Gamma | `TestsDrone.cpp`, `testTroisDrones` |
| TD1 Q4 : attributs en `private` | encapsulation de toutes les classes |
| TD2 ex. 1 : `enum class EtatDrone` à 9 états | `Drone.hpp` |
| TD2 ex. 2 : transitions | méthodes de `Drone` + `mettreAJourTransitions` ; table au §14 |
| TD2 ex. 3a : batterie à 100 % | `float batterie = 100.0f;` |
| TD2 ex. 3b : chaque action consomme | `preparer` (1 %), `mettreAJourEnergie` |
| TD2 ex. 3c et 3d : interrompre la mission et rejoindre la zone de retour | `Simulation::verifierBatterie`, `lancerRetour` (chemin BFS vers la base) |
| TD2 ex. 3e : batterie jamais négative | `std::max(0.0f, ...)` |
| TD2 Q3 : pas de décollage en défaut | `Drone::decoller`, `Simulation::decoller` |
| TD2 Q4 : retour anticipé | calcul permanent de `getBesoinRetour()` |
| TD3 ex. 1 : grille 10 × 10 et symboles D, A, O, B, X, . | `Carte`, `afficherConsole` |
| TD3 ex. 2 : déplacements N, S, E, O sans sortir de la carte | `Simulation::deplacer`, `Carte::estDansLimites` |
| TD3 Q3 : éviter une zone interdite | `Carte::estAccessible`, BFS |
| TD3 ex. 3 : mission en 4 étapes | `lancerMission`, `gererMission`, `lancerRetour` |
| TD8 ex. 1 : système de décision | `verifierBatterie`, `trouverZoneSuivante`, `simulerDefaut` |
| TD8 ex. 2 : recherche d'itinéraire (BFS) | `Carte::cheminBFS` |
| Partie XI h : mécanisme d'arrêt et procédure de sécurité | F (défaut et descente d'urgence), R (reprise en main), T (récupération) |
| Partie X : code commenté, rapport de tests | commentaires dans chaque fichier, `TestsDrone` |

---

## 18. Notions de C++ utilisées

| Notion | Où | Explication rapide |
|---|---|---|
| Classe, objet | `Drone`, `Carte`, `Simulation`, `InterfaceSFML` | Une classe décrit un type, un objet en est une instance. |
| Encapsulation | attributs `private`, accesseurs `get...` | On protège l'état interne : seul le drone modifie sa batterie. |
| Composition | `Simulation` possède `Carte` et `Drone` | « A un » : la simulation est composée de ces objets. |
| Référence | `InterfaceSFML` reçoit `Simulation&` | Accès à un objet existant sans le copier. |
| Méthode `const` | `getBatterie() const`, `afficherInformations() const` | Promet de ne pas modifier l'objet. |
| `static constexpr` | constantes de `Drone`, `Carte`, `Simulation` | Valeur partagée, connue à la compilation. |
| Méthode statique | `Drone::nomEtat` | Appartient à la classe, pas à un objet. |
| `enum class` | `EtatDrone`, `Direction`, `TypeCase` | Énumérations fortement typées. |
| `struct` | `Case`, `Point2`, `Observation` | Regroupement de données simples, publiques. |
| Paramètres par défaut | constructeur de `Drone` | `Drone d;` et `Drone d("Beta", "D002");` fonctionnent tous les deux. |
| Surcharge d'opérateurs | `operator==` sur `Case` | Comparer deux cases avec `==`. |
| Surcharge de fonctions | `versEcran(Point2)` et `versEcran(Case)` | Même nom, paramètres différents. |
| Conteneurs de la STL | `std::vector`, `std::deque`, `std::array`, `std::queue` | Structures de données standard. |
| `std::optional` | `cheminBFS`, `zoneCible` | Une valeur qui peut être absente. |
| Lambda | `any_of(..., [zone](...){...})`, scénario de capture | Petite fonction anonyme définie sur place. |
| `std::function` | `Etape` du mode capture | Stocke n'importe quelle fonction ou lambda. |
| Modèle de fonction (template) | `avancerJusqua` dans les tests | Fonction générique. |
| Liaison structurée (C++17) | `const auto& [touche, direction]` | Décompose une paire en deux variables. |
| Espace de noms anonyme | haut des `.cpp` | Fonctions internes invisibles ailleurs. |
| `std::move` | constructeur de `Drone` | Transfère une chaîne sans la copier. |
| Nombres aléatoires | `std::mt19937`, `uniform_int_distribution` | Hasard reproductible grâce à la graine. |

---

## 19. Limites actuelles et évolutions prévues

**Limites de la V2** (volontaires, pour rester sur le périmètre choisi) :
- Un seul drone dans l'interface (les trois drones du TD1 existent seulement dans les tests).
- Pas encore de capteurs (`ICapteur`, TD5), de messages entre drones (TD6), de coopération multi-agents (TD7), d'A* ni d'apprentissage (TD8), ni de plateforme ou de base de données (TD9).
- La touche B (vidange de batterie pour la démonstration) prévue au plan n'est pas encore ajoutée.
- Les messages du journal sont écrits sans accents (choix fait pour la console).

**Comment l'architecture prépare la suite** :
- **TD5 (capteurs)** : une interface `ICapteur` avec `CapteurBatterie` et `CapteurTemperature`, qui liraient les valeurs du `Drone` et les transmettraient à la `Simulation` (le « système de décision »).
- **TD6 et TD7 (communication, multi-agents)** : la `Simulation` contiendrait un `std::vector<Drone>` ; une structure `Message { emetteur, destinataire, type, contenu, sequence }` et une méthode `envoyerMessage` ; une classe `AgentDrone` avec `observer`, `decider`, `communiquer`, `executerMission`. La `Carte` et le BFS seraient réutilisés tels quels.
- **TD8 (A\*)** : un `cheminAStar` à côté de `cheminBFS`, avec la même signature.
- **TD9 (tableau de bord)** : le panneau actuel est déjà une première maquette (état, batterie, missions, alertes).
