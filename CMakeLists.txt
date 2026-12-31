# =============================================================================
#  Projet Drone - Version 2
#  Simulation d'un drone agricole (C++17 / SFML 3.1)
#
#  Cibles :
#    - DroneCore   : bibliotheque de la logique (Drone, Carte, Simulation,
#                    capteurs du TD5).
#                    Elle n'utilise PAS SFML : on peut la tester seule.
#    - ProjetDrone : application graphique (DroneCore + InterfaceSFML).
#    - TestsDrone  : tests en console de la logique (DroneCore seule).
#
#  Configuration conseillee (compilateur identique a celui de SFML 3.1) :
#    cmake -S . -B build -G "MinGW Makefiles" ^
#          -DCMAKE_CXX_COMPILER=".../winlibs-...-gcc-14.2.0-.../mingw64/bin/c++.exe"
#    cmake --build build
#    ctest --test-dir build --output-on-failure
# =============================================================================
cmake_minimum_required(VERSION 3.28)

project(ProjetDrone VERSION 2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Tous les executables et les DLL au meme endroit (racine du dossier build).
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})

# Emplacement par defaut de SFML sur ce poste (peut etre remplace par -DSFML_DIR=...).
set(SFML_DIR_PAR_DEFAUT
    "C:/Users/lenovo/Downloads/OUTILS C++/SFML-3.1.0-windows-gcc-14.2.0-mingw-64-bit/SFML-3.1.0/lib/cmake/SFML")
if(NOT SFML_DIR AND EXISTS "${SFML_DIR_PAR_DEFAUT}")
    set(SFML_DIR "${SFML_DIR_PAR_DEFAUT}" CACHE PATH "Dossier de configuration CMake de SFML")
endif()

find_package(SFML 3.1 REQUIRED COMPONENTS Graphics Window System)

# Avertissements communs a toutes les cibles.
function(activer_avertissements cible)
    target_compile_options(${cible} PRIVATE -Wall -Wextra)
endfunction()

# -----------------------------------------------------------------------------
# 1) Logique du drone : aucune dependance a SFML.
# -----------------------------------------------------------------------------
add_library(DroneCore STATIC
    src/Drone.cpp
    src/Carte.cpp
    src/Simulation.cpp
    src/AgentDrone.cpp
    src/Message.cpp
    src/Reseau.cpp
    src/CapteurBatterie.cpp
    src/CapteurTemperature.cpp
    src/CentraleCapteurs.cpp
    src/Tache.cpp
    src/PlateformeCentrale.cpp
)
target_include_directories(DroneCore PUBLIC include)
activer_avertissements(DroneCore)

# -----------------------------------------------------------------------------
# 2) Application graphique.
# -----------------------------------------------------------------------------
add_executable(ProjetDrone
    src/main.cpp
    src/InterfaceSFML.cpp
)
target_link_libraries(ProjetDrone PRIVATE
    DroneCore
    SFML::Graphics
    SFML::Window
    SFML::System
)
activer_avertissements(ProjetDrone)

# -----------------------------------------------------------------------------
# 3) Tests de la logique, sans interface graphique.
# -----------------------------------------------------------------------------
add_executable(TestsDrone tests/TestsDrone.cpp)
target_link_libraries(TestsDrone PRIVATE DroneCore)
activer_avertissements(TestsDrone)

enable_testing()
add_test(NAME TestsDrone COMMAND TestsDrone)

# -----------------------------------------------------------------------------
# 4) Copie des DLL necessaires a cote des executables, pour qu'ils se lancent
#    meme si SFML ou GCC 14.2 ne sont pas dans le PATH (un autre GCC y est).
# -----------------------------------------------------------------------------
if(WIN32)
    # DLL de SFML (sfml-graphics-3.dll, ...).
    add_custom_command(TARGET ProjetDrone POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_RUNTIME_DLLS:ProjetDrone> $<TARGET_FILE_DIR:ProjetDrone>
        COMMAND_EXPAND_LISTS
    )

    # DLL d'execution du compilateur utilise (libstdc++, libgcc, winpthread).
    get_filename_component(DOSSIER_COMPILATEUR "${CMAKE_CXX_COMPILER}" DIRECTORY)
    set(DLL_COMPILATEUR "")
    foreach(nom libstdc++-6.dll libgcc_s_seh-1.dll libwinpthread-1.dll)
        if(EXISTS "${DOSSIER_COMPILATEUR}/${nom}")
            list(APPEND DLL_COMPILATEUR "${DOSSIER_COMPILATEUR}/${nom}")
        endif()
    endforeach()

    if(DLL_COMPILATEUR)
        foreach(cible ProjetDrone TestsDrone)
            add_custom_command(TARGET ${cible} POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                        ${DLL_COMPILATEUR} $<TARGET_FILE_DIR:${cible}>
            )
        endforeach()
    endif()
endif()
