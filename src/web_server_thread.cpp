// Estimations indicatives pour Raspberry Pi (-O2): calcul CPU simple ~<1 us; E/S, allocations et appels externes variables; sleep/usleep donnent une attente minimale.
#include "thread_functions.h" // Rend visible la declaration de la fonction du thread web.
#include "robot_state.h"      // Fournit le signal d'arret partage avec le thread principal.

#include <cerrno>            // Permet de reconnaitre les interruptions des appels systeme.
#include <cstring>           // Fournit strerror pour decrire les erreurs de lancement.
#include <iostream>          // Permet d'afficher les messages de demarrage et d'erreur.
#include <spawn.h>           // Fournit posix_spawnp pour lancer le serveur sans shell.
#include <signal.h>          // Fournit SIGTERM pour arreter le serveur HTTP.
#include <sys/types.h>       // Declare pid_t.
#include <sys/wait.h>        // Fournit waitpid pour recolter le processus enfant.
#include <unistd.h>          // Fournit usleep et les fonctions de processus.

extern char **environ;

void web_server_thread() {                                                                  // Demarre le serveur HTTP utilise par l'interface web.
    char *const arguments[] = {
        const_cast<char *>("python3"),
        const_cast<char *>("-m"),
        const_cast<char *>("http.server"),
        const_cast<char *>("8080"),
        nullptr
    };
    pid_t server_pid = -1; // Temps estime: CPU: ~<1 us (estimation)
    const int spawn_error = posix_spawnp(&server_pid, "python3", nullptr, nullptr, arguments, environ); // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)
    if (spawn_error != 0) { // Temps estime: condition ~<1 us CPU
        std::cerr << "[WEB] Impossible de lancer le serveur Python: "
                  << std::strerror(spawn_error) << std::endl; // Temps estime: sortie console: duree variable (E/S)
        return; // Temps estime: CPU: ~<1 us (estimation)
    }

    std::cout << "[WEB] Serveur web sur http://localhost:8080" << std::endl; // Temps estime: sortie console: duree variable (E/S)

    int status = 0; // Temps estime: CPU: ~<1 us (estimation)
    while (!shutdown_requested) { // Temps estime: condition ~<1 us; boucle depend du nombre d iterations
        const pid_t result = waitpid(server_pid, &status, WNOHANG); // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)
        if (result == server_pid) { // Temps estime: condition ~<1 us CPU
            if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) { // Temps estime: condition ~<1 us CPU
                std::cerr << "[WEB] Le serveur HTTP s'est termine avec une erreur" << std::endl; // Temps estime: sortie console: duree variable (E/S)
            }
            return; // Temps estime: CPU: ~<1 us (estimation)
        }
        if (result == -1) { // Temps estime: condition ~<1 us CPU
            if (errno == EINTR) continue; // Temps estime: condition ~<1 us CPU
            std::cerr << "[WEB] Erreur pendant l'attente du serveur HTTP: "
                      << std::strerror(errno) << std::endl; // Temps estime: sortie console: duree variable (E/S)
            return; // Temps estime: CPU: ~<1 us (estimation)
        }
        usleep(100000); // Temps estime: attente demandee >= 100.0 ms
    }

    if (kill(server_pid, SIGTERM) == -1 && errno != ESRCH) { // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)
        std::cerr << "[WEB] Impossible d'arreter le serveur HTTP: "
                  << std::strerror(errno) << std::endl; // Temps estime: sortie console: duree variable (E/S)
    }
    while (waitpid(server_pid, &status, 0) == -1) { // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)
        if (errno == EINTR) continue; // Temps estime: condition ~<1 us CPU
        if (errno != ECHILD) { // Temps estime: condition ~<1 us CPU
            std::cerr << "[WEB] Impossible de recolter le serveur HTTP: "
                      << std::strerror(errno) << std::endl; // Temps estime: sortie console: duree variable (E/S)
        }
        break; // Temps estime: CPU: ~<1 us (estimation)
    }
}
