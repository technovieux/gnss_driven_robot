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
    pid_t server_pid = -1;
    const int spawn_error = posix_spawnp(&server_pid, "python3", nullptr, nullptr, arguments, environ);
    if (spawn_error != 0) {
        std::cerr << "[WEB] Impossible de lancer le serveur Python: "
                  << std::strerror(spawn_error) << std::endl;
        return;
    }

    std::cout << "[WEB] Serveur web sur http://localhost:8080" << std::endl;

    int status = 0;
    while (!shutdown_requested) {
        const pid_t result = waitpid(server_pid, &status, WNOHANG);
        if (result == server_pid) {
            if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
                std::cerr << "[WEB] Le serveur HTTP s'est termine avec une erreur" << std::endl;
            }
            return;
        }
        if (result == -1) {
            if (errno == EINTR) continue;
            std::cerr << "[WEB] Erreur pendant l'attente du serveur HTTP: "
                      << std::strerror(errno) << std::endl;
            return;
        }
        usleep(100000);
    }

    if (kill(server_pid, SIGTERM) == -1 && errno != ESRCH) {
        std::cerr << "[WEB] Impossible d'arreter le serveur HTTP: "
                  << std::strerror(errno) << std::endl;
    }
    while (waitpid(server_pid, &status, 0) == -1) {
        if (errno == EINTR) continue;
        if (errno != ECHILD) {
            std::cerr << "[WEB] Impossible de recolter le serveur HTTP: "
                      << std::strerror(errno) << std::endl;
        }
        break;
    }
}
