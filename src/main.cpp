// Estimations indicatives pour Raspberry Pi (-O2): calcul CPU simple ~<1 us; E/S, allocations et appels externes variables; sleep/usleep donnent une attente minimale.
//sudo apt update // Met a jour la liste des paquets sur un systeme Debian/Ubuntu.
//sudo apt install build-essential pkg-config libwebsockets-dev // Installe le compilateur et la dependance WebSocket.
//make -C src // Compile le programme avec le Makefile du dossier src.

#include <iostream>             // Fournit les flux d'affichage et de journalisation.
#include <stdio.h>              // Fournit les fonctions C de formatage et de lecture.
#include <stdlib.h>             // Fournit les fonctions C de gestion du processus et de conversion.
#include <string.h>             // Fournit les fonctions de manipulation des chaines C.
#include <unistd.h>             // Fournit close et les fonctions POSIX utilisees par le port serie.
#include <fcntl.h>              // Fournit les options d'ouverture du port serie.
#include <termios.h>            // Fournit la configuration POSIX du port serie.
#include <sys/socket.h>         // Fournit les types et fonctions de sockets.
#include <netdb.h>              // Fournit les declarations reseau standard.
#include <arpa/inet.h>          // Fournit les conversions d'adresses IP.
#include <thread>               // Permet de lancer les threads du robot.
#include <vector>               // Fournit le conteneur utilise pour les messages WebSocket.
#include <mutex>                // Fournit les verrous des etats partages.
#include <string>               // Fournit le type texte de la file WebSocket.
#include <sstream>              // Fournit les flux de texte standard.
#include <fstream>              // Fournit les flux de fichiers standard.
#include <iomanip>              // Fournit les options de formatage numerique.
#include <cstdint>              // Fournit les types entiers de taille fixe.
#include <cmath>                // Fournit les fonctions mathematiques standard.
#include <libwebsockets.h>      // Fournit les declarations du serveur WebSocket.
#include <cstdlib>              // Fournit system et les autres fonctions standard de processus.
#include <signal.h>             // Fournit la gestion du signal d'interruption.

#include "robot_state.h"        // Declare l'etat de partage du robot.
#include "thread_functions.h"   // Declare les fonctions executees dans les threads.

#define SERIAL_PORT    "/dev/ttyUSB0"   // chemin du port serie du recepteur GNSS.
#define BAUDRATE       B115200          // debit de communication serie a 115200 bauds.
#define WS_PORT        9002             // port d'ecoute du serveur WebSocket.

std::vector<Point> checkpoints;         // Definit la liste partagee des points de passage. [temps estime: duree variable (allocation ou taille des donnees)]
std::mutex route_mutex;                 // Definit le verrou qui protege la route et les donnees GNSS. [temps estime: CPU: ~<1 us (estimation)]
struct lws *web_client = nullptr;       // Initialise le pointeur du client WebSocket a l'etat deconnecte. [temps estime: CPU: ~<1 us (estimation)]
std::mutex ws_message_mutex;            // Definit le verrou de la file des messages WebSocket. [temps estime: CPU: ~<1 us (estimation)]
std::string ws_pending_message;         // Definit le message WebSocket en attente d'envoi. [temps estime: duree variable (allocation ou taille des donnees)]
int serial_fd = -1;                     // Initialise le descripteur serie a l'etat invalide. [temps estime: CPU: ~<1 us (estimation)]
int ntrip_sock = -1;                    // Initialise le socket NTRIP a l'etat invalide. [temps estime: CPU: ~<1 us (estimation)]
volatile sig_atomic_t shutdown_requested = 0; // Partage la demande d'arret avec le gestionnaire de signal et les threads. [temps estime: CPU: ~<1 us (estimation)]

Point current_position = {0.0, 0.0};    // Initialise la derniere position GNSS a l'origine. [temps estime: CPU: ~<1 us (estimation)]
double current_heading = 0.0;           // Initialise le cap du robot en degres. [temps estime: CPU: ~<1 us (estimation)]
int current_gnss_mode = 0;              // Initialise le mode GNSS avant toute mesure. [temps estime: CPU: ~<1 us (estimation)]

std::string manual_direction = "STOP";  // Initialise le mode manuel a l'arret. [temps estime: duree variable (allocation ou taille des donnees)]

void signal_handler(int sig) {          // Effectue l'arret demande par un signal du systeme.
    (void)sig;                          // Le gestionnaire ne fait que signaler l'arret, sans appeler de fonction non sure en signal. [temps estime: CPU: ~<1 us (estimation)]
    shutdown_requested = 1;             // Laisse le thread principal effectuer le nettoyage normal. [temps estime: CPU: ~<1 us (estimation)]
    std::cerr << "[SHUTDOWN] Arret demandé." << std::endl;      // Affiche un message de diagnostic pour confirmer la reception du signal d'arret. [temps estime: sortie console: duree variable (E/S)]
}

int init_serial(const char *portname) {                         // Ouvre et configure le port serie utilise par le recepteur.
    int fd = open(portname, O_RDWR | O_NOCTTY | O_NONBLOCK);    // Ouvre le port en lecture-ecriture sans en faire un terminal de controle. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
    if (fd == -1) return -1;                                    // Retourne une valeur invalide si l'ouverture echoue. [temps estime: condition ~<1 us CPU]
    struct termios options;                                     // Declare la structure des options de communication serie. [temps estime: CPU: ~<1 us (estimation)]
    if (tcgetattr(fd, &options) != 0) {                         // Recupere la configuration serie actuelle. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
        perror("[UART] tcgetattr");                             // Affiche la cause systeme de l'echec de lecture de configuration. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
        close(fd);                                              // Ferme le descripteur ouvert avant de quitter. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
        return -1;                                              // Indique que l'initialisation du port a echoue. [temps estime: CPU: ~<1 us (estimation)]
    }                                                          
    cfmakeraw(&options);                                        // Configure le port en mode brut sans traitement de texte. [temps estime: CPU: ~<1 us (estimation)]
    cfsetispeed(&options, BAUDRATE);                            // Definit le debit de reception. [temps estime: CPU: ~<1 us (estimation)]
    cfsetospeed(&options, BAUDRATE);                            // Definit le debit d'emission. [temps estime: CPU: ~<1 us (estimation)]
    options.c_cflag &= ~PARENB;                                 // Desactive le controle de parite. [temps estime: CPU: ~<1 us (estimation)]
    options.c_cflag &= ~CSTOPB;                                 // Configure une seule bit d'arret. [temps estime: CPU: ~<1 us (estimation)]
    options.c_cflag &= ~CSIZE;                                  // Efface le nombre de bits de donnees precedemment configure. [temps estime: CPU: ~<1 us (estimation)]
    options.c_cflag |= CS8 | CLOCAL | CREAD;                    // Configure huit bits de donnees et active reception locale. [temps estime: CPU: ~<1 us (estimation)]
    options.c_cc[VMIN] = 0;                                     // N'exige aucun minimum de caracteres pour la lecture. [temps estime: CPU: ~<1 us (estimation)]
    options.c_cc[VTIME] = 1;                                    // Definit un delai de lecture de 0,1 seconde. [temps estime: CPU: ~<1 us (estimation)]
    if (tcsetattr(fd, TCSANOW, &options) != 0) {                // Applique immediatement la configuration du port. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
        perror("[UART] tcsetattr");                             // Affiche la cause systeme de l'echec de configuration. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
        close(fd);                                              // Ferme le descripteur si les options n'ont pas pu etre appliquees. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
        return -1;                                              // Indique que l'initialisation du port a echoue. [temps estime: CPU: ~<1 us (estimation)]
    }                                                           
    tcflush(fd, TCIFLUSH);                                      // Vide les caracteres deja presents dans le tampon de reception. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]

    std::cerr << "[UART] Port " << portname << " ouvert en 115200 8N1 (mode brut)" << std::endl; // Confirme l'ouverture et le format du port. [temps estime: sortie console: duree variable (E/S)]

    return fd; // Retourne le descripteur serie configure. [temps estime: CPU: ~<1 us (estimation)]
}

static int callback_websocket(struct lws *wsi, enum lws_callback_reasons reason, void *user, void *in, size_t len) { // Traite les evenements du client WebSocket.
    
    switch (reason) {                                                                           // Selectionne le traitement selon le type de rappel libwebsockets. [temps estime: condition ~<1 us CPU]
        
        case LWS_CALLBACK_ESTABLISHED:                                                          // Traite la connexion d'un navigateur.
            web_client = wsi;                                                                   // Enregistre le client WebSocket courant. [temps estime: CPU: ~<1 us (estimation)]
            std::cerr << "[WS] Client navigateur connecte" << std::endl;                        // affiche l'ouverture de la connexion. [temps estime: sortie console: duree variable (E/S)]
            break; // Temps estime: CPU: ~<1 us (estimation)

        case LWS_CALLBACK_CLOSED:                                                               // Traite la fermeture d'une connexion navigateur.
            if (web_client == wsi) web_client = nullptr;                                        // Efface le client courant s'il correspond a la connexion fermee. [temps estime: condition ~<1 us CPU]
            std::cerr << "[WS] Client navigateur deconnecte" << std::endl;                      // affiche la fermeture de la connexion. [temps estime: sortie console: duree variable (E/S)]
            break; // Temps estime: CPU: ~<1 us (estimation)
        
        case LWS_CALLBACK_SERVER_WRITEABLE: {                                                   // Traite le moment ou le serveur peut ecrire vers le navigateur.
            std::string message;                                                                // Reserve une chaine pour le message a transmettre. [temps estime: duree variable (allocation ou taille des donnees)]
            {
                std::lock_guard<std::mutex> lock(ws_message_mutex);                             // Verrouille la file pendant l'extraction du message. [temps estime: synchronisation: variable, attente possible]
                message.swap(ws_pending_message);                                               // Recupere le message en attente et vide la file en une operation. [temps estime: CPU: ~<1 us (estimation)]
            }
            if (!message.empty()) {                                                             // N'envoie rien si aucun message n'est en attente. [temps estime: condition ~<1 us CPU]
                std::vector<unsigned char> buf(LWS_PRE + message.size());                       // Alloue un tampon avec l'espace reserve exige par LWS. [temps estime: duree variable (allocation ou taille des donnees)]
                memcpy(buf.data() + LWS_PRE, message.data(), message.size());                   // Copie le contenu du message dans le tampon d'envoi. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                const int written = lws_write(wsi, buf.data() + LWS_PRE, message.size(), LWS_WRITE_TEXT); // Envoie le message sous forme de texte. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
                
                if (written < 0) {                                                              // Detecte une erreur de transmission WebSocket. [temps estime: condition ~<1 us CPU]
                    std::cerr << "[WS] Echec lws_write" << std::endl;                           // Signale l'echec de l'ecriture. [temps estime: sortie console: duree variable (E/S)]
                    return -1;                                                                  // Indique a libwebsockets que le rappel a echoue. [temps estime: CPU: ~<1 us (estimation)]
                }

                if ((size_t)written != message.size()) {                                        // Verifie si le nombre d'octets envoyes est complet. [temps estime: condition ~<1 us CPU]
                    std::cerr << "[WS] Avertissement: message tronque (" << written             // Signale le nombre d'octets effectivement ecrits.
                              << "/" << message.size() << ")" << std::endl;                     // Affiche la taille attendue pour completer le diagnostic. [temps estime: sortie console: duree variable (E/S)]
                } 
                else {                                                                          // Traite le cas ou le message entier a ete envoye.
                    std::cerr << "[WS] Message envoye au navigateur: " << message << std::endl; // affiche le message transmis. [temps estime: sortie console: duree variable (E/S)]
                }
            }
            break; // Temps estime: CPU: ~<1 us (estimation)
        }
        case LWS_CALLBACK_RECEIVE: {                                                            // Traite une commande envoyee par le navigateur.
            
            const std::string payload((const char *)in, len);                                   // Copie la charge utile recue dans une chaine de taille connue. [temps estime: duree variable (allocation ou taille des donnees)]
            
            if (payload.find("\"action\":\"add_checkpoint\"") != std::string::npos) {           // Detecte la demande d'ajout d'un point de passage. [temps estime: duree variable (allocation ou taille des donnees)]
                const char *lat_ptr = strstr(payload.c_str(), "\"lat\":");                      // Cherche le champ de latitude dans le JSON recu. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                const char *lng_ptr = strstr(payload.c_str(), "\"lng\":");                      // Cherche le champ de longitude dans le JSON recu. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                
                if (lat_ptr && lng_ptr) {                                                       // Continue seulement si les deux coordonnees existent. [temps estime: condition ~<1 us CPU]
                    const double lat = atof(lat_ptr + 6);                                       // Convertit la valeur suivant le champ latitude. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                    const double lng = atof(lng_ptr + 6);                                       // Convertit la valeur suivant le champ longitude. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                    std::lock_guard<std::mutex> lock(route_mutex);                              // Protege l'ajout a la route partagee. [temps estime: synchronisation: variable, attente possible]
                    checkpoints.push_back({lat, lng});                                          // Ajoute le point recu a la fin de la route. [temps estime: duree variable (allocation ou taille des donnees)]
                }
            } 
            else if (payload.find("\"action\":\"clear_route\"") != std::string::npos) {         // Detecte la demande d'effacement de route. [temps estime: duree variable (allocation ou taille des donnees)]
                std::lock_guard<std::mutex> lock(route_mutex);                                  // Protege la modification de la route partagee. [temps estime: synchronisation: variable, attente possible]
                checkpoints.clear();                                                            // Supprime tous les points de passage. [temps estime: CPU: ~<1 us (estimation)]

            } 
            else if (payload.find("\"action\":\"manual_move\"") != std::string::npos) {         // Detecte une commande de mouvement manuel. [temps estime: duree variable (allocation ou taille des donnees)]
                const char *dir_ptr = strstr(payload.c_str(), "\"direction\":\"");              // Cherche la valeur du champ direction. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                if (dir_ptr) {                                                                  // Continue uniquement si le champ direction est present. [temps estime: condition ~<1 us CPU]
                    char dir[16] = {};                                                          // Reserve un tampon nul pour recevoir la direction. [temps estime: CPU: ~<1 us (estimation)]
                    if (sscanf(dir_ptr + 13, "%15[^\"]", dir) == 1) {                           // Lit la direction sans depasser le tampon. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                        std::lock_guard<std::mutex> lock(route_mutex);                          // Protege la commande manuelle partagee. [temps estime: synchronisation: variable, attente possible]
                        manual_direction = std::string(dir);                                    // Enregistre la nouvelle direction demandee. [temps estime: duree variable (allocation ou taille des donnees)]
                    }
                }
            }
            break; // Temps estime: CPU: ~<1 us (estimation)
        }

        default:
            break; // Ignore les autres evenements libwebsockets. [temps estime: CPU: ~<1 us (estimation)]
    }
    return 0; // Indique que le rappel a ete traite sans erreur. [temps estime: CPU: ~<1 us (estimation)]
}

static struct lws_protocols protocols[] = {                             // Declare les protocoles servis par le contexte WebSocket.
    { "robot-protocol", callback_websocket, 0, 4096, 0, nullptr, 0 },   // Associe le protocole robot a son rappel et a un tampon de 4096 octets.
    { nullptr, nullptr, 0, 0, 0, nullptr, 0 }                           // Termine le tableau des protocoles par une entree sentinelle.
};

int main() { // Programme principal

    signal(SIGINT, signal_handler);  // Demande un arret coordonne lors de Ctrl+C. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
    signal(SIGTERM, signal_handler); // Demande un arret coordonne lors de SIGTERM. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]

    serial_fd = init_serial(SERIAL_PORT);                           // Ouvre et configure le port serie du recepteur GNSS. [temps estime: appel: duree depend du corps, des donnees et des E/S]
    if (serial_fd == -1) {                                          // Verifie si le port serie a pu etre initialise. [temps estime: condition ~<1 us CPU]
        std::cerr << "Erreur de liaison série UART." << std::endl;  // Signale l'echec d'initialisation du recepteur. [temps estime: sortie console: duree variable (E/S)]
        return EXIT_FAILURE;                                        // Quitte avec un code d'erreur si le GNSS est inaccessible. [temps estime: CPU: ~<1 us (estimation)]
    }

    struct lws_context_creation_info ws_info;       // Declare les options de creation du serveur WebSocket. [temps estime: CPU: ~<1 us (estimation)]
    memset(&ws_info, 0, sizeof(ws_info));           // Initialise toutes les options avec des valeurs nulles. [temps estime: CPU: ~<1 us (estimation)]
    ws_info.port = WS_PORT;                         // Configure le port TCP d'ecoute du serveur. [temps estime: CPU: ~<1 us (estimation)]
    ws_info.protocols = protocols;                  // Associe les protocoles et rappels WebSocket declares plus haut. [temps estime: CPU: ~<1 us (estimation)]

    ws_info.iface = nullptr;                        // Ecoute sur toutes les interfaces reseau disponibles. [temps estime: CPU: ~<1 us (estimation)]

    struct lws_context *context = lws_create_context(&ws_info);     // Cree le contexte du serveur WebSocket. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
    
    if (context == nullptr) {                                       // Verifie si le contexte a ete cree correctement. [temps estime: condition ~<1 us CPU]

        std::cerr << "[WS] Impossible de creer le serveur WebSocket sur le port " << WS_PORT << std::endl; // Signale l'echec de creation du serveur. [temps estime: sortie console: duree variable (E/S)]
        close(serial_fd);                                           // Ferme le port serie qui a ete ouvert avant l'echec. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
        serial_fd = -1;                                             // Evite de reutiliser le descripteur ferme. [temps estime: CPU: ~<1 us (estimation)]
        return EXIT_FAILURE;    // Quitte avec un code d'erreur si WebSocket ne peut pas demarrer. [temps estime: CPU: ~<1 us (estimation)]
    }

    std::thread t_gnss(gnss_io_thread);             // Demarre le thread de lecture et de traitement GNSS. [temps estime: creation de thread ou E/S materielle: duree variable]
    std::thread t_motor(motor_control_thread);      // Demarre le thread de commande des moteurs. [temps estime: creation de thread ou E/S materielle: duree variable]
    std::thread t_stats(system_stats_thread);       // Demarre le thread de collecte des statistiques. [temps estime: creation de thread ou E/S materielle: duree variable]
    std::thread t_web(web_server_thread);           // Demarre le thread qui lance le serveur HTTP. [temps estime: creation de thread ou E/S materielle: duree variable]

    std::cout << "[SYSTEM] Serveur WebSocket en ecoute sur le port " << WS_PORT << std::endl; // Confirme le demarrage du serveur WebSocket. [temps estime: sortie console: duree variable (E/S)]
    
    while (!shutdown_requested) {                                                   // Maintient le serveur actif jusqu'a une demande d'arret. [temps estime: condition ~<1 us; boucle depend du nombre d iterations]
        if (lws_service(context, 5) < 0) {                                          // Traite les evenements et detecte une erreur de service. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
            std::cerr << "[WS] Erreur pendant le traitement des evenements" << std::endl; // Temps estime: sortie console: duree variable (E/S)
            shutdown_requested = 1;                                                // Arrete aussi les threads du robot en cas d'erreur WebSocket. [temps estime: CPU: ~<1 us (estimation)]
                std::cerr << "[SHUTDOWN] Erreur WebSocket - Arret." << std::endl;      // Affiche un message de diagnostic pour le signal d'arret. [temps estime: sortie console: duree variable (E/S)]
            break; // Temps estime: CPU: ~<1 us (estimation)
        }
        bool pending = false;                                                       // Initialise l'indicateur de message en attente. [temps estime: CPU: ~<1 us (estimation)]
        {
            std::lock_guard<std::mutex> lock(ws_message_mutex);                     // Verrouille la file pendant sa lecture. [temps estime: synchronisation: variable, attente possible]
            pending = !ws_pending_message.empty();                                  // Determine si un message attend d'etre envoye. [temps estime: CPU: ~<1 us (estimation)]
        }
        if (pending && web_client != nullptr) lws_callback_on_writable(web_client); // Planifie l'envoi si un message attend et qu'un client est connecte. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
    }
    
    if (t_web.joinable()) {                 // Verifie que le thread web peut etre rejoint. [temps estime: condition ~<1 us CPU]
        t_web.join();                       // Attend la fin du thread web. [temps estime: synchronisation: variable, attente possible]
    }

    t_gnss.join();                          // Attend la fin du thread GNSS. [temps estime: synchronisation: variable, attente possible]
    t_motor.join();                         // Attend la fin du thread de commande des moteurs. [temps estime: synchronisation: variable, attente possible]
    t_stats.join();                         // Attend la fin du thread de statistiques. [temps estime: synchronisation: variable, attente possible]

    lws_context_destroy(context);           // Detruit le contexte apres que les threads ont cesse de l'utiliser. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]

    if (serial_fd != -1) {                  // Ferme le port serie apres la fin du thread GNSS. [temps estime: condition ~<1 us CPU]
        close(serial_fd); // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)
        serial_fd = -1; // Temps estime: CPU: ~<1 us (estimation)
    }
    if (ntrip_sock != -1) {                 // Ferme le socket NTRIP apres la fin de son utilisation. [temps estime: condition ~<1 us CPU]
        close(ntrip_sock); // Temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)
        ntrip_sock = -1; // Temps estime: CPU: ~<1 us (estimation)
    }
    
    return 0;                               // Termine le programme. [temps estime: CPU: ~<1 us (estimation)]
}