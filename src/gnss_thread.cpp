// Estimations indicatives pour Raspberry Pi (-O2): calcul CPU simple ~<1 us; E/S, allocations et appels externes variables; sleep/usleep donnent une attente minimale.
#include "robot_state.h" // Donne acces a l'etat GNSS, au socket et a la route partages.
#include "thread_functions.h" // Rend visibles les declarations des fonctions GNSS.

#include <cmath> // Fournit atan2 pour calculer le cap GNSS.
#include <cstdio> // Fournit snprintf pour creer le message JSON.
#include <cstdlib> // Fournit atof et atoi pour convertir les champs numeriques.
#include <cstring> // Fournit les fonctions de manipulation des chaines C.
#include <iostream> // Permet d'afficher les messages de diagnostic GNSS.
#include <string> // Fournit le type texte des champs NMEA.
#include <unistd.h> // Fournit les fonctions de lecture et de temporisation serie.
#include <sys/socket.h> // Fournit send pour transmettre les trames au socket NTRIP.
#include <libwebsockets.h> // Fournit les fonctions d'envoi et de planification WebSocket.


void parse_nmea_gga(char *line) {                                                           // Analyse une trame GGA et actualise l'etat de position du robot.

    size_t len_line = strlen(line);                                                         // Calcule la longueur de la trame recue. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
    while (len_line > 0 && (line[len_line - 1] == '\r' || line[len_line - 1] == '\n')) {    // Repere les retours a la ligne finaux. [temps estime: condition ~<1 us; boucle depend du nombre d iterations]
        line[len_line - 1] = '\0';                                                          // Remplace le caractere de fin par le terminateur de chaine. [temps estime: CPU: ~<1 us (estimation)]
        len_line--;                                                                         // Met a jour la longueur apres suppression du caractere final. [temps estime: CPU: ~<1 us (estimation)]
    }

    if (strstr(line, "$GNGGA") == nullptr && strstr(line, "$GPGGA") == nullptr) return;     // Ignore les trames qui ne sont pas des messages GGA. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]


    char working_line[512];                                     // Reserve une copie modifiable de la trame. [temps estime: CPU: ~<1 us (estimation)]
    strncpy(working_line, line, sizeof(working_line) - 1);      // Copie la trame sans depasser la capacite disponible. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
    working_line[sizeof(working_line) - 1] = '\0';              // Garantit que la copie se termine par un caractere nul. [temps estime: CPU: ~<1 us (estimation)]

    std::vector<std::string> tokens;    // Conserve les champs NMEA decoupes. [temps estime: duree variable (allocation ou taille des donnees)]
    char *current = working_line;       // Pointe sur le champ en cours de decoupage. [temps estime: CPU: ~<1 us (estimation)]
    char *next = nullptr;               // Recevra l'adresse de la prochaine virgule. [temps estime: CPU: ~<1 us (estimation)]

    while (current != nullptr) {                        // Parcourt les champs de la trame jusqu'au dernier. [temps estime: condition ~<1 us; boucle depend du nombre d iterations]
        next = strchr(current, ',');                    // Cherche le separateur suivant dans la copie. [temps estime: CPU: ~<1 us (estimation)]
        if (next != nullptr) {                          // Traite un champ suivi d'une virgule. [temps estime: condition ~<1 us CPU]
            *next = '\0';                               // Termine le champ courant a l'emplacement de la virgule. [temps estime: CPU: ~<1 us (estimation)]
            tokens.push_back(std::string(current));     // Ajoute le champ courant au tableau de resultats. [temps estime: duree variable (allocation ou taille des donnees)]
            current = next + 1;                         // Positionne le pointeur sur le debut du champ suivant. [temps estime: CPU: ~<1 us (estimation)]
        } else {                                        // Traite le dernier champ, qui n'a pas de virgule apres lui.
            tokens.push_back(std::string(current));     // Ajoute le dernier champ au tableau. [temps estime: duree variable (allocation ou taille des donnees)]
            current = nullptr; // Temps estime: CPU: ~<1 us (estimation)
        }
    }


    if (tokens.size() >= 7) {                   // Verifie que les champs necessaires sont presents (latitude, direction N/S, longitude, direction E/W et mode de qualite). [temps estime: condition ~<1 us CPU]
        std::string raw_lat_str = tokens[2];    // Recupere la latitude au format NMEA DDMM.MMMM. [temps estime: duree variable (allocation ou taille des donnees)]
        std::string lat_dir_str = tokens[3];    // Recupere l'indicateur Nord ou Sud. [temps estime: duree variable (allocation ou taille des donnees)]
        std::string raw_lng_str = tokens[4];    // Recupere la longitude au format NMEA DDDMM.MMMM. [temps estime: duree variable (allocation ou taille des donnees)]
        std::string lng_dir_str = tokens[5];    // Recupere l'indicateur Est ou Ouest. [temps estime: duree variable (allocation ou taille des donnees)]
        std::string mode_str = tokens[6];       // Recupere le mode de qualite de la solution GNSS. [temps estime: duree variable (allocation ou taille des donnees)]

        if (!mode_str.empty()) {                // Evite de convertir un champ de qualite vide. [temps estime: condition ~<1 us CPU]
            int mode = atoi(mode_str.c_str());  // Convertit le mode de qualite en entier. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
            current_gnss_mode = mode;           // Met a jour le mode GNSS partage avec le controle moteur. [temps estime: CPU: ~<1 us (estimation)]

            // Affiche la trame et son niveau de qualite pour le diagnostic.
            std::cout << "[UART-GGA] " << line << std::endl;                    // affiche le contenu de la trame GGA. [temps estime: sortie console: duree variable (E/S)]
            std::cout << "[GNSS] GGA recue, qualite=" << mode << std::endl;     // affiche son mode de qualite. [temps estime: sortie console: duree variable (E/S)]


            if (mode == 4 || mode == 5) {   // Seules les solutions RTK Fix (4) et RTK Float (5) mettent a jour la position visible. [temps estime: condition ~<1 us CPU]

                if (!raw_lat_str.empty() && !raw_lng_str.empty()) {     // Verifie que latitude et longitude sont presentes. [temps estime: condition ~<1 us CPU]
                    double raw_lat = atof(raw_lat_str.c_str());         // Convertit la latitude NMEA en valeur numerique. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                    double raw_lng = atof(raw_lng_str.c_str());         // Convertit la longitude NMEA en valeur numerique. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]

                    // Convertit les coordonnees NMEA en degres decimaux attendus par Leaflet.
                    double lat = (int)(raw_lat / 100) + (raw_lat - ((int)(raw_lat / 100) * 100)) / 60.0; // Convertit la latitude DDMM.MMMM en degres decimaux. [temps estime: CPU: ~<1 us (estimation)]
                    double lng = (int)(raw_lng / 100) + (raw_lng - ((int)(raw_lng / 100) * 100)) / 60.0; // Convertit la longitude DDDMM.MMMM en degres decimaux. [temps estime: CPU: ~<1 us (estimation)]

                    if (lat_dir_str == "S") lat = -lat; // Rend negative une latitude situee au sud de l'equateur. [temps estime: condition ~<1 us CPU]
                    if (lng_dir_str == "W") lng = -lng; // Rend negative une longitude situee a l'ouest du meridien. [temps estime: condition ~<1 us CPU]
                    double altitude = 0.0; // Temps estime: CPU: ~<1 us (estimation)
                    if (tokens.size() > 9 && !tokens[9].empty()) altitude = atof(tokens[9].c_str()); // Altitude MSL en mètres (champ 9 du GGA) [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]

                    route_mutex.lock();                 // Protege les mises a jour de position partagees avec les autres threads. [temps estime: synchronisation: variable, attente possible]
                    if (current_position.lat != 0.0) {  // Calcule le cap si une position precedente est deja connue. [temps estime: condition ~<1 us CPU]
                        current_heading = atan2(lng - current_position.lng, lat - current_position.lat) * 180.0 / M_PI; // Calcule l'angle du deplacement en degres. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                    }
                    current_position.lat = lat;     // Enregistre la nouvelle latitude. [temps estime: CPU: ~<1 us (estimation)]
                    current_position.lng = lng;     // Enregistre la nouvelle longitude. [temps estime: CPU: ~<1 us (estimation)]
                    route_mutex.unlock();           // Libere le verrou apres la mise a jour de l'etat GNSS. [temps estime: synchronisation: variable, attente possible]

                    std::cout << "[GNSS] Position parsee lat=" << lat << " lon=" << lng << " mode=" << mode << "; envoi immediat WebSocket" << std::endl; // affiche les coordonnees converties. [temps estime: sortie console: duree variable (E/S)]

                    if (web_client != nullptr) {                            // Envoie une mise a jour seulement si un navigateur est connecte. [temps estime: condition ~<1 us CPU]
                        char json_msg[512];                                 // Reserve un tampon pour le message JSON de position. [temps estime: CPU: ~<1 us (estimation)]
                        int json_len = snprintf(json_msg, sizeof(json_msg), // Formate le message dans le tampon sans depassement.
                            "{\"type\":\"gnss_update\",\"lat\":%.7f,\"lng\":%.7f,\"mode\":%d,\"heading\":%.1f,\"altitude\":%.3f,\"remaining_cp\":%d}",
                            lat, lng, mode, current_heading, altitude, (int)checkpoints.size()); // Temps estime: CPU: ~<1 us (estimation)

                        unsigned char *buf = (unsigned char*)malloc(LWS_PRE + json_len);        // Alloue l'espace de transmission requis par libwebsockets. [temps estime: duree variable (allocation ou taille des donnees)]
                        if (buf != nullptr) {                                                   // Continue seulement si l'allocation a reussi. [temps estime: condition ~<1 us CPU]
                            memcpy(&buf[LWS_PRE], json_msg, json_len);                          // Copie le JSON apres la zone de reserve LWS_PRE. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                            lws_write(web_client, &buf[LWS_PRE], json_len, LWS_WRITE_TEXT);     // Transmet le message JSON comme texte WebSocket. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
                            free(buf);                                                          // Libere le tampon temporaire apres l'envoi. [temps estime: duree variable (allocation ou taille des donnees)]

                            lws_callback_on_writable(web_client);   // Planifie le prochain rappel d'ecriture WebSocket. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
                        }
                    }
                }
            }
        }
    }
}


void gnss_io_thread() {     // Configure le recepteur puis lit ses trames serie en continu.
    char line_buffer[512];  // Accumule les caracteres jusqu'a la fin d'une ligne NMEA. [temps estime: CPU: ~<1 us (estimation)]
    int idx = 0;            // Indique la position d'ecriture dans le tampon courant. [temps estime: CPU: ~<1 us (estimation)]

    const char *cmd_unlog = "unlog\r\n";            // Prepare la commande qui arrete les journaux existants du recepteur. [temps estime: CPU: ~<1 us (estimation)]
    const char *cmd_rover = "mode rover\r\n";       // Prepare la commande qui configure le recepteur en mode rover. [temps estime: CPU: ~<1 us (estimation)]
    const char *cmd_gga = "gpgga 1\r\n";       // Prepare l'activation d'une trame GGA sur le port serie. [temps estime: CPU: ~<1 us (estimation)]
    const char *cmd_sat1 = "rtcm1033 com2\r\n";     // Prepare l'activation du message de correction RTCM 1033. [temps estime: CPU: ~<1 us (estimation)]
    const char *cmd_sat2 = "rtcm1006 com2\r\n";     // Prepare l'activation du message de correction RTCM 1006. [temps estime: CPU: ~<1 us (estimation)]
    const char *cmd_sat3 = "rtcm1074 com2\r\n";     // Prepare l'activation du message de correction RTCM 1074. [temps estime: CPU: ~<1 us (estimation)]
    const char *cmd_sat4 = "rtcm1124 com2\r\n";     // Prepare l'activation du message de correction RTCM 1124. [temps estime: CPU: ~<1 us (estimation)]
    const char *cmd_sat5 = "rtcm1082 com2\r\n";     // Prepare l'activation du message de correction RTCM 1082. [temps estime: CPU: ~<1 us (estimation)]
    const char *cmd_sat6 = "rtcm1094 com2\r\n";     // Prepare l'activation du message de correction RTCM 1094. [temps estime: CPU: ~<1 us (estimation)]
    //const char *cmd_saveconfig = "saveconfig\r\n";  // Prepare la commande facultative de sauvegarde de la configuration.


    if (write(serial_fd, cmd_unlog, strlen(cmd_unlog)) < 0)             // Envoie la commande qui desactive les sorties precedentes.
        std::cerr << "[UART] Echec envoi commande unlog" << std::endl; // Temps estime: sortie console: duree variable (E/S)
    else
        std::cerr << "[UART] Commande unlog envoyee" << std::endl;      // Confirme l'envoi de la commande unlog. [temps estime: sortie console: duree variable (E/S)]
    usleep(150000); // Temps estime: attente demandee >= 150.0 ms

    if (write(serial_fd, cmd_rover, strlen(cmd_rover)) < 0)             // Envoie la configuration du mode rover.
        std::cerr << "[UART] Echec envoi commande rover" << std::endl; // Temps estime: sortie console: duree variable (E/S)
    else
        std::cerr << "[UART] Commande rover envoyee" << std::endl;      // Confirme l'envoi de la commande rover. [temps estime: sortie console: duree variable (E/S)]
    usleep(150000); // Temps estime: attente demandee >= 150.0 ms

    if (write(serial_fd, cmd_gga, strlen(cmd_gga)) < 0)                 // Active l'emission des trames GGA sur le port serie.
        std::cerr << "[UART] Echec envoi commande gngga 1" << std::endl; // Temps estime: sortie console: duree variable (E/S)
    else
        std::cerr << "[UART] Commande gngga 1 envoyee" << std::endl;    // Confirme l'activation de GGA. [temps estime: sortie console: duree variable (E/S)]
    usleep(150000); // Temps estime: attente demandee >= 150.0 ms

    if (write(serial_fd, cmd_sat1, strlen(cmd_sat1)) < 0)               // Active le message RTCM 1033.
        std::cerr << "[UART] Echec envoi commande rtcm1033" << std::endl; // Temps estime: sortie console: duree variable (E/S)
    else
        std::cerr << "[UART] Commande rtcm1033 envoyee" << std::endl;   // Confirme l'activation de RTCM 1033. [temps estime: sortie console: duree variable (E/S)]
    usleep(150000); // Temps estime: attente demandee >= 150.0 ms

    if (write(serial_fd, cmd_sat2, strlen(cmd_sat2)) < 0)               // Active le message RTCM 1006.
        std::cerr << "[UART] Echec envoi commande rtcm1006" << std::endl; // Temps estime: sortie console: duree variable (E/S)
    else
        std::cerr << "[UART] Commande rtcm1006 envoyee" << std::endl;   // Confirme l'activation de RTCM 1006. [temps estime: sortie console: duree variable (E/S)]
    usleep(150000); // Temps estime: attente demandee >= 150.0 ms

    if (write(serial_fd, cmd_sat3, strlen(cmd_sat3)) < 0)               // Active le message RTCM 1074.
        std::cerr << "[UART] Echec envoi commande rtcm1074" << std::endl; // Temps estime: sortie console: duree variable (E/S)
    else
        std::cerr << "[UART] Commande rtcm1074 envoyee" << std::endl;   // Confirme l'activation de RTCM 1074. [temps estime: sortie console: duree variable (E/S)]
    usleep(150000); // Temps estime: attente demandee >= 150.0 ms

    if (write(serial_fd, cmd_sat4, strlen(cmd_sat4)) < 0)               // Active le message RTCM 1124.
        std::cerr << "[UART] Echec envoi commande rtcm1124" << std::endl; // Temps estime: sortie console: duree variable (E/S)
    else
        std::cerr << "[UART] Commande rtcm1124 envoyee" << std::endl;   // Confirme l'activation de RTCM 1124. [temps estime: sortie console: duree variable (E/S)]
    usleep(150000); // Temps estime: attente demandee >= 150.0 ms

    if (write(serial_fd, cmd_sat5, strlen(cmd_sat5)) < 0)               // Active le message RTCM 1082.
        std::cerr << "[UART] Echec envoi commande rtcm1082" << std::endl; // Temps estime: sortie console: duree variable (E/S)
    else
        std::cerr << "[UART] Commande rtcm1082 envoyee" << std::endl;   // Confirme l'activation de RTCM 1082. [temps estime: sortie console: duree variable (E/S)]
    usleep(150000); // Temps estime: attente demandee >= 150.0 ms

    if (write(serial_fd, cmd_sat6, strlen(cmd_sat6)) < 0)               // Active le message RTCM 1094.
        std::cerr << "[UART] Echec envoi commande rtcm1094" << std::endl; // Temps estime: sortie console: duree variable (E/S)
    else
        std::cerr << "[UART] Commande rtcm1094 envoyee" << std::endl;   // Confirme l'activation de RTCM 1094. [temps estime: sortie console: duree variable (E/S)]
    usleep(150000); // Temps estime: attente demandee >= 150.0 ms

/*
    if (write(serial_fd, cmd_saveconfig, strlen(cmd_saveconfig)) < 0)   // Envoi la commande de sauvegarde au recepteur.
        std::cerr << "[UART] Echec envoi commande saveconfig" << std::endl;
    else
        std::cerr << "[UART] Commande saveconfig envoyee" << std::endl; // Confirmerait l'envoi de la commande.
    usleep(150000);
*/


    std::cerr << "[UART] Commandes UM982 envoyees; attente des trames GGA..." << std::endl; // Signale que le recepteur est configure et que la lecture commence. [temps estime: sortie console: duree variable (E/S)]


    while (!shutdown_requested) { // Lit le flux serie jusqu'a la demande d'arret. [temps estime: condition ~<1 us; boucle depend du nombre d iterations]
        char c;                                         // Recoit le prochain caractere disponible sur le port serie. [temps estime: CPU: ~<1 us (estimation)]
        if (read(serial_fd, &c, 1) > 0) {               // Lit un caractere lorsque le recepteur en a transmis un. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
            if (c != '\r' && c != '\n' && idx < 510) {  // Accumule les caracteres sauf les fins de ligne et les depassements. [temps estime: condition ~<1 us CPU]
                line_buffer[idx++] = c;                 // Ajoute le caractere au tampon et avance sa position. [temps estime: CPU: ~<1 us (estimation)]
            } 
            else if (c == '\n') {                       // Traite le tampon lorsque le caractere de fin de ligne est recu. [temps estime: condition ~<1 us CPU]
                line_buffer[idx] = '\0';                // Termine la ligne accumulee comme une chaine C. [temps estime: CPU: ~<1 us (estimation)]

                if (idx > 10) {                         // Ignore les lignes trop courtes pour constituer une trame utile. [temps estime: condition ~<1 us CPU]
                    if (strstr(line_buffer, "$GNGGA") || strstr(line_buffer, "$GPGGA")) {   // Detecte les deux variantes de trame GGA. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                        std::cerr << "[UART-GGA] " << line_buffer << std::endl;             // Affiche la trame GNSS recue. [temps estime: sortie console: duree variable (E/S)]
                    }
                    if ((strstr(line_buffer, "$GNGGA") || strstr(line_buffer, "$GPGGA")) && ntrip_sock != -1) { // Transmet GGA au serveur NTRIP si un socket existe. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                        char full_line[512];                                                                    // Reserve un tampon pour ajouter les fins de ligne NMEA. [temps estime: CPU: ~<1 us (estimation)]
                        snprintf(full_line, sizeof(full_line), "%s\r\n", line_buffer);                          // Reconstitue la trame avec ses separateurs CRLF. [temps estime: calcul CPU: ~<10 us, depend des donnees et de la plateforme]
                        send(ntrip_sock, full_line, strlen(full_line), 0);                                      // Envoie la trame au socket de corrections. [temps estime: E/S ou appel systeme: duree variable (us a ms, voire attente)]
                    }
                    parse_nmea_gga(line_buffer);        // Analyse la ligne pour mettre a jour la position du robot. [temps estime: appel: duree depend du corps, des donnees et des E/S]
                }
                idx = 0;                                // Reinitialise le tampon pour recevoir la prochaine ligne. [temps estime: CPU: ~<1 us (estimation)]
            }
        }
        usleep(500); // Temps estime: attente demandee >= 500 us
    }
}
