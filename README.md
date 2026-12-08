# GNSS Driven Robot

Logiciel embarqué de pilotage d’un robot mobile à partir d’un récepteur GNSS
RTK. Le programme C++ lit les positions GNSS sur le port série, commande quatre
moteurs via un Adafruit Motor HAT et expose une interface Web pour visualiser
la position et programmer des points de passage.

> **Attention :** ce projet commande des moteurs physiques. Testez-le d’abord
> roues levées, avec un moyen d’arrêter immédiatement l’alimentation. Le
> serveur WebSocket n’a pas d’authentification et écoute sur toutes les
> interfaces réseau : ne l’exposez pas à Internet ni à un réseau non fiable.

## Fonctionnalités

- Lecture du capteur GNSS sur le port série `/dev/ttyUSB0` en 115200 bauds, format 8N1.
- Configuration du récepteur avec des commandes de type UM982 et lecture des
  trames GGA `GNGGA` et `GPGGA`.
- Mise à jour de la position utilisée et affichée uniquement pour les modes
  de qualité GNSS 4 (RTK Fix) et 5 (RTK Float).
- Affichage de la position et de la trajectoire sur une carte Leaflet.
- Programmation de checkpoints par clic sur la carte et guidage séquentiel
  vers ces points. (Un point est considéré atteint dans un rayon d’environ
  1,5 m).
- Commande manuelle avant, arrière, gauche, droite et arrêt.
- Transmission des statistiques CPU et mémoire lues sur `/proc`.
- Communication entre l’interface et le robot par WebSocket.

## Matériel et prérequis

Le logiciel est prévu pour un système Linux de type Raspberry Pi. Le matériel
attendu par le code est :

- un récepteur GNSS compatible avec les commandes de configuration utilisées
  dans `src/gnss_thread.cpp`, connecté au port série `/dev/ttyUSB0` (ici un WTRTK982)
- un Adafruit Motor HAT (adresse I²C par défaut `0x60`)
- quatre moteurs à courant continu reliés aux ports 1 à 4 du HAT
- une carte disposant d’un bus I²C activé et des droits d’accès aux périphériques
  série et I²C.

Dépendances logicielles :

- `g++` avec prise en charge de C++11
- `make` et `pkg-config`
- la bibliothèque de développement `libwebsockets`
- Python 3 (le module standard `http.server` sert l’interface Web)
- un navigateur et une connexion réseau pour charger Leaflet et les
  tuiles OpenStreetMap.

Sur Debian ou Ubuntu, installez les outils de compilation et libwebsockets :

```sh
sudo apt update
sudo apt install build-essential pkg-config libwebsockets-dev
```

Python 3 est généralement déjà installé. Sinon :

```sh
sudo apt install python3
```

Activez l’interface I²C sur le système et vérifiez que l'accès à `/dev/i2c-*` et `/dev/ttyUSB0` est autorisé.
Le nom du port série est actuellement défini en dur dans `src/main.cpp`.

## Installation

Clonez le repertoire du projet :

```sh
git clone https://github.com/technovieux/gnss_driven_robot.git
cd gnss_driven_robot
```

## Compilation

Depuis la racine du dépôt :

```sh
make -C src
```

Le binaire généré est `src/robot_core`. 

Pour vérifier la compilation sansconserver le binaire temporaire :

```sh
make -C src compiletest
```

Pour supprimer le binaire compilé :

```sh
make -C src clean
```

## Démarrage

Lancez le programme depuis le dossier `src` : le serveur HTTP intégré utilise
le dossier courant pour trouver `index.html`, `style.css` et `script.js`.

```sh
cd src
./robot_core
```

Ouvrez ensuite **http://IP_DU_ROBOT:8080**. 
Le navigateur se connecte au serveur WebSocket sur le port `9002` du même hôte.

Le processus doit rester lancé pour que les deux serveurs, la lecture GNSS et le contrôle moteur fonctionnent. 
Arrêtez-le avec `Ctrl+C`, les threads se terminent proprement et le code libère les moteurs.

## Simulation GNSS en intérieur

Le simulateur Python intégré au dépôt envoie une trame `$GNGGA` valide chaque
seconde sur un port série en 115200 8N1. La position varie aléatoirement dans
un rayon configurable autour d'un point central et la qualité alterne entre
RTK Fix (4) et RTK Float (5). Les données reçues sur ce port sont aussi
affichées dans le terminal.

Le simulateur doit être connecté au port série du robot par une liaison
distincte (par exemple un second adaptateur USB-série ou un autre ordinateur),
avec TX et RX croisés et une masse commune. **Ne lancez pas le simulateur et
`robot_core` sur le même périphérique série** : le simulateur représente le
récepteur GNSS distant.

Sur l'ordinateur/adaptateur côté simulateur, lancez :

```sh
python3 src/gnss_serial_simulator.py --port /dev/ttyUSB0 --lat 48.8566 --lon 2.3522 --radius 5
```

Adaptez `/dev/ttyUSB0` au nom du port côté simulateur. Côté robot, lancez
`robot_core` normalement ; son port configuré est `/dev/ttyUSB0`. Les options
`--lat`, `--lon` et `--radius` permettent de choisir le centre et la zone de
déplacement. Le simulateur n'a besoin que de Python 3 et de sa bibliothèque
standard.

La qualité 4/5 active le guidage automatique si une route est programmée et
les commandes manuelles pilotent toujours les moteurs. Pour un essai d'interface
en intérieur, coupez l'alimentation des moteurs et n'utilisez pas le pilotage
manuel.

## Utilisation de l’interface

- **Carte :** affiche la position reçue et les points relevés pendant la
  session.
- **PROG :** active le mode programmation ; cliquez sur la carte pour ajouter
  des checkpoints. Cliquez sur **Effacer** pour effacer la route.
- **Pilotage manuel :** activez le mode manuel, puis utilisez les flèches.
  Relâcher une touche de direction envoie la commande d’arrêt.
- **Mesures :** le programme envoie les pourcentages CPU et mémoire au
  navigateur environ une fois par seconde.

Le contrôle automatique ne commande les moteurs que lorsqu’une route existe,
qu’une position a été reçue et que la qualité GNSS est au moins RTK Float
(mode 4 ou 5). 
En mode manuel, les commandes ont priorité sur le guidage automatique.

## Architecture

```text
src/
├── main.cpp                  # Initialisation série, WebSocket et threads
├── gnss_thread.cpp           # Lecture UART, analyse GGA et mises à jour GNSS
├── gnss_serial_simulator.py  # Simulateur GNSS série pour les essais en intérieur
├── test_gnss_serial_simulator.py # Tests du simulateur GNSS
├── motor_control_thread.cpp  # Guidage automatique et commandes manuelles
├── system_stats_thread.cpp   # Statistiques CPU/RAM et messages WebSocket
├── web_server_thread.cpp     # Serveur HTTP statique sur le port 8080
├── robot_state.h             # État partagé entre les threads
├── thread_functions.h        # Déclarations des threads
├── index.html                # Interface du tableau de bord
├── script.js                 # Carte et logique de l’interface
├── style.css                 # Styles de l’interface
├── Makefile                  # Compilation du binaire robot_core
└── lib/                       # Pilote I²C/PWM et classes Adafruit Motor HAT
```

Le serveur HTTP est lancé avec `python3 -m http.server 8080`. 
Le serveur WebSocket libwebsockets écoute sur le port `9002` et utilise le protocole
`robot-protocol`. 
L’interface envoie notamment des actions `add_checkpoint`, `clear_route` et `manual_move`. Les messages du robot sont des objets JSON de type `gnss_update` ou `system_stats`.

## Limites connues

- Le port série `/dev/ttyUSB0`, le débit, les ports moteurs et le port WebSocket
  sont actuellement codés en dur ; il n’existe pas encore de fichier de
  configuration.
- Le code transmet une trame GGA à un socket NTRIP seulement si celui-ci est
  déjà connecté, mais aucun client NTRIP n’est configuré dans le projet. Une
  source de corrections RTK doit donc être fournie/configurée séparément pour
  obtenir une solution RTK.
- La carte Leaflet et les fonds OpenStreetMap sont chargés depuis Internet.
- Le bouton d’export CSV et certains éléments de statut affichés par l’interface
  ne sont pas encore reliés à une fonctionnalité côté JavaScript.
- Le guidage utilise une approximation plane en degrés convertis en mètres ;
  il ne remplace pas un système de navigation ou un dispositif
  d’évitement d’obstacles.

## Dépannage

- **Erreur d’ouverture de l’UART :** vérifiez le câblage, le nom du périphérique
  série et les permissions d’accès.
- **Aucune trame dans le terminal :** lancez `robot_core` directement depuis
  `src` pour voir ses diagnostics. `[UART-RX]` indique les autres phrases NMEA,
  `[UART-GGA]` les trames GGA, et un avertissement périodique signale l’absence
  d’octets sur le port série.
- **Erreur libwebsockets lors de la compilation :** vérifiez que
  `libwebsockets-dev` et son fichier `pkg-config` sont installés.
- **Interface inaccessible :** lancez `robot_core` depuis `src`, vérifiez que
  les ports 8080 et 9002 sont libres et autorisés par le pare-feu.
- **Moteurs indisponibles :** vérifiez l’alimentation du HAT, le câblage I²C,
  l’activation d’I²C et l’adresse du contrôleur.
- **Pas de position affichée :** vérifiez que le récepteur émet des trames GGA
  et fournit une solution de mode 4 ou 5.

## Licence

Sauf mention contraire, les fichiers originaux de ce dépôt sont mis à
disposition sous **CC0 1.0 Universal** (domaine public).
La notice et le lien vers le texte officiel sont dans [`LICENCE`](./LICENCE).

Les fichiers de `src/lib/` portant les mentions de copyright de Tom Clarke
proviennent de [adafruit-motor-hat-cpp-library](https://github.com/tomfclarke/adafruit-motor-hat-cpp-library) et restent sous licence MIT. Ils ne sont pas couverts par la dédicace CC0.
