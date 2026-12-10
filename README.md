# Burger C++ — cascade dynamique, ROS 2 Humble

**Projet indépendant, version expérimentale 0.1.0.** Aucun fichier du projet
Python existant n'est remplacé. Tous les exécutables applicatifs et l'analyse
hors ligne sont en C++17 ; le lancement est en XML, la configuration en YAML.

**État de validation :** cœur mathématique et analyseur compilés/testés hors ROS.
Parité numérique testée sur 11 265 pas des cinq essais réels Python fournis.
**Nœuds ROS non compilés ni exécutés dans l'environnement de préparation**, car
ROS Humble y est absent. Les tests de transport sont fournis, mais restent à
exécuter sous Humble. Commencer par compilation/tests puis lancement désarmé.
Cette archive ne doit pas être présentée comme une version déjà validée sur robot.

## Architecture et latence

| Exécutable | Fonction | Fréquence |
|---|---|---:|
| `burger_controller` | Acquisition, supervision et cascade | calcul 20 Hz |
| `burger_guard` | Vérification puis sortie vers le pilote | 50 Hz |
| `burger_visualization` | Référence et chemin odométrique RViz | 1 Hz |
| `burger_recorder` | CSV et paramètres sur disque | réception des ticks |
| `burger_report` | Analyse d'un dossier de résultats, sans ROS | hors ligne |

Le calcul possède son propre fil avec une horloge monotone. Il ne fait aucun
appel ROS, aucune publication, aucune recherche dans le graphe ROS, aucun accès
disque, aucune construction de chemin RViz ni sérialisation JSON. Les filtres
sont mis à jour une fois par nouvelle mesure dans les callbacks d'acquisition.

L'exécuteur ROS et le fil de calcul sont dans le même processus contrôleur,
mais dans **deux fils distincts**. La lecture des mesures utilise un try_lock :
le calcul ne patiente pas si le verrou est occupé et vérifie l'âge des données.
La sortie traverse une file SPSC bornée à 127 éléments utiles ; une saturation
verrouille un défaut. Le fil ROS ne publie pas une commande calculée depuis
plus de 100 ms et conserve son horodatage de calcul. Il ne réestampille jamais
une commande ancienne comme fraîche. Les commandes en attente d'un arrêt
opérateur sont forcées à zéro avant publication.

RViz et disque sont dans **deux autres processus**. Leur télémétrie best-effort
peut perdre des messages ; les numéros de séquence permettent de le détecter.
L'enregistreur transmet son état ; sa disparition ou une erreur d'écriture
arrête le suivi lorsqu'il est activé. La présence d'un processus séparé ne
supprime pas le partage du CPU, du réseau et du disque du Raspberry.

Le C++ et cette architecture ne garantissent pas le temps réel dur. La commande
est limitée à 0.10 m/s, 0.8 rad/s et 0.15 m/s tangentielle par roue, avec entraxe
0.160 m. Limite d'intervalle de calcul 0.2 s, expiration du relais 0.3 s.
Les changements d'horloge, mesures invalides/anciennes et sorties de relais
incohérentes provoquent un arrêt verrouillé. Une mesure redevenue valide ne
relance pas le robot. Un arrêt logiciel n'est pas un arrêt mécanique instantané ;
le relais ne couvre pas sa propre panne ni celles du calculateur/pilote.

## Organisation

- `src/nonlinear_robust_controller/include/nonlinear_robust_controller/core.hpp` : mathématiques sans ROS.
- `src/nonlinear_robust_controller/include/nonlinear_robust_controller/runtime.hpp` : file bornée, états, schéma CSV.
- `src/nonlinear_robust_controller/include/nonlinear_robust_controller/ros_common.hpp` : paramètres et conversions ROS.
- `src/nonlinear_robust_controller/src/` : les cinq exécutables C++.
- `src/nonlinear_robust_controller/config/burger.yaml` : configuration commune centralisée.
- `src/nonlinear_robust_controller/launch/hardware.launch.xml` : lancement indépendant.
- `src/nonlinear_robust_controller/test/` : parité Python/C++, file concurrente et transport ROS.
- `docs/` : mathématiques, données et validation.

Les gains, modèles identifiés et limites sont chargés du YAML, validés et en
lecture seule pendant l'essai. Ne pas modifier les gains pendant l'évaluation
du portage. La licence/identité du mainteneur restent à renseigner par le
propriétaire avant publication du nouveau dépôt.

## Installer dans un nouveau workspace sur le Raspberry

Transférer `burger_cpp_project.zip` dans `/home/ubuntu/`, puis :

```bash
cd "$HOME"
unzip -n burger_cpp_project.zip
source /opt/ros/humble/setup.bash
cd "$HOME/burger_cpp_ws"
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
```

Ne pas copier ce paquet dans l'ancien dépôt. Les dossiers `build`, `install` et
`log` de ce nouveau workspace restent indépendants. Ne pas utiliser un ancien
overlay Python comme substitut au nouveau `install/setup.bash`.

Après compilation réussie :

```bash
source "$HOME/burger_cpp_ws/install/setup.bash"
colcon test --packages-select nonlinear_robust_controller --event-handlers console_direct+
colcon test-result --verbose
```

Les tests ROS utilisent `ROS_DOMAIN_ID=187` et `ROS_LOCALHOST_ONLY=1`, avec un
faux pilote et des mesures synthétiques. Ne pas utiliser ce domaine pour le
robot réel. Ils ne nécessitent ni Gazebo ni déplacement du robot. Une défaillance
de compilation ou de test doit être résolue avant de passer au mouvement.
Le workflow `.github/workflows/humble.yml` permet aussi de vérifier le dépôt
sur une machine CI Humble ; il n'a pas été exécuté par l'agent.

## Vérification désarmée

Fermer les anciens lancements Python/C++ de suivi, téléop/Nav2 et relais manuels.
Conserver le bringup habituel du Burger. RViz est de préférence exécuté sur le PC.
Dans un terminal Raspberry :

```bash
source /opt/ros/humble/setup.bash
source "$HOME/burger_cpp_ws/install/setup.bash"
ros2 launch nonlinear_robust_controller hardware.launch.xml trajectory:=circle
```

Les quatre processus doivent démarrer. Le lancement est **désarmé** par défaut :
le service start refuse le mouvement avec `allow_motion=false`. Le relais publie
zéro ; aucun autre programme ne doit commander la base simultanément.

## Premier essai de mouvement

Après tests réussis, fermer le lancement désarmé puis :

```bash
ros2 launch nonlinear_robust_controller hardware.launch.xml trajectory:=circle allow_motion:=true
```

Dans un second terminal avec le nouvel overlay chargé :

```bash
source /opt/ros/humble/setup.bash
source "$HOME/burger_cpp_ws/install/setup.bash"
ros2 service call /burger_controller/start std_srvs/srv/Trigger '{}'
```

`success=True` signifie demande acceptée, pas encore RUNNING. Le contrôleur
active le relais puis attend sa réponse. Ne pas appeler enable manuellement.
La pose courante devient l'origine, la tangente initiale suit l'orientation
courante. Cercle vers la gauche, rayon 0.4 m, vitesse 0.05 m/s, environ 56.3 s.
Prévoir la place nécessaire et conserver un moyen d'arrêt accessible.

Arrêt opérateur :

```bash
ros2 service call /burger_controller/stop std_srvs/srv/Trigger '{}'
```

Secours logiciel du relais :

```bash
ros2 service call /burger_guard/disable std_srvs/srv/Trigger '{}'
```

Une tentative par lancement. Après FAULT, corriger la cause et relancer tous les
nœuds ; ne pas augmenter les limites pour contourner le défaut. Stop conserve
FAULT/DONE. Après DONE, attendre l'immobilisation et 3 s puis Ctrl+C dans le
terminal du lancement, en gardant le bringup actif pendant l'arrêt.

## Arguments de lancement

| Argument | Valeurs | Défaut |
|---|---|---|
| `trajectory` | `circle`, `eight` | `circle` |
| `disturbance` | `none`, `linear`, `angular`, `both` | `none` |
| `allow_motion` | `true`, `false` | `false` |
| `stamped_cmd_vel` | `true` si le pilote attend TwistStamped | `false` (Twist) |
| `visualization` | lancer le processus RViz | `true` |
| `recording` | enregistrer et surveiller l'enregistreur | `true` |
| `params_file` | chemin absolu vers un YAML | fichier du paquet |

Huit sans perturbation, environ 112.6 s :

```bash
ros2 launch nonlinear_robust_controller hardware.launch.xml trajectory:=eight allow_motion:=true
```

Huit avec les deux perturbations :

```bash
ros2 launch nonlinear_robust_controller hardware.launch.xml trajectory:=eight disturbance:=both allow_motion:=true
```

Sans visualisation : ajouter `visualization:=false`. Le calcul est identique.
Ne pas désactiver l'enregistrement pour un essai destiné à comparer les résultats.
Pour modifier un gain, éditer une copie du YAML, puis utiliser
`params_file:=/home/ubuntu/ma_configuration.yaml`. Les arguments explicites du
lancement ont priorité sur les paramètres correspondants du YAML.

Le protocole de perturbation est le même que Python : amplitudes ±0.003 m/s et
±0.02 rad/s, périodes 8 et 11 s, départ à 5 s, transitions de 3 s et extinction
avant stabilisation. La perturbation ajoutée est réduite si nécessaire pour
respecter l'enveloppe finale ; le nominal hors enveloppe reste un défaut.
L'injection est une perturbation de consigne, pas un couple externe calibré.

## RViz

`Fixed Frame = odom` (ou le repère configuré). Ajouter deux affichages `Path` :
`/reference_path` et `/actual_path`, avec deux couleurs. Les chemins apparaissent
après RUNNING et restent visibles tant que le processus de visualisation est
actif. La référence comporte 181 poses, le chemin mesuré au plus 1000 poses.
Le chemin mesuré est odométrique, pas une vérité terrain indépendante.

## Résultats et comparaison

Le recorder indique `JOURNAL : ...` puis `RESULTAT : ...` à sa fermeture.
Dossier par défaut : `~/burger_cpp_results/circle_NUMERO/` ou `eight_NUMERO/`.
Il contient `telemetry.csv`, `parameters.txt` et `status.txt`. **Ce nouveau
format n'est pas le ZIP Python** ; ne pas utiliser l'ancien cascade_report.
Le programme C++ d'analyse est :

```bash
ros2 run nonlinear_robust_controller burger_report "$HOME/burger_cpp_results/eight_NUMERO"
```

Il affiche erreurs RMS/max/finales, erreurs de vitesse, limitations, amplitudes
RMS injectées, périodes P50/P95/P99/max, durée maximale de calcul, délai maximal
calcul-publication, pertes de messages et état final. `complete=1` indique un
parcours DONE sans perte de séquence détectée et avec un état d’écriture valide,
pas une preuve de précision au sol ou de robustesse. Le rapport compte aussi
les commandes non publiées car trop anciennes. Le délai de publication mesuré
va jusqu’au retour de publish, pas jusqu’à l’application physique par les moteurs.

La référence Python validée sans perturbation avait 4.67 et 4.84 mm RMS
odométriques sur les deux huit. Ces valeurs sont des mesures historiques, pas
une précision garantie pour ce portage. Comparer les résultats C++ au même
parcours, aux mêmes gains, puis évaluer les perturbations. Ne pas attribuer une
amélioration au C++ sans comparer aussi les conditions et les délais.

Pour transmettre le dossier, aucune conversion ni rosbag n'est nécessaire :

```bash
tar -czf "$HOME/resultat_cpp.tar.gz" -C "$HOME/burger_cpp_results" eight_NUMERO
```

## Dépannage

- Start refusé : vérifier mesures fraîches, immobilité, un seul producteur de
  commandes, bringup et type Twist/TwistStamped, recorder prêt, allow_motion.
- FAULT « mesure invalide » : vérifier repères, timestamps, quaternion et IMU.
- FAULT « retard boucle » : conserver le journal ; ne pas augmenter max_gap.
- FAULT « relais » : inspecter les producteurs et la sortie effective cmd_vel.
- Aucune trajectoire RViz : vérifier visualization, Fixed Frame et RUNNING.
- Un ancien contrôleur tourne encore : fermer son lancement avant le nouveau.

Le retour à Python consiste à fermer ce lancement et recharger l'ancien overlay
`~/turtlebot3_ws/install/setup.bash` dans un terminal neuf. Aucun patch de ce
nouveau projet n'est appliqué à l'ancien dépôt.
