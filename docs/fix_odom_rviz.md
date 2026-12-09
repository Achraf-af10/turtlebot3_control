# Correctif odométrie et affichage RViz

Ce patch s'applique après la cascade dynamique (commit e616fb4 ou commit issu
de son application par git am). Il ne modifie pas burger.yaml.

La vitesse odométrique aberrante n'est remplacée que si :
- le pas entre mesures vaut 15 à 100 ms ;
- l'écart entre vitesse brute intégrée et variation de cap ramenée dans
  [-pi, pi] vaut un tour à 0.002 rad près ;
- la vitesse issue du cap et celle du gyroscope restent dans la limite 0.7 rad/s ;
- elles diffèrent au plus de 0.20 rad/s et leurs timestamps de 75 ms.

Sinon la mesure brute reste soumise à l'arrêt existant. Les seuils de cohérence
sont des choix de conception conservateurs, pas une identification supplémentaire.
La limite de vitesse n'est pas relevée. Les valeurs brutes restent dans events.csv
et chaque remplacement est enregistré comme odom_wrap_repair. Le retour dynamique
continue d'utiliser l'IMU. Ce contournement local ne corrige ni le pilote en amont,
ni un éventuel défaut de position calculée par ce pilote. Une correction de la
source d'odométrie nécessitera l'examen de sa version installée.

L'appel stop en état FAULT ou DONE envoie zéro et désactive toujours le relais,
mais conserve le résultat et sa raison.

Le contrôleur publie maintenant /reference_path et /actual_path (nav_msgs/Path),
à 5 Hz, en odom, avec QoS transient-local. La référence complète est créée au
start, ancrée à la pose de départ. Le chemin mesuré s'accumule pendant RUNNING,
avec au plus 2000 poses ; il reste affiché après arrêt tant que le nœud tourne.
C'est un chemin odométrique, pas une mesure indépendante du sol.

Dans RViz2 : Global Options / Fixed Frame = odom ; Add / Path, topic
/reference_path ; ajouter un second Path, topic /actual_path. Choisir deux
couleurs distinctes. Les topics apparaissent au lancement ; les poses apparaissent
après start. Ne pas lancer l'ancien tracking_node pour obtenir ces topics.

Application sur le Raspberry après transfert du patch dans son dossier personnel :

```bash
cd "$HOME/turtlebot3_ws/src"
git apply --check "$HOME/turtlebot3_fix_odom_rviz.patch" &&
git am "$HOME/turtlebot3_fix_odom_rviz.patch"
source /opt/ros/humble/setup.bash
cd "$HOME/turtlebot3_ws"
colcon build --symlink-install --packages-select trajectory_controller
```

Après compilation réussie, dans chaque terminal utilisé :

```bash
source /opt/ros/humble/setup.bash
source "$HOME/turtlebot3_ws/install/setup.bash"
```

Garder le bringup, fermer l'ancien lancement de suivi, puis lancer :

```bash
ros2 launch trajectory_controller paper_hardware.launch.py trajectory:=circle
```

Puis dans un autre terminal :

```bash
ros2 service call /paper_tracking/start std_srvs/srv/Trigger '{}'
```

Validation locale : 39 tests Python réussis, contrôle Ruff réussi. Relecture
chronologique du journal réel fourni : reconnaissance du pic à 19.5845 s,
remplacement de -125.092911 par +0.127191 rad/s. Les tests de données incohérentes,
IMU absente/ancienne, vraie survitesse et signe opposé passent. Tests ROS étendus
pour chemins et conservation de FAULT, mais non exécutés ici (ROS absent).
Pas de nouvel essai physique réalisé par l'agent.
