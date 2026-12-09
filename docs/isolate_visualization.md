# Isoler les chemins RViz du calcul de commande

Analyse du journal circle_20261209_144548_d61d0e :
- arrêt FAULT pour intervalle de commande de 0.716928 s, après environ 39 s ;
- un artefact odométrique reconnu et corrigé ;
- 771 échantillons RUNNING, période médiane 50.003 ms, percentile 95 51.793 ms ;
- maximum de période avant le défaut 191.245 ms ;
- erreur de position odométrique RMS non pondérée 1.81 mm, maximum 7.16 mm.

Le cercle n'est pas terminé. Ces erreurs ne sont ni une précision au sol ni une
validation complète. Les grandes pauses de traitement des autres messages,
y compris après FAULT, ne permettent pas de départager charge CPU, disque,
DDS/réseau ou blocage d'un callback. La publication des chemins dans le même
exécuteur que le calcul de commande était une source de charge évitable.

Le nouveau processus cascade_paths lit seulement cascade_status. Il ne publie
aucune commande et n'appelle aucun service. Le contrôleur ne construit et ne
sérialise plus de nav_msgs/Path. Il publie la télémétrie de visualisation au plus
à 5 Hz (hors changements d'état), en best-effort, profondeur 1. Le journal de
commande local conserve tous les ticks. Les champs loop_dt_s et
work_before_log_s facilitent l'analyse future, y compris au tick fautif ; le
second exclut le temps d'écriture du journal et de publication de télémétrie.

Le processus séparé construit la référence une fois (181 points), accumule
jusqu'à 1000 poses mesurées à la fréquence de télémétrie et publie les chemins
à 1 Hz uniquement en présence d'abonnés. Il démarre automatiquement dans
paper_hardware.launch.py. Ses topics restent /reference_path et /actual_path.
RViz : Fixed Frame=odom, deux affichages Path sur ces topics. La visualisation
peut perdre des échantillons sans modifier le calcul du contrôleur.

Les délais de sécurité restent 0.2 s pour le contrôleur et 0.3 s pour le relais.
L'isolation ne garantit pas l'absence de surcharge globale du Raspberry : tous
les processus partagent encore CPU, disque et réseau. Si un retard persiste,
le prochain journal aidera à décider de l'investigation système, sans relever
les seuils. Utiliser RViz sur le PC plutôt que sur le Raspberry quand possible.

Application après le patch odométrie/RViz précédent :

```bash
cd "$HOME/turtlebot3_ws/src"
git apply --check "$HOME/turtlebot3_isolate_rviz.patch" &&
git am "$HOME/turtlebot3_isolate_rviz.patch"
source /opt/ros/humble/setup.bash
cd "$HOME/turtlebot3_ws"
colcon build --symlink-install --packages-select trajectory_controller
```

Après compilation réussie, source install/setup.bash puis lancer normalement
paper_hardware.launch.py. Un troisième processus cascade_paths doit apparaître.
Ne pas lancer une seconde instance manuellement. L'option visualization:=false
permet de ne pas lancer ce processus si la visualisation n'est pas souhaitée.
Le service start reste /paper_tracking/start. Le bringup reste séparé.

Pour lire la télémétrie à la demande :

```bash
ros2 topic echo /cascade_status --qos-reliability best_effort --once
```

Validation locale : 39 tests Python passent, Ruff et compilation syntaxique
passent. Les tests ROS ont été adaptés à la visualisation séparée mais sont
ignorés ici faute de rclpy. Aucune exécution physique de ce correctif effectuée.
