# Installer et lancer la cascade sur le Raspberry

Le patch est construit sur `0290c01`, branche `fix/burger-hardware-tracking`.
Il ajoute la cascade et conserve le lancement historique. Ne pas appliquer ce
patch à un dossier de scripts isolé : il vise le dépôt `turtlebot3_control`.

## Appliquer le patch

Copier `turtlebot3_dynamic_cascade.patch` du PC vers le Raspberry, par exemple
avec `scp` depuis le PC (remplacer l'adresse et le chemin du fichier) :

```bash
scp /chemin/du/turtlebot3_dynamic_cascade.patch ubuntu@ADRESSE_DU_RASPBERRY:~/
```

Sur le Raspberry, se placer à la **racine réelle du dépôt Git**. Ce n'est pas
nécessairement la racine `~/turtlebot3_ws`. Si nécessaire, trouver le paquet :

```bash
find "$HOME/turtlebot3_ws" -name package.xml -path '*trajectory_controller*'
```

Depuis le dépôt, vérifier avant d'appliquer :

```bash
git status --short
git log -1 --oneline
git apply --check "$HOME/turtlebot3_dynamic_cascade.patch"
```

Le premier doit être vide ; le patch vise le commit `0290c01`. Si des modifications
locales existent ou si la vérification échoue, conserver la sortie et résoudre
le décalage plutôt que de forcer ou réinitialiser les fichiers.

```bash
git switch -c feat/burger-dynamic-cascade &&
git am "$HOME/turtlebot3_dynamic_cascade.patch"
```

Si Git demande une identité d'auteur, configurer `user.name` et `user.email`
avec vos valeurs puis reprendre. `git am --abort` annule une application en
conflit ; ne pas l'utiliser après une application réussie.

## Compiler dans le workspace utilisé sur le Raspberry

Le dépôt doit déjà être accessible à `colcon` dans ce workspace, comme lors du
lancement du relais existant. Ne pas en créer une deuxième copie du paquet.

```bash
source /opt/ros/humble/setup.bash
cd "$HOME/turtlebot3_ws"
colcon list | grep trajectory_controller
colcon build --symlink-install --packages-select trajectory_controller
source install/setup.bash
ros2 pkg executables trajectory_controller
```

La liste finale doit contenir `paper_tracking`, `cascade_report`, `cascade_check`
et `command_guard`. Si `colcon list` ne trouve pas le paquet, compiler dans le
workspace contenant réellement le dépôt avant de poursuivre.

## Premier cercle lent

Garder le bringup habituel du Burger dans son terminal. **Arrêter les anciens
scripts `run_interface.py`, les contrôleurs précédents, téléop/Nav2 et le relais
lancé manuellement** : le nouveau lancement fournit son propre `command_guard`.
Ne pas fermer le bringup avec eux.

Le robot doit être immobile sur un sol dégagé. Le cercle par défaut mesure
0.40 m de rayon, avec vitesse de croisière 0.05 m/s. Il part de la pose courante,
tangent à l'orientation courante, et tourne vers la gauche. Prévoir l'espace
pour ce cercle et les écarts éventuels ; garder un moyen d'arrêt accessible.

Dans un terminal du Raspberry :

```bash
source /opt/ros/humble/setup.bash
source "$HOME/turtlebot3_ws/install/setup.bash"
ros2 launch trajectory_controller paper_hardware.launch.py trajectory:=circle stamped_cmd_vel:=false
```

Cette configuration correspond au topic `geometry_msgs/msg/Twist` constaté sur
votre robot. Si le pilote attend réellement `TwistStamped`, utiliser
`stamped_cmd_vel:=true` ; ne pas modifier le type au hasard.

Dans un autre terminal du Raspberry :

```bash
source /opt/ros/humble/setup.bash
source "$HOME/turtlebot3_ws/install/setup.bash"
ros2 service call /paper_tracking/start std_srvs/srv/Trigger '{}'
```

**Ne pas appeler séparément `/command_guard/enable`** : le contrôleur le fait et
attend sa réponse. `success=True` signifie demande acceptée ; le terminal du
contrôleur doit ensuite afficher `RUNNING`. L'essai dure environ **56.3 s**, avec
départ et arrêt progressifs, puis affiche `DONE`. Une seule tentative par
lancement. En cas de `FAULT`, lire la cause ; ne pas augmenter les limites pour
la masquer.

Arrêt anticipé :

```bash
ros2 service call /paper_tracking/stop std_srvs/srv/Trigger '{}'
```

Pour modifier les paramètres, utiliser une copie de
`src/trajectory_controller/config/burger_dynamic.yaml`, puis relancer avec
`params_file:=/chemin/absolu/burger_dynamic.yaml`. Les paramètres sont en lecture
seule pendant l'essai. Le huit existe avec `trajectory:=eight`, mais commencer
par examiner le cercle avant de changer de parcours.

## Obtenir le bilan, sans rosbag

Après `DONE`, attendre au moins 3 s et l'immobilisation, puis **Ctrl+C dans le
terminal du nouveau lancement**. La fermeture crée automatiquement :

```text
~/turtlebot3_results/circle_DATE_IDENTIFIANT.zip
```

Ce ZIP contient configuration et journal CSV. Conserver le bringup actif le
temps de l'arrêt. En cas d'arrêt brutal du processus, le dossier CSV peut
subsister sans ZIP complet.

Afficher le bilan :

```bash
ros2 run trajectory_controller cascade_report --latest
```

Transmettre ce petit bilan, ou le ZIP si l'analyse temporelle est nécessaire.
Les critères à examiner sont l'état final, les erreurs de position/cap
RMS/max/finales, les erreurs de vitesse internes, les limitations et les périodes
de calcul. `trial_complete=true` signifie essai terminé et journal disponible,
**pas une validation de précision ou de robustesse**. L'odométrie ne suffit pas
à quantifier une dérive réelle par rapport au sol.

## Tests logiciels sans mouvement du robot

Depuis le dépôt, après installation des dépendances de test :

```bash
python3 -m pytest -q -m 'not ros and not linter'
```

Les tests ROS utilisent seulement des mesures synthétiques, dans un domaine
séparé. Sur une machine de développement avec ROS et le paquet compilé :

```bash
ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1 python3 -m pytest -q -m ros
```

Le contrôle numérique peut aussi être lancé, sans ROS de commande ni mouvement :

```bash
ros2 run trajectory_controller cascade_check --trajectory circle
ros2 run trajectory_controller cascade_check --trajectory eight
```

Ces vérifications ne remplacent pas la validation sur votre Burger.
