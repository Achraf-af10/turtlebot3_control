# Essais reproductibles de rejet de perturbations de commande

Le protocole est désactivé par défaut (`disturbance:=none`). Il ajoute une
perturbation à la sortie de l'interface, avant les vérifications d'enveloppe
et le relais indépendant. Aucun autre producteur de cmd_vel n'est créé. Les
gains, références, filtres et seuils d'arrêt restent inchangés.

Modes : `none`, `linear`, `angular`, `both`.
Amplitudes initiales fixes : 0.003 m/s et 0.02 rad/s.
Périodes : 8 s et 11 s. La phase commence à t=5 s après RUNNING.
L'enveloppe utilise une transition cubique de 3 s au début et à la fin :
aucune perturbation pendant les cinq premières secondes ni pendant les trois
secondes de stabilisation après la trajectoire. Les phases et amplitudes sont
identiques à chaque lancement. Ces valeurs sont un protocole initial choisi,
pas des amplitudes de couple identifiées.

Seule la perturbation ajoutée est réduite si la somme dépasse l'enveloppe du
relais (0.10 m/s, 0.8 rad/s, 0.15 m/s par roue tangentiellement). L'ajout ne
fait pas passer une consigne linéaire non négative en marche arrière. Une
commande nominale déjà hors enveloppe reste un défaut, elle n'est pas masquée.
La variation ajoutée est progressive ; le limiteur de pente de l'interface
agit avant cet ajout. Un arrêt opérateur/défaut publie zéro immédiatement,
sans passer par l'injection. L'injection n'a lieu qu'en état RUNNING.

Le journal enregistre :
- command_before_disturbance, disturbance_requested, disturbance_applied ;
- disturbance_envelope, disturbance_scale, disturbance_limited ;
- command : commande totale effectivement publiée vers le relais ;
- disturbance_quantized_estimate : différence des commandes après la
  quantification supposée int(100*u)/100, modèle du pilote utilisé auparavant.

La différence quantifiée est une estimation, pas une mesure de couple ni de
vitesse physique. Une sinusoïde plus petite que le pas de quantification peut
être partiellement effacée ou ne provoquer des changements qu'aux seuils. Il
faut tenir compte de cette estimation et du journal brut, pas seulement de
l'amplitude demandée. La fraction de limitations historique reste celle du
contrôleur/interface ; les limitations d'injection sont rapportées séparément.

Installation du patch après turtlebot3_isolate_rviz.patch :

```bash
cd "$HOME/turtlebot3_ws/src"
git apply --check "$HOME/turtlebot3_disturbances.patch" &&
git am "$HOME/turtlebot3_disturbances.patch"
source /opt/ros/humble/setup.bash
cd "$HOME/turtlebot3_ws"
colcon build --symlink-install --packages-select trajectory_controller
```

Après compilation, charger install/setup.bash dans les terminaux concernés.
Garder le bringup, fermer le lancement de suivi précédent, puis lancer un essai :

```bash
ros2 launch trajectory_controller paper_hardware.launch.py trajectory:=eight disturbance:=linear
```

Lancer ensuite le service habituel /paper_tracking/start. Après DONE, attendre
l'immobilisation, fermer le lancement par Ctrl+C et lire le rapport :

```bash
ros2 run trajectory_controller cascade_report --latest --baseline "$HOME/turtlebot3_results/eight_20261209_151623_dfc9c5.zip"
```

Le rapport ajoute amplitudes RMS/max effectivement ajoutées, fraction de
limitations d'injection et fraction estimée des commandes modifiées après
quantification. Ces statistiques couvrent tous les ticks RUNNING, y compris
les périodes sans injection. La comparaison donne baseline/current/ratio
pour chaque erreur. Ratio >1 signifie une erreur plus grande, <1 plus petite ;
une petite différence sur un seul essai ne démontre pas une amélioration.

Le programme refuse une comparaison si les essais sont incomplets, si la base
est perturbée, ou si les configurations/modèles diffèrent (hors mode de
perturbation, dossier de sortie et durée maximale de surveillance).
Les conditions physiques, batterie, sol et charge ne sont pas vérifiables
automatiquement : les conserver et les noter. Commencer par linear, puis
angular, puis both ; garder les mêmes gains, même trajectoire et répéter les
conditions pour évaluer la dispersion. Ne pas augmenter les limites pour
faire terminer un essai qui échoue.

L'évaluation porte sur le rejet de perturbations de commande, pas sur un couple
extérieur calibré. L'odométrie reste la référence de mesure de position. Une
validation de précision réelle nécessite une mesure indépendante du sol. Une
comparaison avec/sans terme robuste serait une expérience différente ; le
présent protocole ne démontre pas à lui seul la contribution de ce terme.

Validation locale : 44 tests Python réussis, Ruff et syntaxe Python vérifiés.
Tests des modes, transitions, limites, commandes inchangées en mode none,
comparaison de rapports, et régression de la cascade perturbée sur le modèle
retardé/quantifié. ROS et robot réel non exécutés ici.
