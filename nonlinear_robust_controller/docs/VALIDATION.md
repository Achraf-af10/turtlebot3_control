# Validation réalisée et restante

## Effectuée dans l'environnement de préparation

- Compilation du cœur et du programme de rapport avec g++, C++17, -Wall -Wextra
  -Wpedantic -Werror.
- 11 265 pas provenant des cinq journaux Python du 9 décembre 2026 : erreurs,
  cibles, dérivées, erreurs de vitesse, accélérations demandées/effectives,
  intégrateur, commandes avant/après perturbation. Aucun écart numérique observé
  lors du test local (seuil de régression 1e-8).
- Références de trajectoire comparées aux mêmes instants et origines.
- Cas de correction du saut d'angle, rejet de vraie survitesse, filtre et
  timestamp dupliqué, fin de parcours, 100 000 transferts concurrents SPSC.

La fixture python_golden.csv contient les valeurs nécessaires extraites des
journaux, pas les ZIP complets. Ordre : identifiant essai, mode, temps, dt,
origine[3], pose[3], mesure filtrée[2], référence[7], erreur[3], cible[2],
dérivée[2], erreur vitesse[2], accélération[2], accélération effective[2],
intégrateur[2], commande nominale[2], commande totale[2]. Aucun paramètre n'a
été ajusté pour réduire l'écart de comparaison.

Ces tests ne simulent pas la totalité du comportement du processus ROS et ne
prouvent pas la stabilité sur le robot. Le coeur reproduit les calculs pour les
entrées enregistrées ; la qualité future des mesures reste une hypothèse.

- AddressSanitizer et UndefinedBehaviorSanitizer : tests du cœur réussis avec
  détection des fuites désactivée, car LeakSanitizer ne fonctionne pas dans cet
  environnement instrumenté. Aucune conclusion sur les fuites n'est tirée.
- Rapport CSV testé sur données synthétiques : pondération temporelle correcte,
  trous de séquence détectés, écriture défaillante et valeurs NaN refusées pour
  la qualification d'un résultat complet.
- XML de lancement et manifeste syntaxiquement bien formés ; cela ne remplace
  pas leur validation par ROS Humble.

## À exécuter sous ROS Humble

Compilation des quatre nœuds, validation des paramètres YAML, tests de transport
Twist et TwistStamped fournis : départ désarmé, départ par service, perte IMU,
arrêt verrouillé, absence de reprise et conservation du défaut après stop.
Ces tests utilisent un faux pilote, un domaine DDS isolé et aucune simulation
physique. Le workflow CI est fourni mais n'a pas été lancé ici.

Avant comparaison de performance physique, vérifier aussi les défauts de liaison,
le comportement firmware après perte du relais et le fonctionnement du moyen
d'arrêt matériel. Le programme ne fournit pas de protection anticollision.

Les seuils d'arrêt ne doivent pas être relevés pour masquer une régression.
Conserver les journaux des essais interrompus. Comparer les distributions des
délais avec et sans RViz ; l'objectif n'est pas seulement une durée de calcul
moyenne faible, mais aussi l'absence de commandes anciennes transmises comme
fraîches et la détection explicite des pertes.
