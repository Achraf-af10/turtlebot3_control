# Cascade cinématique → dynamique → interface vitesse

Cette version ajoute `paper_hardware.launch.py` sans modifier le lancement
cinématique historique `hardware.launch.py`. Elle conserve le Burger, OpenCR,
les régulateurs internes et l'interface ROS en vitesse. Elle ne commande et ne
mesure aucun couple moteur réel.

## Origine de la loi et adaptations explicites

Référence : G. Zidani et al., *Robust Nonlinear Control of a Mobile Robot*,
JEET 11(4), 1012–1019 (2016), [DOI](https://doi.org/10.5370/JEET.2016.11.4.1012),
section 7.3, « Lyapunov controller associated to a sliding mode control in
dynamic level », équation (26).

Le calcul implémenté reprend la structure de cette loi dynamique : dérivée de
la vitesse cible, retour sur l'erreur de vitesse, terme robuste discontinu
remplacé ici par une saturation continue. Il utilise des coordonnées
**d'accélération nominale**, avec une interface expérimentale supplémentaire.
C'est donc une adaptation matérielle de la structure du papier, et non une
reproduction de sa boucle de couple ni de sa preuve de stabilité.

La notation imprimée de (26) comporte une incohérence d'indice des couples et
celle des vitesses n'est pas uniforme. Nous écrivons les deux canaux sous forme
vectorielle, avec une seule convention d'erreur, plutôt que de recopier cette
ambiguïté. La surface annoncée en (15) et le terme de commutation final en (26)
ne sont pas interchangeables : ce code régularise le terme en **erreur de
vitesse** de la loi finale. Il ne prétend pas implémenter une autre surface
`k*erreur + dérivée(erreur)` avec une preuve héritée du texte.

## 1. Erreurs de pose et correcteur cinématique

On contrôle le milieu de l'essieu, représenté ici par `base_footprint`. Le
roulement sans glissement et le sol plan sont des hypothèses du modèle.
Pour la pose mesurée et la référence :

$$
\begin{aligned}
e_1&=\cos\theta(x_r-x)+\sin\theta(y_r-y),\\
e_2&=-\sin\theta(x_r-x)+\cos\theta(y_r-y),\\
e_3&=\operatorname{atan2}(\sin(\theta_r-\theta),\cos(\theta_r-\theta)).
\end{aligned}
$$

Les sorties cinématiques nominales sont

$$
v_c=v_r\cos e_3+k_1e_1,\qquad
\omega_c=\omega_r+k_2v_re_2+k_3\sin e_3.
$$

Les gains initiaux sont `k1=0.5`, `k2=8`, `k3=1`. Les consignes sont ensuite
bornées au domaine identifié : $0\leq v_c\leq0.09$ m/s et
$|\omega_c|\leq0.45$ rad/s. **La marche arrière n'a pas été identifiée** ; le
nouveau lancement la supprime explicitement et journalise cette limitation.
La garantie cinématique idéale ne s'applique pas telle quelle à cette projection.

Pour éviter de dériver numériquement une consigne bruitée, on calcule :

$$
\begin{aligned}
\dot e_1&=-v+\omega e_2+v_r\cos e_3,\\
\dot e_2&=-\omega e_1+v_r\sin e_3,\\
\dot e_3&=\omega_r-\omega,\\
\dot v_c&=a_r\cos e_3-v_r\sin e_3\dot e_3+k_1\dot e_1,\\
\dot\omega_c&=\alpha_r+k_2(a_re_2+v_r\dot e_2)
                 +k_3\cos e_3\dot e_3.
\end{aligned}
$$

Ces identités sont exactes pour le modèle continu et des mesures instantanées
exactes. Leur évaluation avec des mesures filtrées et échantillonnées reste
approchée. À l'extérieur des bornes de consigne, la dérivée de la consigne
projetée vaut zéro ; à la frontière, on utilise la dérivée unilatérale.
Les accélérations de référence $a_r,\alpha_r$ sont analytiques.

## 2. Contrôleur dynamique régularisé

Notons $\nu=(v,\omega)^T$, $\nu_c=(v_c,\omega_c)^T$ et
$\varepsilon=\nu-\nu_c$. Les vitesses utilisées ici sont filtrées : `odom`
pour $v$ (constante 0.10 s), gyroscope IMU pour $\omega$ (0.06 s). L'axe Z de
`imu_link` doit être aligné avec celui du robot ; changer seulement le nom du
repère ne transforme pas les mesures.

La sortie dynamique est une accélération corporelle désirée :

$$
\boxed{a^*=\dot\nu_c-\Lambda\varepsilon
               -P\,\operatorname{sat}(\varepsilon/\phi)}.
$$

La saturation s'applique composante par composante :
$\operatorname{sat}(s)=\max(-1,\min(1,s))$.
Les valeurs initiales, **choisies pour une mise au point lente et non validées
comme gains robustes sur le robot**, sont :

| Canal | $\lambda$ (s⁻¹) | $\rho$ (accélération) | $\phi$ (vitesse) |
|---|---:|---:|---:|
| Translation | 1.0 | 0.006 m/s² | 0.015 m/s |
| Rotation | 1.5 | 0.025 rad/s² | 0.060 rad/s |

Le signe est fixé par $\varepsilon=\nu-\nu_c$ : si la vitesse est trop grande,
les deux retours réduisent l'accélération. La saturation remplace `sign` pour
éviter une commutation idéale sur des mesures bruitées et quantifiées.

**Identité du modèle idéal uniquement.** Si l'on pouvait imposer exactement
$\dot\nu=a^*$, sans filtre, retard ni limitation, alors

$$
\frac{d}{dt}\frac12\varepsilon^T\varepsilon
=-\sum_i\lambda_i\varepsilon_i^2
 -\sum_i\rho_i\varepsilon_i\operatorname{sat}(\varepsilon_i/\phi_i)\leq0.
$$

Avec une perturbation d'accélération $d$, on ajoute $\varepsilon^Td$.
Une garantie robuste exigerait une borne justifiée sur $d$ et des conditions sur
les gains. Dans la couche de saturation, une perturbation persistante peut
laisser une erreur résiduelle. Nous ne possédons pas de borne expérimentale
suffisante pour annoncer la stabilité robuste de toute la cascade. Les
limitations, délais, filtres et couplages exigent une analyse supplémentaire.

## 3. Rapport avec les couples

Dans le modèle mécanique simplifié, pour rayon de roue $r$, masse $m$, inertie
de lacet $I_z$ et séparation **complète** des roues $b$ :

$$
\begin{bmatrix}\dot v\\\dot\omega\end{bmatrix}
=\underbrace{\begin{bmatrix}1/(mr)&1/(mr)\\b/(2I_zr)&-b/(2I_zr)\end{bmatrix}}_{E_{nom}}
\begin{bmatrix}\tau_R\\\tau_L\end{bmatrix}.
$$

Une commande nominale de couple s'écrirait $\tau^*=E_{nom}^{-1}a^*$, soit

$$
\tau_R^*=\frac{mr}{2}a_v^*+\frac{I_zr}{b}a_\omega^*,\qquad
\tau_L^*=\frac{mr}{2}a_v^*-\frac{I_zr}{b}a_\omega^*.
$$

Le helper `nominal_wheel_torques` exige des paramètres mécaniques explicites.
Il n'est pas appelé pour commander le robot. Aucune masse ou inertie du papier
n'est attribuée artificiellement au Burger. Dans cette carte nominale,
$E_{nom}\tau^*=a^*$ : l'interface peut recevoir directement $a^*$ sans un aller-retour
numérique inutile par des couples non mesurés. Cela **ne prouve pas** que les
couples physiques réalisés valent $\tau^*$ ; frottements et inerties des roues
sont notamment absents de cette carte simplifiée.

## 4. Interface issue des essais

Les paramètres portés depuis l'interface testée sont inchangés :

| Canal | Gain $K$ | Constante $T$ (s) | Retard identifié (s) |
|---|---:|---:|---:|
| Translation | 0.9778083451 | 0.0670879121 | 0.0747534271 |
| Rotation | 0.97181 | 0.05108 | 0.10750 |

Le modèle fermé de vitesse est $T\dot\nu+\nu=K u(t-d)$. On intègre
l'accélération demandée dans une référence interne $z$ et on compense le
premier ordre :

$$
\dot z=a_{eff},\qquad u=\frac{z+T a_{eff}}{K}.
$$

**$z$ n'est pas la vitesse mesurée** : remplacer $z$ par celle-ci peut empêcher
le départ avec la quantification du pilote. En discret, on borne d'abord
l'accélération et $z_{k+1}=z_k+\Delta t\,a$, puis on recalcule
$a_{eff}=(z_{k+1}-z_k)/\Delta t$ avant la compensation. La commande finale est
bornée en amplitude et en pente. L'intégrateur ne dépasse jamais son domaine.
Les commandes sont arrondies à 12 décimales pour ne pas transformer, par simple
erreur flottante, `0.03` en `0.029999…` avant la quantification du pilote.

| Limite | Translation | Rotation |
|---|---:|---:|
| Référence intégrée $z$ | [0, 0.09] m/s | ±0.45 rad/s |
| Accélération intégrée | ±0.05 m/s² | ±0.30 rad/s² |
| Commande interface | ±0.12 m/s | ±0.55 rad/s |
| Pente commande | ±0.10 m/s² | ±0.60 rad/s² |

Le domaine combiné du calcul donne une commande plus faible que les bornes
isolées de cette table ; une vérification finale impose aussi l'enveloppe du
relais : 0.10 m/s, 0.8 rad/s et 0.15 m/s tangentielle par roue (entraxe 0.160 m).

Sans retard, sans limitation et pour un modèle exact, l'interface continue
satisfait $T\,d(\nu-z)/dt=-(\nu-z)$. **Le retard identifié n'est pas annulé**.
Cette identité n'est donc pas une preuve d'équivalence à une source de couple,
ni une preuve de stabilité du système réel échantillonné.

Les essais A/B antérieurs étayent l'utilité de l'interface seule : RMSE de vitesse
lissée réduite d'environ 30.6 % en translation et 21.2 % en rotation. La RMSE
brute en translation avait toutefois augmenté d'environ 10.1 %. Ce sont des
comparaisons particulières, pas une validation du suivi combiné cercle/huit.

## 5. Exécution et portée des journaux

Le nœud `paper_tracking` exécute la cascade à 20 Hz. Le processus séparé
`command_guard` relaie les consignes fraîches à 50 Hz. La commande finale reste
un `Twist` sur cette installation, avec variante `TwistStamped` configurable.
Le nouveau lancement démarre un seul contrôleur et un seul relais ; un appel
`/paper_tracking/start` demande l'activation du relais puis ancre la trajectoire
sur la pose courante après son accord. Il n'y a pas de départ automatique.

Les références cercle/huit démarrent et s'arrêtent avec une vitesse progressive,
font un tour, puis accordent 3 s de stabilisation. Au repos final $v_r=0$, le
correcteur cinématique ne garantit pas la disparition d'une erreur latérale
résiduelle. `DONE` signifie fin du parcours temporel, pas convergence parfaite.

La perte de mesures, un horodatage invalide, plusieurs producteurs de commande,
une boucle trop lente, un dépassement du domaine ou une sortie du relais
incohérente provoquent un arrêt verrouillé. La présence d'un abonné externe de
bon type sur `cmd_vel` est requise ; elle ne prouve pas son identité matérielle.
L'arrêt logiciel n'est ni un arrêt mécanique instantané ni une protection en
cas de panne simultanée du calculateur/pilote.

Le journal contient les poses/références, erreurs, vitesses brutes et filtrées,
consignes cinématiques avant/après projection, dérivées, termes dynamiques,
accélérations demandées/effectives, référence intégrée, commande interface,
sortie réelle du relais et limitations. `cascade_report` calcule RMSE/max/final,
erreurs de vitesse internes et fréquence des limitations. Les erreurs de pose
restent **relatives à l'odométrie**, pas à une mesure extérieure du sol. Le
gyroscope améliore l'observation du lacet ; il ne rend pas la position absolue
observable et ne corrige pas à lui seul un glissement latéral.

Les diagnostics `Ldot_*` sont des évaluations de modèle, pas des preuves issues
des mesures. Ne pas conclure à une amélioration du contrôleur complet à partir
des seuls essais d'interface. Comparer des parcours identiques et utiliser une
mesure extérieure pour quantifier une dérive réelle.

## 6. Vérifications disponibles

- Tests des dérivées analytiques, des signes dynamiques et de l'identité idéale.
- Tests des limites, du filtre temporel et de la remise à zéro de l'intégrateur.
- Régression du cercle/huit sur un modèle échantillonné avec retards,
  quantification, bruit et écart paramétrique. Ce calcul hors ROS est un contrôle
  logiciel, pas un essai du robot et pas une preuve de robustesse.
- Tests de transport ROS en namespace isolé : départ explicite, arrêt, perte
  IMU, relais désactivé, absence d'abonné externe, types Twist/TwistStamped.

Consulter [le guide de déploiement](deploy_dynamic.md). Les tests ROS requièrent
ROS Humble ; ils sont ignorés lorsque `rclpy` n'est pas installé. Aucun résultat
ROS ou matériel ne doit être déduit d'un test Python seulement.
