# Nonlinear Robust Controller — TurtleBot3 Burger

**Suivi de trajectoire par commande cinématique de Lyapunov et commande dynamique régularisée, avec interface de vitesse identifiée.**

Projet expérimental en **C++17 / ROS 2 Humble**, exécuté sur un TurtleBot3 Burger réel. Le package se nomme `nonlinear_robust_controller`. Les exécutables et services conservent le préfixe `burger_`.

Le robot suit un cercle ou un huit, avec départ et arrêt progressifs. Le programme permet d'injecter des perturbations de consigne, de visualiser les trajectoires et d'enregistrer les erreurs ainsi que les temps de calcul.

> **Périmètre scientifique.** La commande s'inspire de Zidani et al. [1], notamment de l'association Lyapunov / mode glissant au niveau dynamique. Sur ce robot, l'action accessible est une consigne de vitesse. La boucle dynamique produit une accélération désirée, transformée en consigne de vitesse par un modèle identifié. Les couples moteurs ne sont ni imposés directement ni mesurés. Les preuves idéales ci-dessous ne constituent pas une preuve de stabilité globale de l'implémentation réelle.

## Sommaire

1. [Objectifs et référence scientifique](#1-objectifs-et-référence-scientifique)
2. [Notations et modèle cinématique](#2-notations-et-modèle-cinématique)
3. [Schéma de la boucle](#3-schéma-de-la-boucle)
4. [Erreurs et commande cinématique](#4-erreurs-et-commande-cinématique)
5. [Analyse de Lyapunov et convergence](#5-analyse-de-lyapunov-et-convergence)
6. [Commande dynamique régularisée](#6-commande-dynamique-régularisée)
7. [Identification et interface de vitesse](#7-identification-et-interface-de-vitesse)
8. [Trajectoires de référence](#8-trajectoires-de-référence)
9. [Perturbations et robustesse](#9-perturbations-et-robustesse)
10. [Architecture et mesures](#10-architecture-et-mesures)
11. [Configuration](#11-configuration)
12. [Compilation et lancement](#12-compilation-et-lancement)
13. [Visualisation et analyse](#13-visualisation-et-analyse)
14. [Résultats expérimentaux](#14-résultats-expérimentaux)
15. [Limites et validation à compléter](#15-limites-et-validation-à-compléter)
16. [Références](#16-références)

## 1. Objectifs et référence scientifique

L'objectif est de suivre une **trajectoire paramétrée dans le temps**, pas uniquement de rejoindre une courbe géométrique. Une position correcte atteinte avec retard constitue donc une erreur de suivi.

L'article de référence [1] présente une cascade cinématique/dynamique, avec une commande dynamique utilisant Lyapunov et le mode glissant. Il considère une action en couple et présente des résultats de simulation. Le présent projet utilise sa structure comme point de départ, avec les adaptations suivantes :

| Élément | Choix du projet |
|---|---|
| Erreur de pose | Exprimée dans le repère du robot |
| Boucle externe | Produit des vitesses cibles à partir des erreurs de pose |
| Boucle interne | Produit des accélérations désirées à partir des erreurs de vitesse |
| Terme robuste | Saturation continue avec couche limite |
| Action sur le robot | Consignes de vitesse transmises au pilote existant |
| Modèle d'actionnement | Deux modèles empiriques du premier ordre avec retard |
| Validation | Suivi odométrique, gyroscope, intégrité des journaux et chronométrage |

Les équations et démonstrations de ce README sont formulées dans les conventions du code. Leur numérotation n'est pas celle de l'article. Aucun résultat de convergence du papier n'est transposé automatiquement au Burger.

## 2. Notations et modèle cinématique

### 2.1 Repères et grandeurs

On considère un sol plan et le point $P$ situé au milieu de l'essieu moteur. Les roues roulent sans glissement latéral dans le modèle idéal.

| Symbole | Définition | Unité |
|---|---|---|
| $q=(x,y,\theta)^\mathsf T$ | Pose de $P$ dans le repère fixe | m, m, rad |
| $q_r=(x_r,y_r,\theta_r)^\mathsf T$ | Pose de référence | m, m, rad |
| $\nu=(v,\omega)^\mathsf T$ | Vitesses longitudinale et angulaire | m/s, rad/s |
| $\nu_r=(v_r,\omega_r)^\mathsf T$ | Vitesses de référence | m/s, rad/s |
| $\nu_c$ | Vitesses demandées par la boucle cinématique | m/s, rad/s |
| $\varepsilon=\nu-\nu_c$ | Erreur dynamique idéale | m/s, rad/s |
| $a^*$ | Accélérations demandées par la boucle dynamique | m/s², rad/s² |
| $z$ | État intégré de l'interface | m/s, rad/s |
| $u=(u_v,u_\omega)^\mathsf T$ | Consignes envoyées à la chaîne de vitesse | m/s, rad/s |

En fonctionnement, la pose provient de l'odométrie ; le retour de vitesse est constitué de la vitesse longitudinale odométrique filtrée et du gyroscope filtré. Ces estimations ne sont pas une mesure indépendante du déplacement au sol.

### 2.2 Contrainte non holonomique

Dans une base fixe orthonormée, les directions avant et gauche du robot sont :

$$
\mathbf u=\begin{bmatrix}\cos\theta\\\sin\theta\end{bmatrix},
\qquad
\mathbf n=\begin{bmatrix}-\sin\theta\\\cos\theta\end{bmatrix}.
$$

**Hypothèse physique :** la vitesse relative au sol du point matériel de chaque roue en contact est nulle à l'instant de contact. Ce n'est pas l'affirmation qu'un même point matériel reste immobile à tout instant.

Pour une roue, la vitesse de contact est la somme de la vitesse de $P$ et des contributions dues à la rotation du châssis et de la roue. Dans la géométrie d'un essieu différentiel, ces contributions sont longitudinales. Il existe donc un scalaire $c$ tel que :

$$
\mathbf v_Q=\mathbf v_P+c\mathbf u=\mathbf 0.
$$

Le produit scalaire avec $\mathbf n$ est une opération linéaire valide sur cette égalité. Puisque $\mathbf n^\mathsf T\mathbf u=0$, il donne :

$$
\boxed{-\dot x\sin\theta+\dot y\cos\theta=0.}
$$

Cette égalité exprime l'absence de vitesse latérale de $P$. C'est une **conséquence** du non-glissement ; elle ne décrit pas à elle seule toutes les conditions de roulement longitudinal.

En définissant $v=\mathbf u^\mathsf T\mathbf v_P$ et $\omega=\dot\theta$, on obtient :

$$
\boxed{\dot x=v\cos\theta,\qquad \dot y=v\sin\theta,\qquad\dot\theta=\omega.}
$$

Le caractère non holonomique signifie ici que la contrainte porte sur les vitesses et ne se réduit pas à une contrainte de position $F(x,y,\theta)=0$. Par exemple, les directions admissibles $g_1=(\cos\theta,\sin\theta,0)$ et $g_2=(0,0,1)$ ont un crochet $[g_1,g_2]=(\sin\theta,-\cos\theta,0)$ hors de leur espace engendré : la distribution n'est pas intégrable. Le robot peut atteindre une position latéralement décalée par une manœuvre, sans pouvoir effectuer une translation latérale instantanée.

## 3. Schéma de la boucle

```mermaid
flowchart TD
  R["Référence : pose, vitesses, accélérations"] --> K["Erreur de pose et loi cinématique"]
  K -->|"Cible et dérivée"| D["Loi dynamique régularisée"]
  D -->|"Accélération désirée"| I["Interface identifiée et limites"]
  I --> S["Addition des perturbations de consigne"]
  X["Sinusoïdes connues"] --> S
  S --> G["Relais de contrôle des commandes"]
  G --> B["Pilote, régulateurs moteurs et robot"]
  B --> M["Odométrie et IMU"]
  M -->|"Pose"| K
  M --> F["Filtres des vitesses"]
  F -->|"Vitesses mesurées"| D
  F -->|"Dérivée analytique de la cible"| K
```

La référence définit le mouvement souhaité. La boucle cinématique corrige la pose ; la boucle dynamique corrige la réalisation des vitesses cibles. L'interface transforme les accélérations en commandes compatibles avec le matériel. Le relais peut refuser une commande ou désactiver le mouvement : il ne fait pas partie de la preuve idéale de convergence.

## 4. Erreurs et commande cinématique

### 4.1 Changement de coordonnées

Le déplacement vers la référence est $\Delta p=(x_r-x,y_r-y)^\mathsf T$. La matrice

$$
R(\theta)=\begin{bmatrix}\cos\theta&-\sin\theta\\\sin\theta&\cos\theta\end{bmatrix}
$$

transforme les coordonnées du repère robot vers le repère fixe. Comme $R^{-1}=R^\mathsf T$, les coordonnées de $\Delta p$ dans le repère robot sont :

$$
\begin{bmatrix}e_1\\e_2\end{bmatrix}=R(\theta)^\mathsf T\Delta p,
\qquad e_3=\operatorname{atan2}(\sin(\theta_r-\theta),\cos(\theta_r-\theta)).
$$

Donc :

$$
\boxed{\begin{aligned}
e_1&=\cos\theta(x_r-x)+\sin\theta(y_r-y),\\
e_2&=-\sin\theta(x_r-x)+\cos\theta(y_r-y).
\end{aligned}}
$$

Seul $\theta$ intervient dans cette rotation parce que le déplacement est exprimé dans **le repère du robot réel**. L'orientation de référence intervient dans $e_3$ et dans l'évolution de la référence. Il n'est pas nécessaire de supposer $\theta=\theta_r$.

### 4.2 Dynamique des erreurs

En dérivant les expressions précédentes et en utilisant les modèles cinématiques du robot et de la référence :

$$
\boxed{\begin{aligned}
\dot e_1&=-v+\omega e_2+v_r\cos e_3,\\
\dot e_2&=-\omega e_1+v_r\sin e_3,\\
\dot e_3&=\omega_r-\omega.
\end{aligned}}
$$

La dernière identité est locale sur une représentation continue de l'angle, hors coupure de la fonction de normalisation. Les sinus et cosinus restent bien définis sur le cercle.

### 4.3 Loi de commande

La cible non limitée est :

$$
\boxed{v_c=v_r\cos e_3+k_1e_1,\qquad
\omega_c=\omega_r+k_2v_re_2+k_3\sin e_3,}
$$

avec $k_1,k_2,k_3>0$. Le terme $k_1e_1$ corrige l'écart longitudinal ; les deux termes supplémentaires de $\omega_c$ corrigent l'écart latéral et l'orientation.

Le code projette ensuite chaque cible dans son domaine autorisé. Les preuves idéales qui suivent supposent cette projection inactive.

Les dérivées utilisées par la boucle dynamique sont calculées analytiquement :

$$
\begin{aligned}
\dot v_c&=\dot v_r\cos e_3-v_r\sin e_3\dot e_3+k_1\dot e_1,\\
\dot\omega_c&=\dot\omega_r+k_2(\dot v_re_2+v_r\dot e_2)+k_3\cos e_3\dot e_3.
\end{aligned}
$$

Dans le code, les vitesses des identités de $\dot e$ sont remplacées par les mesures filtrées. Hors des bornes de projection, la dérivée de cible est mise à zéro ; à la frontière, une dérivée dirigée vers l'extérieur est annulée. La cible projetée est différentiable presque partout, pas nécessairement aux changements de régime.

## 5. Analyse de Lyapunov et convergence

### 5.1 Rappels et portée des théorèmes

**Définition — stabilité de Lyapunov.** Un équilibre est stable si toute trajectoire initialement assez proche reste aussi proche que souhaité. Il est asymptotiquement stable s'il est stable et si les trajectoires d'un voisinage convergent vers lui.

**Théorème direct, version locale autonome.** Pour un système suffisamment régulier possédant l'équilibre zéro, une fonction $V$ continûment différentiable, définie positive et telle que $\dot V\le0$ établit la stabilité locale. Si $\dot V$ est définie négative, elle établit la stabilité asymptotique locale. Pour un système dépendant du temps, des conditions uniformes supplémentaires sont nécessaires.

**Principe de LaSalle, version autonome.** Sur un ensemble compact positivement invariant, si $\dot V\le0$, les trajectoires approchent le plus grand ensemble invariant inclus dans $\{\dot V=0\}$. Ce principe ne dit pas que tout point où $\dot V=0$ est un équilibre, ni que cet ensemble est réduit à zéro.

**Lemme de Barbalat.** Une fonction uniformément continue dont l'intégrale sur $[0,\infty)$ converge tend vers zéro. Une utilisation fréquente consiste à établir l'intégrabilité d'un carré et la régularité de ses variations.

La stabilité n'est pas la commandabilité : la première décrit l'évolution sous une commande donnée ; la seconde concerne les états accessibles par des commandes admissibles.

### 5.2 Construction de la fonction candidate

On choisit :

$$
\boxed{L(e)=\tfrac12(e_1^2+e_2^2)+\frac{1-\cos e_3}{k_2}.}
$$

**Choix de conception.** Les termes quadratiques mesurent la position. Le terme $1-\cos e_3$ respecte la périodicité de l'angle et sa dérivée produit $\sin e_3$. Le coefficient $1/k_2$ permet une compensation exacte avec le terme latéral de la loi de commande.

Près de zéro, $1-\cos e_3=e_3^2/2+O(e_3^4)$ : $L$ est localement définie positive. En traitant les radians comme sans dimension, $k_2$ a l'unité m⁻² et tous les termes de $L$ ont l'unité m². Ce n'est pas une énergie mécanique.

### 5.3 Calcul de la dérivée

Sous l'hypothèse idéale $v=v_c$, $\omega=\omega_c$ :

$$
\begin{aligned}
\dot L
&=e_1(-v+\omega e_2+v_r\cos e_3)
 +e_2(-\omega e_1+v_r\sin e_3)
 +\frac{\sin e_3}{k_2}(\omega_r-\omega)\\
&=e_1(-v+v_r\cos e_3)+v_re_2\sin e_3
 +\frac{\sin e_3}{k_2}(\omega_r-\omega)\\
&=\boxed{-k_1e_1^2-\frac{k_3}{k_2}\sin^2e_3\le0.}
\end{aligned}
$$

Les termes $\omega e_1e_2$ se compensent par la géométrie ; les termes $v_re_2\sin e_3$ se compensent par le choix du contrôleur et de $L$.

**Conclusion immédiate :** $L$ ne croît pas. **Conclusion non immédiate :** $e_2\to0$. La dérivée est seulement semi-définie négative et ne contient pas $e_2^2$.

### 5.4 Un cas où la convergence est démontrable

Considérons le cas idéal autonome $v_r=v_0>0$, $\omega_r=\omega_0$ constants. Choisissons un sous-niveau $L\le c<2/k_2$ autour de $e_3=0$. Il est compact et invariant et exclut l'orientation opposée $e_3=\pi$.

Dans ce domaine, $\dot L=0$ impose $e_1=0$ et $e_3=0$. Pour y rester, il faut aussi $\dot e_3=0$. Or :

$$
\dot e_3=-k_2v_0e_2 \quad\Longrightarrow\quad e_2=0.
$$

Le plus grand ensemble invariant est donc l'origine. **LaSalle établit la convergence locale asymptotique dans ce cas idéal.**

Pour une référence variable, il faut une analyse non autonome et des hypothèses d'excitation et de régularité adaptées. Pour nos parcours de durée finie, $v_r$ devient nul à l'arrêt : un écart latéral résiduel peut subsister. On ne déduit donc pas de ce calcul une convergence asymptotique globale de tous les essais réels.

### 5.5 Effet de l'erreur de vitesse

Si $v=v_c+\varepsilon_v$ et $\omega=\omega_c+\varepsilon_\omega$, alors :

$$
\boxed{\dot L=-k_1e_1^2-\frac{k_3}{k_2}\sin^2e_3
-e_1\varepsilon_v-\frac{\sin e_3}{k_2}\varepsilon_\omega.}
$$

Les deux derniers termes peuvent être positifs. Ils motivent une boucle interne pour réduire les erreurs de vitesse. La simple juxtaposition de deux boucles stables ne suffit pas à démontrer la stabilité de leur cascade avec retards et saturations.

## 6. Commande dynamique régularisée

### 6.1 Loi implémentée

La boucle interne utilise :

$$
\boxed{a^*=\dot\nu_c-\Lambda\varepsilon-P\operatorname{sat}(\varepsilon/\phi),}
$$

avec $\Lambda=\mathrm{diag}(\lambda_v,\lambda_\omega)$, $P=\mathrm{diag}(\rho_v,\rho_\omega)$ et, composante par composante :

$$
\operatorname{sat}(s)=\begin{cases}-1&s<-1,\\s&|s|\le1,\\1&s>1.\end{cases}
$$

Le terme anticipatif $\dot\nu_c$ suit les variations de cible ; le terme linéaire amortit l'erreur ; le terme saturé fournit une correction bornée. $\phi_i$ définit la largeur de la couche limite. Le remplacement de la fonction signe par une saturation réduit la discontinuité de commande, sans garantir l'absence de toute oscillation.

### 6.2 Résultat idéal par axe

Supposons pour un axe $i$ une réalisation parfaite $\dot\nu_i=a_i^*+w_i$, où $w_i$ est une perturbation d'accélération. Alors :

$$
\dot\varepsilon_i=-\lambda_i\varepsilon_i-
\rho_i\operatorname{sat}(\varepsilon_i/\phi_i)+w_i.
$$

Pour $W_i=\varepsilon_i^2/2$ :

$$
\dot W_i=-\lambda_i\varepsilon_i^2-
\rho_i\varepsilon_i\operatorname{sat}(\varepsilon_i/\phi_i)+\varepsilon_iw_i.
$$

Sans perturbation, $\dot W_i\le-2\lambda_iW_i$ et donc :

$$
|\varepsilon_i(t)|\le |\varepsilon_i(0)|e^{-\lambda_i t}.
$$

Si $|w_i|\le\overline w_i$, hors de la couche limite :

$$
\dot W_i\le-\lambda_i\varepsilon_i^2-(\rho_i-\overline w_i)|\varepsilon_i|.
$$

Le choix $\rho_i>\overline w_i$ constitue une condition suffisante de décroissance stricte hors de la couche. À l'intérieur :

$$
\dot\varepsilon_i=-(\lambda_i+\rho_i/\phi_i)\varepsilon_i+w_i.
$$

Si la couche est atteinte et reste invariante, on obtient une borne ultime :

$$
\limsup_{t\to\infty}|\varepsilon_i(t)|\le
\frac{\overline w_i}{\lambda_i+\rho_i/\phi_i}.
$$

**Limite de cette analyse :** les gains configurés ne proviennent pas d'une borne expérimentale certifiée de $w_i$. Les perturbations injectées en vitesse ne sont pas directement ce $w_i$. L'interface réelle ne réalise pas exactement $\dot\nu=a^*$.

## 7. Identification et interface de vitesse

### 7.1 Origine du modèle

Pour chaque axe, on approche la chaîne complète entre commande et mesure par :

$$
\boxed{T_i\dot\nu_i(t)+\nu_i(t)=K_i u_i(t-d_i).}
$$

C'est un **modèle empirique du premier ordre avec retard**, choisi pour représenter un gain statique, une réponse progressive et une latence. Il inclut les régulateurs moteurs déjà présents ; ce n'est pas une équation de couple issue du papier.

Pour un échelon $U$, depuis le repos, le modèle prédit après le retard :

$$
\nu_i(t)=K_iU\left(1-e^{-(t-d_i)/T_i}\right),\qquad t\ge d_i.
$$

Ainsi $K_i$ est le rapport final sortie/entrée, $T_i$ le temps nécessaire après le retard pour atteindre 63,2 % de la valeur finale et $d_i$ le retard apparent. Cette réponse à un échelon explique les paramètres ; les essais à rampes ont été ajustés par simulation du signal enregistré.

### 7.2 Procédure numérique retrouvée dans les analyses

Pour les commandes brutes et une approximation quantifiée, les scripts simulent le modèle puis minimisent :

$$
J(K,T,d)=\sum_{j\in\mathcal I_{\rm ajustement}}
\left[\widehat\nu(t_j;K,T,d)-\nu_{\rm mes}(t_j)\right]^2.
$$

Les trois paramètres sont ajustés **ensemble**, par `scipy.optimize.least_squares`, sous les bornes $K\in[0.5,1.5]$, $T\in[0.005,1]$ s et $d\in[0,0.6]$ s, avec plusieurs initialisations du retard. Ces bornes sont des choix numériques, pas des intervalles de confiance.

La commande est reconstruite par maintien de la dernière valeur connue sur une grille. La variante quantifiée utilise :

$$
Q(u)=\operatorname{trunc}(100u)/100,
$$

comme approximation de la conversion du pilote. Le retard est évalué par interpolation sur la grille. Le modèle discret utilisé est :

$$
\widehat\nu_{k+1}=a\widehat\nu_k+K(1-a)u_{d,k},\qquad a=e^{-h/T}.
$$

L'état initial simulé est nul. Les prédictions sont interpolées aux dates de mesure ; aucune dérivation numérique de la vitesse mesurée n'est nécessaire.

| Axe | Données et signal retenus | Ajustement / vérification |
|---|---|---|
| Translation | Dernière tentative retenue de `identification_burger_01`, moyenne des deux retours de vitesse de roues, commande quantifiée | Grille 5 ms ; ajustement $0\le t<17.6$ s ; vérification $17.6\le t<27.2$ s |
| Rotation | `identification_rotation_01_export`, gyroscope IMU, commande quantifiée | Grille 2,5 ms ; ajustement $0\le t<32$ s ; vérification $32\le t<50$ s |

Les paramètres utilisés sont :

| Axe | $K$ | $T$ (s) | $d$ (s) |
|---|---:|---:|---:|
| Translation | 0.9778083451 | 0.0670879121 | 0.0747534271 |
| Rotation | 0.97181 | 0.05108 | 0.10750 |

La translation correspond à l'entrée `wheel_velocity_average_quantized_cmd` de `model_results.json`. La rotation correspond à `imu_quantized` de `fit_results.json`, arrondie dans le YAML.

| Vérification du modèle | RMSE |
|---|---:|
| Translation, troisième palier réservé du premier enregistrement | 0.001742 m/s |
| Translation, deuxième enregistrement, paramètres inchangés | 0.001288 m/s |
| Rotation, deux dernières rotations réservées | 0.021265 rad/s |

**Réserve sur les unités :** l'analyse de translation a utilisé les valeurs de `/joint_states.velocity` comme des vitesses tangentielles, après constat de cohérence numérique. Leur convention doit être confirmée sur le pilote installé : un champ de vitesse d'articulation ne garantit pas des m/s. La boucle utilise ensuite une vitesse odométrique filtrée ; les erreurs de mesure et les filtres constituent donc un écart supplémentaire au modèle identifié.

Les scripts sources retrouvés sont `bag_analysis/fit.py`, `bag_analysis_02/validate.py` et `rotation_analysis/fit_rotation.py` dans les archives d'analyse du projet. Ces archives ne sont pas incluses automatiquement dans le package ROS. Pour une reproductibilité complète du dépôt publié, joindre les scripts, les résultats JSON et des données exportées avec leur provenance. Les valeurs sont traçables aux résultats retrouvés, mais aucune incertitude statistique sur les paramètres n'a été calculée.

### 7.3 Construction de l'interface

Sans retard ni limites, considérons :

$$
T_i\dot\nu_i+\nu_i=K_iu_i.
$$

On introduit un état de référence intégré $z_i$ et on définit :

$$
\boxed{\dot z_i=a_i^*,\qquad u_i=\frac{z_i+T_i a_i^*}{K_i}.}
$$

En posant $\delta_i=\nu_i-z_i$ :

$$
T_i\dot\delta_i+\delta_i=0,
\qquad
\delta_i(t)=\delta_i(0)e^{-t/T_i}.
$$

Si $\delta_i(0)=0$, le modèle idéal donne $\nu_i=z_i$ et $\dot\nu_i=a_i^*$. Sinon, l'écart décroît exponentiellement. **C'est cette propriété qui justifie l'interface dans le modèle sans retard.**

$z_i$ est un état intégré, pas la vitesse mesurée. La division par $K_i$ compense le gain ; $T_i a_i^*$ fournit une anticipation de la dynamique du premier ordre.

### 7.4 Retard et limites de réalisation

Avec le retard conservé :

$$
T_i\dot\delta_i(t)+\delta_i(t)
=z_i(t-d_i)-z_i(t)+T_i[a_i^*(t-d_i)-a_i^*(t)].
$$

L'écart ne suit plus une équation homogène. Les paramètres `delay` sont enregistrés, mais le code n'implémente pas une annulation du retard ou un prédicteur de Smith.

À chaque pas $\Delta t$, l'interface réalise en pratique :

$$
\begin{aligned}
\bar a_{i,k}&=\operatorname{clip}(a^*_{i,k},-a_{i,\max},a_{i,\max}),\\
z_{i,k+1}&=\operatorname{clip}(z_{i,k}+\Delta t\bar a_{i,k},z_{i,\min},z_{i,\max}),\\
a_{i,\rm eff}&=(z_{i,k+1}-z_{i,k})/\Delta t,\\
u_{i,k}^{\rm brut}&=(z_{i,k+1}+T_i a_{i,\rm eff})/K_i.
\end{aligned}
$$

La commande subit ensuite des limites d'amplitude et de pente, puis un arrondi à 12 décimales. L'intégrateur borné évite son accumulation hors du domaine autorisé ; il ne constitue pas une preuve générale d'anti-windup de toute la cascade. Les limites finales et la quantification peuvent empêcher la réalisation de l'accélération demandée.

## 8. Trajectoires de référence

Le repère du parcours est ancré à la pose du robot au départ. L'orientation initiale est choisie pour aligner la tangente avec le robot.

Avec une phase $\sigma\in[0,2\pi]$ :

| Trajectoire | Coordonnées locales |
|---|---|
| Cercle | $X=R\sin\sigma$, $Y=R(1-\cos\sigma)$ |
| Huit | $X=a\sin\sigma$, $Y=b\sin(2\sigma)$ |

Pour le huit, la rotation d'ancrage est $\theta_0-\operatorname{atan2}(2b,a)$ ; pour le cercle, elle est $\theta_0$.

Pour une courbe régulière $p(\sigma)$, en notant les dérivées par rapport à $\sigma$ avec une prime :

$$
v_r=\sqrt{X'^2+Y'^2}\,\dot\sigma,
\qquad
\omega_r=\frac{X'Y''-Y'X''}{X'^2+Y'^2}\,\dot\sigma.
$$

Les accélérations sont obtenues par dérivation analytique. Le dénominateur ne s'annule pas pour le huit configuré avec $a,b>0$.

Le taux de phase nominal est $\Omega=v_{\max}/R$ pour le cercle et $\Omega=v_{\max}/\sqrt{a^2+4b^2}$ pour le huit. Dans ce dernier cas, `speed` est une borne de vitesse, pas une vitesse curviligne constante.

Pendant la rampe initiale de durée $t_r$, avec $s=t/t_r$ :

$$
\dot\sigma=\Omega(3s^2-2s^3),\qquad
\sigma=\Omega t_r(s^3-\tfrac12s^4).
$$

La rampe finale est symétrique. La durée du parcours vaut $2\pi/\Omega+t_r$, suivie de `settle` secondes de stabilisation. Par défaut : cercle $R=0.4$ m, huit $a=0.6$ m et $b=0.3$ m, `speed=0.05` m/s, rampes 3 s, stabilisation 3 s. Durées totales : environ **56,3 s** et **112,6 s**.

## 9. Perturbations et robustesse

Les perturbations sont ajoutées **après l'interface**, avant le relais :

$$
u_v^{\rm envoyé}=u_v+d_v^{\rm inj},\qquad
u_\omega^{\rm envoyé}=u_\omega+d_\omega^{\rm inj}.
$$

Les symboles $d_i^{\rm inj}$ désignent ici une perturbation de consigne, distincte du retard $d_i$ du modèle. En posant $s(t)=\max(0,t-5)$ :

$$
\begin{aligned}
d_v^{\rm inj}(t)&=0.003E(t)\sin(2\pi s(t)/8),\\
d_\omega^{\rm inj}(t)&=0.02E(t)\sin(2\pi s(t)/11).
\end{aligned}
$$

Pour $S(x)=3c^2-2c^3$ avec $c=\operatorname{clip}(x,0,1)$, l'enveloppe est $E(t)=S((t-5)/3)S((t_f-t)/3)$, où $t_f$ est la fin du parcours avant stabilisation.

Modes : `none`, `linear`, `angular`, `both`. L'injection est réduite si nécessaire pour respecter l'enveloppe finale ; le nominal hors enveloppe est un défaut. Une perturbation ne force pas le passage en marche arrière d'une commande nominale positive.

Ces essais évaluent la sensibilité à une perturbation de commande connue. Ils ne constituent pas des essais de couple externe calibré, de glissement imposé ou de variation de charge. La perturbation demandée peut aussi être modifiée par la quantification du pilote.

## 10. Architecture et mesures

### 10.1 Séparation des tâches

| Exécutable | Responsabilité | Cadence |
|---|---|---|
| `burger_controller` | Acquisition, supervision et calcul de la cascade | Calcul 20 Hz |
| `burger_guard` | Validation et transmission vers le pilote | 50 Hz |
| `burger_visualization` | Construction et publication des chemins | Publication 1 Hz |
| `burger_recorder` | Enregistrement CSV et état du journal | Réception de la télémétrie |
| `burger_report` | Analyse d'un dossier | Hors ligne |

Le fil de calcul utilise une horloge monotone. Il ne publie pas de messages ROS, ne consulte pas le graphe ROS et n'écrit pas sur disque. Un fil d'entrées/sorties distinct, dans le processus contrôleur, traite les callbacks et les publications.

La lecture des mesures emploie une tentative de verrouillage non bloquante ; en cas d'indisponibilité, le calcul conserve son instantané et vérifie sa fraîcheur. Une file SPSC bornée à 127 éléments utiles transmet les résultats. Un débordement déclenche un défaut. Le fil ROS ne publie pas comme valide une commande calculée depuis plus de 100 ms et conserve son horodatage d'origine.

La visualisation et l'enregistrement sont deux processus distincts. La télémétrie best-effort peut perdre des messages ; les séquences permettent de détecter les pertes. Si l'enregistrement est activé, son état est surveillé.

Cette séparation réduit les couplages directs avec le calcul. Elle ne supprime pas le partage du CPU, du réseau et de la mémoire, et ne garantit pas le temps réel dur.

### 10.2 Filtrage et cohérence

Pour chaque nouvelle mesure $x_k$ datée $t_k$, le filtre applique :

$$
x_{f,k}=x_{f,k-1}+(1-e^{-(t_k-t_{k-1})/\tau_f})(x_k-x_{f,k-1}).
$$

Les constantes sont 0,10 s en translation et 0,06 s en rotation. Les filtres ajoutent de la dynamique à la boucle ; ils ne sont pas inclus dans la preuve idéale.

Le code surveille les horodatages, les valeurs finies, les erreurs de suivi, les producteurs de commandes et la sortie effective du relais. Un correctif local de vitesse angulaire odométrique n'est utilisé que si une signature de saut de $2\pi$ est détectée et corroborée par l'IMU ; il ne répare pas une erreur de position odométrique en amont.

Les repères attendus sont `odom`, `base_footprint` et `imu_link`. L'axe du gyroscope doit être physiquement cohérent avec celui du robot. Renommer un repère ne transforme pas les données.

## 11. Configuration

Le fichier central est [`config/burger.yaml`](config/burger.yaml), relativement à ce README placé à la racine du package.

| Paramètre | Translation | Rotation |
|---|---:|---:|
| $\lambda$ | 1 s⁻¹ | 1,5 s⁻¹ |
| $\rho$ | 0,006 m/s² | 0,025 rad/s² |
| $\phi$ | 0,015 m/s | 0,06 rad/s |
| Filtre | 0,10 s | 0,06 s |
| Domaine de cible et de $z$ | [0 ; 0,09] m/s | [−0,45 ; 0,45] rad/s |
| Accélération maximale | 0,05 m/s² | 0,30 rad/s² |
| Amplitude de commande d'interface | 0,12 m/s | 0,55 rad/s |
| Pente maximale de commande | 0,10 m/s² | 0,60 rad/s² |

Gains cinématiques : $k_1=0.5$ s⁻¹, $k_2=8$ m⁻² et $k_3=1$ s⁻¹, avec les radians considérés sans dimension pour l'analyse d'unités. Ce sont des choix de réglage, distincts des paramètres identifiés $K,T,d$.

Le relais impose une enveloppe supplémentaire : $|u_v|\le0.10$ m/s, $|u_\omega|\le0.8$ rad/s et $|u_v\pm0.08u_\omega|\le0.15$ m/s. Ces dernières expressions correspondent aux vitesses tangentielles des roues pour un entraxe de 0,160 m. Ces constantes sont définies dans le code ; tous les seuils ne sont donc pas modifiables depuis le YAML.

La limite de période de calcul est 0,2 s et l'expiration de commande est 0,3 s. Les seuils de vitesse mesurée `max_v=0.15`, `max_w=0.7` servent à la supervision et sont distincts des limites de commande. Les paramètres sont chargés au lancement et restent fixes pendant un essai.

## 12. Compilation et lancement

### 12.1 Organisation attendue

Le package est installé dans `~/turtlebot3_ws/src/nonlinear_robust_controller`. À sa racine :

| Chemin | Contenu |
|---|---|
| `CMakeLists.txt`, `package.xml` | Construction et dépendances |
| `include/nonlinear_robust_controller/core.hpp` | Modèle, trajectoires, cascade et interface |
| `include/nonlinear_robust_controller/runtime.hpp` | États, file et schéma de télémétrie |
| `src/` | Sources des exécutables |
| `config/burger.yaml` | Paramètres |
| `launch/hardware.launch.xml` | Lancement |
| `test/` | Tests |
| `docs/` | Documents complémentaires éventuels |

### 12.2 Compiler et tester

```bash
source /opt/ros/humble/setup.bash
cd "$HOME/turtlebot3_ws"
rosdep install --from-paths src/nonlinear_robust_controller --ignore-src -r -y
MAKEFLAGS="-j1" CMAKE_BUILD_PARALLEL_LEVEL=1 \
  colcon build --symlink-install --packages-select nonlinear_robust_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select nonlinear_robust_controller --event-handlers console_direct+
colcon test-result --verbose
```

Résoudre les erreurs de compilation et de test avant un essai. Les tests de transport fournis utilisent des données synthétiques dans un domaine ROS isolé ; ils ne remplacent pas la vérification sur robot.

### 12.3 Préparer le robot

Conserver le bringup habituel du Burger actif. Arrêter les autres contrôleurs, téléopérations et relais qui publient sur la même commande. Utiliser un sol dégagé et conserver un moyen d'arrêt accessible. Le relais logiciel ne couvre pas sa propre panne ni une panne complète du calculateur.

Lancement désarmé :

```bash
source /opt/ros/humble/setup.bash
source "$HOME/turtlebot3_ws/install/setup.bash"
ros2 launch nonlinear_robust_controller hardware.launch.xml trajectory:=circle
```

Par défaut `allow_motion=false` : le lancement ne donne pas l'autorisation de déplacement.

### 12.4 Lancer un parcours

Fermer le lancement désarmé, puis choisir un exemple :

```bash
# Cercle sans perturbation
ros2 launch nonlinear_robust_controller hardware.launch.xml \
  trajectory:=circle disturbance:=none allow_motion:=true

# Huit sans perturbation — autre lancement, pas simultanément
ros2 launch nonlinear_robust_controller hardware.launch.xml \
  trajectory:=eight disturbance:=none allow_motion:=true

# Huit avec les deux perturbations — autre lancement
ros2 launch nonlinear_robust_controller hardware.launch.xml \
  trajectory:=eight disturbance:=both allow_motion:=true
```

Dans un second terminal :

```bash
source /opt/ros/humble/setup.bash
source "$HOME/turtlebot3_ws/install/setup.bash"
ros2 service call /burger_controller/start std_srvs/srv/Trigger '{}'
```

Une réponse positive signifie que la demande a été acceptée. Attendre l'état `RUNNING`. Le contrôleur arme lui-même le relais ; il n'est pas nécessaire de l'activer manuellement.

Arrêt opérateur :

```bash
ros2 service call /burger_controller/stop std_srvs/srv/Trigger '{}'
```

Désactivation du relais :

```bash
ros2 service call /burger_guard/disable std_srvs/srv/Trigger '{}'
```

Une tentative est autorisée par lancement. Après `FAULT`, diagnostiquer la cause et relancer ; une mesure redevenue valide ne redémarre pas automatiquement le robot. Après `DONE`, laisser le robot s'immobiliser puis fermer le lancement avec Ctrl+C pour finaliser le journal.

### 12.5 Arguments

| Argument | Valeurs | Défaut |
|---|---|---|
| `trajectory` | `circle`, `eight` | `circle` |
| `disturbance` | `none`, `linear`, `angular`, `both` | `none` |
| `allow_motion` | `true`, `false` | `false` |
| `stamped_cmd_vel` | `true` si le pilote attend `TwistStamped` | `false`, donc `Twist` |
| `visualization` | Active le producteur de chemins, pas l'application RViz | `true` |
| `recording` | Active l'enregistrement et sa surveillance | `true` |
| `params_file` | Chemin absolu du YAML | YAML installé du package |

Exemple de configuration personnalisée :

```bash
ros2 launch nonlinear_robust_controller hardware.launch.xml \
  params_file:=/home/ubuntu/ma_configuration.yaml \
  trajectory:=eight disturbance:=none allow_motion:=true
```

Les arguments explicites du lancement remplacent les paramètres correspondants du YAML. Conserver l'enregistrement pour les essais de comparaison.

## 13. Visualisation et analyse

### 13.1 RViz

Dans RViz2, choisir `Fixed Frame = odom` ou le repère configuré. Ajouter deux affichages `Path` : `/reference_path` et `/actual_path`, de couleurs différentes. Le processus de visualisation doit être actif ; les chemins apparaissent après le démarrage du suivi. La référence contient 181 poses et le chemin mesuré au plus 1000 poses.

Le chemin réel affiché correspond à l'odométrie, pas à une mesure externe de la trajectoire.

### 13.2 Journaux et rapport

Le programme affiche le dossier `JOURNAL`, puis `RESULTAT` à sa fermeture. Le chemin par défaut conserve le nom `~/burger_cpp_results/`. Chaque essai contient `telemetry.csv`, `parameters.txt` et `status.txt`.

```bash
ros2 run nonlinear_robust_controller burger_report \
  "$HOME/burger_cpp_results/eight_NUMERO"
```

Le rapport calcule les erreurs sur les échantillons `RUNNING`. Avec $p_k=\sqrt{e_{1,k}^2+e_{2,k}^2}$ :

$$
\operatorname{RMSE}_p=\sqrt{\frac{\sum_k\Delta t_k p_k^2}{\sum_k\Delta t_k}},\qquad
\operatorname{RMSE}_\theta=\sqrt{\frac{\sum_k\Delta t_k e_{3,k}^2}{\sum_k\Delta t_k}}.
$$

Les erreurs dynamiques et les perturbations RMS sont pondérées de la même façon. Les fractions de limitation sont des proportions d'échantillons. Les valeurs finales sont celles du dernier échantillon actif, et les maxima sont des maxima échantillonnés.

`compute_max_s` mesure la durée de calcul instrumentée. `compute_to_publish_max_s` mesure le délai jusqu'au retour de publication côté logiciel ; ce n'est pas le délai jusqu'à l'action physique du moteur.

`complete=1` signifie que l'état final est `DONE`, sans perte de séquence ni débordement détecté, et avec `logging_ok=1`. Vérifier **aussi** `commands_not_published`, les limitations et les autres indicateurs : `complete` ne certifie pas à lui seul toute la qualité de l'essai.

Pour transmettre les résultats :

```bash
tar -czf "$HOME/resultat_controleur.tar.gz" \
  -C "$HOME/burger_cpp_results" eight_NUMERO
```

### 13.3 Dépannage

| Symptôme | Vérification |
|---|---|
| Service absent | Overlay chargé, processus actif, domaine ROS cohérent |
| Start refusé | `allow_motion`, mesures fraîches, immobilité, relais et journal prêts |
| Horodatage périmé ou futur | Horloges, timestamps, `use_sim_time=false`, réception des capteurs |
| Période excessive | Charge du Raspberry, journal des temps, autres processus |
| Commandes concurrentes | Fermer téléop, navigation ou autre contrôleur |
| Chemins invisibles | `visualization`, état `RUNNING`, topics et Fixed Frame |
| Défaut de vitesse angulaire | Examiner IMU, odométrie brute et correction éventuelle ; ne pas augmenter arbitrairement le seuil |

## 14. Résultats expérimentaux

Les deux rapports ci-dessous ont été obtenus sur le robot et communiqués pendant le développement. Ils concernent le huit avec 2253 échantillons actifs par essai. Les chiffres sont des observations, pas des performances garanties.

| Indicateur | Sans perturbation | Perturbations linéaire et angulaire |
|---|---:|---:|
| Dossier | `eight_1796914930741656` | `eight_1796914307651116` |
| État | DONE | DONE |
| RMSE de position odométrique | 1,368 mm | 1,610 mm |
| Erreur maximale de position | 4,256 mm | 3,969 mm |
| RMSE d'orientation | 0,002803 rad | 0,004596 rad |
| Erreur maximale d'orientation | 0,011494 rad | 0,015995 rad |
| Erreur finale de position | 1,002 mm | 2,516 mm |
| RMSE dynamique linéaire | 0,003842 m/s | 0,003906 m/s |
| RMSE dynamique angulaire | 0,010989 rad/s | 0,012249 rad/s |
| Perturbation linéaire RMS | 0 | 0,002012 m/s |
| Perturbation angulaire RMS | 0 | 0,013463 rad/s |
| Période P99 | 50,070 ms | 50,093 ms |
| Période maximale | 50,136 ms | 50,167 ms |
| Calcul maximal | 0,095 ms | 0,164 ms |
| Délai calcul-publication maximal | 1,577 ms | 3,491 ms |
| Fraction de limitation | 0 | 0 |
| Messages manquants / débordements / commandes non publiées | 0 / 0 / 0 | 0 / 0 / 0 |

Les deux parcours se terminent sans défaut ni limitation signalée. Sous perturbations, la RMSE de position augmente d'environ 18 % et celle d'orientation d'environ 64 %, tout en restant faible dans le repère odométrique.

Un seul essai par condition ne permet pas de séparer l'effet des perturbations de la variabilité du robot. L'absence de saturation sur ces essais n'implique pas que les limites resteraient inactives pour d'autres trajectoires ou états initiaux. Les indicateurs `world_accuracy_verified=false` et `torque_verified=false` restent explicitement valables.

## 15. Limites et validation à compléter

La démonstration mathématique porte sur des modèles idéaux clairement énoncés. L'implémentation ajoute retards, filtres, projection, discrétisation, quantification et supervision. Une preuve complète tenant compte de ces mécanismes n'est pas fournie.

Pour renforcer l'évaluation :

1. Répéter et alterner les essais sans/avec perturbation à configuration identique ; consigner batterie, surface, charge et conditions initiales.
2. Comparer les erreurs longitudinales et latérales, les transitoires et les spectres, pas uniquement une RMSE globale.
3. Réaliser une comparaison contrôlée avec et sans terme robuste pour isoler sa contribution, en conservant les protections.
4. Mesurer la trajectoire avec une référence externe indépendante pour quantifier le glissement et la dérive odométrique.
5. Archiver les scripts d'identification, la convention des unités du pilote, les exports de mesure et les versions logicielles.
6. Étudier une borne sur les incertitudes et une analyse de cascade avec retard avant toute affirmation générale de robustesse garantie.

Le résultat démontré expérimentalement à ce stade est un suivi odométrique précis sur deux essais de huit, avec une cadence régulière et une perturbation de consigne connue. Il ne démontre ni une régulation des couples physiques ni une précision millimétrique absolue au sol.

## 16. Références

**[1]** Ghania Zidani, Said Drid, Larbi Chrifi-Alaoui, Djemai Arar et Pascal Bussy, « Robust Nonlinear Control of a Mobile Robot », *Journal of Electrical Engineering & Technology*, vol. 11, no 4, p. 1012–1019, 2016. DOI : [10.5370/JEET.2016.11.4.1012](https://doi.org/10.5370/JEET.2016.11.4.1012). La section 7.3 constitue la référence de l'association Lyapunov / mode glissant dynamique. Le schéma de boucle de ce README est propre au projet ; il n'est pas une reproduction d'une figure du papier.

**Sources internes de l'implémentation :** `include/nonlinear_robust_controller/core.hpp`, `runtime.hpp`, `ros_common.hpp`, `src/controller.cpp`, `src/guard.cpp`, `src/report.cpp`, `config/burger.yaml` et `launch/hardware.launch.xml`.

**Sources internes de l'identification :** `bag_analysis/fit.py` et `model_results.json` ; `bag_analysis_02/validate.py` et `validation_results.json` ; `rotation_analysis/fit_rotation.py` et `fit_results.json`. Ces noms identifient les archives d'analyse consultées ; leur présence dans le dépôt ROS doit être assurée séparément pour reproduire les ajustements.

**Sources des résultats de suivi :** rapports `burger_report` des dossiers `eight_1796914930741656` et `eight_1796914307651116`, communiqués par l'opérateur. Aucun intervalle de confiance ni essai supplémentaire n'est inventé dans ce document.
