# Lois portées et limites scientifiques

Référence : Zidani et al., Robust Nonlinear Control of a Mobile Robot,
JEET 11(4), 2016, DOI 10.5370/JEET.2016.11.4.1012, section 7.3.

Le code est un portage du programme Python utilisé lors des cinq essais. Il
ne reconstruit pas un couple moteur mesuré et ne prétend pas appliquer
exactement la boucle de couple du papier sur les XL430.

Erreur de pose dans le repère du robot :

\[
e_1=\cos\theta(x_r-x)+\sin\theta(y_r-y),\quad
 e_2=-\sin\theta(x_r-x)+\cos\theta(y_r-y),\quad e_3=wrap(\theta_r-\theta).
\]

Cible cinématique :

\[
v_c=v_r\cos e_3+k_1e_1,\qquad
\omega_c=\omega_r+k_2v_re_2+k_3\sin e_3.
\]

Sa dérivée analytique utilise les identités cinématiques
\(\dot e_1=-v+\omega e_2+v_r\cos e_3\),
\(\dot e_2=-\omega e_1+v_r\sin e_3\),
\(\dot e_3=\omega_r-\omega\). La cible est projetée dans le domaine identifié,
avec dérivée nulle hors des bornes et dérivée unilatérale aux frontières.

Erreur dynamique \(\epsilon=\nu-\nu_c\), retour régularisé :

\[
a^*=\dot\nu_c-\Lambda\epsilon-P\operatorname{sat}(\epsilon/\phi).
\]

Il s'agit de la structure finale adaptée de la section 7.3, en coordonnées
d'accélération. La saturation continue remplace le signe discontinu ; les
notations ambiguës du papier ne sont pas recopiées comme une nouvelle surface
de glissement. La stabilité idéale n'est pas automatiquement conservée par
les filtres, saturations, délais et quantifications du système réel.

Interface de vitesse identifiée :

\[
\dot z=a_{eff},\qquad u=(z+T a_{eff})/K.
\]

L'intégrateur est borné. L'accélération effective est recalculée après
projection ; les commandes sont limitées en amplitude et pente, puis arrondies
à 12 décimales. Le retard identifié est enregistré mais n'est pas annulé.
Les accélérations sont transformées en consignes vitesse, pas en couples
physiques imposés. Les paramètres restent ceux du prototype Python.

Les trajectoires possèdent une phase analytique à départ/arrêt progressifs.
Le cercle et le huit sont ancrés à la pose de départ. Le point contrôlé doit
être le milieu de l'essieu ; le repère IMU doit être physiquement aligné avec
le robot. Modifier un nom de repère ne transforme pas les mesures.

Le saut odométrique n'est réparé que si son intégrale diffère de la variation
angulaire bornée d'un tour à 0.002 rad près, si dt est entre 15 et 100 ms, si
l'IMU date de moins de 75 ms par rapport à l'odométrie, si les deux taux restent
sous max_w et s'accordent à 0.20 rad/s près. Le brut et le corrigé sont journalisés.
Cette réparation locale ne répare pas une erreur de position du pilote amont.
