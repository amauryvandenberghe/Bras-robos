# Guide des réglages du suivi de ligne (application MAVE7, panneau Réglages)

- Bouton **Envoyer** : le robot utilise tout de suite les nouvelles valeurs. Elles sont perdues à l'extinction.
- Bouton **Memoriser** : le robot garde les valeurs après l'extinction, et même après un nouveau téléversement du programme.
- Bouton **Lire** : affiche les valeurs actuellement dans le robot.

Méthode : **changer une seule case à la fois**, par petits pas, puis refaire le même tour de piste.

## Comment le robot décide
1. Les capteurs mesurent l'**écart** entre le milieu du robot et la ligne, en mm.
2. La **direction** calcule un angle de roue à partir de cet écart. C'est le PID : Kp, Ki, Kd. L'angle est ensuite adouci par Lissage et Vit. servo, et limité par Braq. max.
3. La **vitesse** baisse quand la roue braque ou quand la ligne s'éloigne du centre (V max, V min, Braq. lent, Ecart lent). Elle est ensuite traduite en puissance moteur, de PWM mini à PWM max.
4. Si la ligne est **perdue**, le robot braque du côté où il l'a vue en dernier et roule à V perdue. Il s'arrête au bout de 1,5 s.

## Tableau des 18 réglages

| Case dans l'appli | Ce que ça règle | Unité | Valeur actuelle (03/12) | Plage acceptée | Si on AUGMENTE | Si on BAISSE |
|---|---|---|---|---|---|---|
| **Kp** | Force du coup de volant quand la ligne s'écarte | ° de roue par mm | 1,2 | 0 – 20 | Corrige plus vite, mais zigzague | Plus calme, mais sort dans les virages serrés |
| **Ki** | Corrige un écart qui dure (virage long, robot qui « tire » d'un côté) | ° par mm·s | 1,4 | 0 – 100 | Tient mieux les longs virages, mais oscille lentement (vagues) | Moins de vagues, mais reste décalé en virage |
| **Kd** | Anticipe : freine le coup de volant quand la ligne revient vers le centre | ° par mm/s | 0 | 0 – 2 | Amortit les zigzags, mais rend nerveux (bruit des capteurs) | Plus doux, mais dépasse la ligne |
| **Lissage** | Temps pour que la roue rejoigne l'angle demandé | s | 0,15 | 0,005 – 0,5 | Roue plus douce, mais en retard (zigzags lents) | Roue réactive, mais saccadée |
| **Vit servo** | Vitesse maximale de rotation de la roue directrice | °/s | 100 | 50 – 800 | Tourne vite (virages serrés), mais à-coups | Mouvements doux, mais trop lent pour les virages serrés |
| **Braq max** | Angle maximal de la roue de chaque côté | ° | 50 | 10 – 75 | Prend des virages plus serrés | Ne peut pas faire les virages serrés |
| **V max** | Vitesse voulue en ligne droite | m/s | 0,80 | 0,05 – 2 | Plus rapide en ligne droite | Plus lent |
| **V min** | Vitesse voulue dans les virages serrés | m/s | 0,50 | 0,05 – V max | Virages plus rapides (risque de sortie) | Ralentit davantage en virage |
| **Braq lent** | Angle de roue à partir duquel le robot roule à V min | ° | 35 | 2 – 90 | Ralentit moins dans les virages | Ralentit dès le moindre coup de volant |
| **Ecart lent** | Écart de ligne à partir duquel le robot roule à V min | mm | 20 | 2 – 90 | Ralentit moins quand il s'écarte | Ralentit dès qu'il s'écarte un peu |
| **v255** | Vitesse que le robot atteindrait à pleine puissance (PWM 255) : sert à traduire les m/s en puissance moteur | m/s | 0,50 | 0,1 – 3 | Puissance plus faible pour une même vitesse : **V max et V min ont alors vraiment un effet** | Plus de puissance ; à 0,5, tout est au plafond PWM max (voir l'encadré) |
| **V perdue** | Vitesse quand la ligne est perdue | m/s | 0,12 | 0,05 – 1 | Retrouve la ligne plus loin | Retrouve la ligne plus près, plus sûrement |
| **PWM max** | Plafond de puissance du moteur (255 = 100 %) : **c'est le vrai réglage de vitesse aujourd'hui** | 0 – 255 | 170 | 80 – 255 | Plus rapide, le moteur chauffe plus | Plus lent |
| **PWM mini** | Puissance minimale quand le robot roule, juste assez pour qu'il avance | 0 – 255 | 60 | 0 – PWM max | Ne cale plus dans les virages lents | Peut caler (moteur qui « siffle » sans avancer) |
| **Depart (ms)** | Durée du coup de pouce à pleine puissance (PWM max) au démarrage | ms | 300 | 0 – 2000 | Démarre mieux quand ça frotte | Départ plus doux |
| **Zone douce** | Largeur autour du centre où le volant devient très doux | mm | 0 (désactivée) | 0 – 15 | Moins de zigzags en ligne droite, mais corrige tard (3 à 6 conseillé) | 0 = comportement normal |
| **Loi vit. 0/1** | Façon de calculer le ralentissement | 0 ou 1 | 0 | 0 ou 1 | **1** : ralentit seulement dans les vrais virages (angle moyen sur 0,4 s), pleine vitesse en ligne droite | **0** : ralentit au moindre coup de volant, et jamais plus de 70 % du chemin entre V min et V max |
| **Braq. perdu %** | Angle de roue quand la ligne est perdue, en % de Braq max | % | 100 | 20 – 100 | Fait demi-tour plus serré pour retrouver la ligne | Recherche plus large (moins de tête-à-queue) |

> **Attention, v255.** Puissance envoyée = PWM mini + (vitesse ÷ v255) × (255 − PWM mini), limitée à PWM max.
> Avec v255 = 0,5 et V min = 0,5, le calcul donne toujours au moins 255, donc le moteur reste **toujours à PWM max**. Dans ce cas, V max, V min, Braq lent, Ecart lent et Loi vit. **n'ont aucun effet**.
> Pour que le robot ralentisse en virage, mettre par exemple **v255 = 1,0** : V max 0,8 → PWM 216, plafonné à PWM max ; V min 0,5 → PWM 158.
> Ou baisser V min, par exemple à 0,3.

## Ce que je vois, quoi changer (une case à la fois)

| Ce que fait le robot | À changer en premier | Ensuite, si ça ne suffit pas |
|---|---|---|
| Zigzague en **ligne droite**, rapide (2-3 par seconde) | Kp −0,2 | Zone douce 4 ; Vit servo −20 ; Kd 0,02 |
| Fait de **grandes vagues lentes** autour de la ligne | Ki −0,4 | Lissage −0,03 |
| **Sort dans les virages serrés** (passe tout droit) | V min plus bas **et** v255 1,0 (voir l'encadré) | Kp +0,2 ; Braq max +5 ; Vit servo +30 |
| Prend les virages **trop large / trop longtemps** décalé | Ki +0,3 | Kp +0,2 |
| Volant **saccadé**, à-coups | Lissage +0,03 | Vit servo −20 ; Kd à 0 |
| Réagit **en retard** (corrige après coup) | Lissage −0,03 | Vit servo +30 |
| **Trop lent partout** | PWM max +15 (jusqu'à 255) | Loi vit. 1 |
| Trop lent **en ligne droite seulement** | Loi vit. 1 | V max +0,1 (si v255 > 0,5) |
| **Cale** dans les virages ou au démarrage | PWM mini +10 | Depart +200 ms |
| **Démarre trop brutalement** | Depart −100 ms | — |
| Perd la ligne et **ne la retrouve pas** | V perdue −0,03 | Braq. perdu 100 |
| Perd la ligne et **tourne en rond** / fait demi-tour | Braq. perdu −20 | V perdue +0,03 |

## Sauvegarde et retour en arrière
- On essaie avec **Envoyer**. Quand un réglage est bon, on appuie sur **Memoriser**.
- Un essai raté s'annule en éteignant puis rallumant le robot : il reprend les dernières valeurs mémorisées.
- Pour revenir aux valeurs du tableau, celles des essais sur piste du 03/12 : les retaper, puis appuyer sur Envoyer et sur Memoriser.
- Toujours noter les valeurs qui marchent bien, avec une photo de l'écran Réglages, avant d'essayer autre chose.
