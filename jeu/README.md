# La stratégie de la partie simulée

Ce que le robot fait, dans quel ordre, et pourquoi. Pour lancer une partie, voir
la section « Partie simulée » du [README principal](../README.md).

**En bref** : seul sur la table, le robot construit tout son château (4 murs,
4 tours, la porte) et rentre. **89 points en 89,7 s** en simulation, à
600 mm/s ; la dernière pierre est posée à 87,4 s. Pas encore essayé sur le
vrai robot.

## Le plan

![Le château fini et le trajet du robot](apercu.png)

Temps simulés à 600 mm/s, avec les accélérations et les freinages du robot,
sans caméras. Le simulateur en ligne et le Python du robot donnent les mêmes.

| # | Action | Pierres à bord après | Points | Fini à |
|---|---|---|---|---|
| 1 | Côté droit : 1re pile de mur | 3 | | 4,1 s |
| 2 | La came (avant du robot) prend une carrière du centre | 6 | | 7,2 s |
| 3 | Côté droit : 2e pile | 9 | | 10,3 s |
| 4 | Côté gauche : 3e pile | 12 | | 14,9 s |
| 5 | Côté gauche : 4e pile | 15 | | 18,2 s |
| 6 | Mur du fond B1 | 12 | 8 | 24,5 s |
| 7 | Mur du fond B2 | 9 | 8 | 28,0 s |
| 8 | Quart de tour de la came, en roulant vers T1 | 9 | | |
| 9 | Tour du fond T1 | 8 | 6 | 33,3 s |
| 10 | Mur en diagonale D1 | 5 | 8 | 39,0 s |
| 11 | Tour du fond T2 | 4 | 6 | 46,0 s |
| 12 | Tour T3 | 3 | 6 | 51,0 s |
| 13 | Mur en diagonale D2 | 0 | 8 | 55,8 s |
| 14 | La came prend la seconde carrière du centre | 3 | | 60,2 s |
| 15 | Face linteau (arrière du robot) : la pierre du haut d'une carrière | 4 | | 64,6 s |
| 16 | Quart de tour de la came | 4 | | 69,5 s |
| 17 | Tour T4 | 3 | 6 | 74,6 s |
| 18 | Piliers de la porte (les 2 pierres des bouts de la came) | 1 | | 81,8 s |
| 19 | Linteau : la porte est finie | 0 | 23 | 87,4 s |
| 20 | Retour dans la salle du trône | 0 | 10 | 89,7 s |

Un mur vaut 8 points (3 pierres + 5 de bonus), une tour 6 (1 pierre + 5), la
porte 23. Total : 4 murs, 4 tours et la porte font 79 points, plus 10 pour le
retour.

**À 100 s, le robot s'arrête là où il est**, quoi qu'il arrive. S'il est en
retard, il essaie de rentrer juste avant, car le retour vaut 10 points.

Avec une erreur de position de 5 mm (comme avec les caméras), 4 tirages : 89
points à chaque fois, rentré entre 90,3 et 91,8 s.

## Pourquoi ces actions, dans cet ordre

- **Tout charger d'un coup.** Le robot v2 a 5 places pour des piles : 15
  pierres en un seul aller.
- **Du fond vers l'avant** : murs du fond, tours du fond, murs en diagonale.
  Un mur posé trop tôt ferme l'accès à ses voisins.
- **Le quart de tour de la came après B1 et B2** : avant, la pile qui tourne
  taperait les piles avant des côtés. Il se fait en roulant, au-dessus de la
  cour.
- **Un second voyage court** : 4 pierres (une carrière du centre sur la came,
  une pierre sur la face linteau) pour la tour T4 et la porte.
- **La porte en dernier, et de l'intérieur** : elle ferme le château, et le
  robot doit finir dans sa salle du trône.

## Ce qui rend le robot rapide (étape 9, 02/12/2026)

| Avant | Maintenant |
|---|---|
| Le robot allait de point en point, et s'arrêtait pour tourner | Il suit le chemin entier : il ralentit dans les coins sans s'y arrêter, et il tourne en roulant |
| Il s'arrêtait à 10 ou 20 cm du but, puis repartait pour le geste | Il enchaîne sans s'arrêter ; le geste commence dans la fin de l'approche (à 15 mm du but, sous 60 mm/s) |
| Il décidait la suite une fois le geste fini | Il la décide 0,3 s avant la fin du geste, et le recul est le début du chemin suivant |
| Quart de tour de la came à l'arrêt | En roulant, quand la pile reste au-dessus de la cour pendant toute la seconde |
| 60 points seul sur la table (7 constructions) | 89 points en 89,7 s (château complet) |

Les pierres ne sont prises ou lâchées que robot arrêté (moins de 20 mm/s) :
sinon il pousserait celles qu'il vient de lâcher.

## Les marges

| Marge | Valeur | Où |
|---|---|---|
| Chemin, par rapport aux pierres | 30 mm | 10 mm dans un passage étroit |
| Chemin, par rapport à l'adversaire | 40 mm | 32 mm si rien ne passe à 40 |
| Arrêt devant l'adversaire (la garde freine) | 30 mm | |
| Corps du robot, par rapport aux pierres déjà posées, quand il pose | 10 mm | la pile qu'il pose peut toucher ses voisines : les zones se touchent |
| Porte du château, de chaque côté | 8 mm au moins | 30 mm en temps normal |
| Bord de la table | 0 mm | une pile portée peut longer le bord |

Elles se règlent dans `config/jeu.json` (les 3 premières) et en tête de
[partie.py](partie.py).

## Comment le robot choisit sa position

Pour chaque action, le programme :

1. calcule les positions possibles (2 pour une carrière ou un mur, 8 pour une tour) ;
2. élimine celles où quelque chose se touche ;
3. cherche un chemin vers celles qui restent, et prend le plus court trouvé ;
4. finit en ligne droite (100 mm de côté, 200 mm de face), prend ou pose, et
   repart : le recul est le début du chemin suivant.

## Quand le plan ne passe pas

Le robot garde son plan entier en tête. Une action faite le quitte ; les
autres restent dans l'ordre.

| Règle | Pourquoi |
|---|---|
| L'action prévue d'abord ; si elle ne passe pas, la première suivante du plan qui passe | ne pas attendre devant une action bloquée |
| Avant de poser hors de l'ordre prévu, le robot déroule la suite du plan dans sa tête et compte ce que cette pose ferait perdre | une tour posée au mauvais moment faisait perdre la porte |
| Une pose qui fait perdre des points n'est acceptée qu'après 5 s sans rien d'autre ; 12 s si elle coûte plus qu'elle ne rapporte | l'adversaire ne fait peut-être que passer |
| Ces 5 s et 12 s comptent aussi depuis que l'adversaire est immobile | un adversaire garé depuis longtemps ne repartira sans doute pas |
| Avant de prendre une pile : vérifier qu'il pourra encore la poser | plus le robot est chargé, moins il passe |
| Avant de poser : vérifier qu'il pourra ressortir de là, et rentrer si l'adversaire est garé près de notre porte | il s'était enfermé derrière sa propre tour |
| La zone de la porte se pose en dernier, et de l'intérieur | elle ferme le château |
| Une action que l'adversaire gêne : se rapprocher en attendant, jusqu'à 250 mm de lui | être prêt quand il part |
| Rien de possible pendant 8 s : rentrer attendre dans la salle du trône, et y rester tant que l'adversaire n'a pas bougé | le retour vaut 10 points ; sinon il faisait la navette |
| Adversaire collé à nous (moins de 3 cm) : s'écarter de 16 cm, même au milieu d'un recul | sinon aucun chemin ne part de là |
| Adversaire contre la pile à prendre : ne pas la prendre ; après 1 s, autre chose | y mettre la pince, ce serait le toucher |
| Pile entière prise : le robot peut repartir dans n'importe quelle direction | ne pas attendre que l'adversaire libère le recul |
| Position mesurée qui dépasse de la table d'un rien : le robot repart quand même, sans sortir davantage | une pile au ras du bord l'arrêtait 85 s (0 point) |
| Le retour se décide sur le vrai chemin, recalculé toutes les 3 s dans les 30 dernières secondes | un détour peut être long |

Le code : `_decider`, `_choix`, `_suite`, `_perte_plan`, `_essayer`,
`_pourra_deposer`, `_pourra_rentrer`, `_pourra_sortir` et `_degager` dans
[partie.py](partie.py) ; `bord_depart` dans [planificateur.py](planificateur.py).

## Face au robot adverse

| Situation | Réaction |
|---|---|
| Il est sur la table | les chemins gardent 40 mm d'écart, ou 32 mm si ça ne passe pas |
| Il coupe le chemin | le robot cherche un autre passage ; il ne s'arrête que si le nouveau chemin part dans une autre direction |
| Il bloque une action | le robot fait une autre action du plan |
| Rien n'est possible | il se rapproche, puis rentre attendre dans la salle du trône |
| Il est à moins de 30 mm | le robot freine, puis s'écarte |

Moyenne des points sur 102 matchs joués par le simulateur (600 mm/s, 100 s,
erreur de position de 5 mm), avec les mêmes ordres pour l'adversaire à chaque
étape :

| Adversaire | Matchs | Étape 8 | Étape 9 |
|---|---|---|---|
| Aucun | 6 | 60 | 89 |
| Les 3 matchs de Jean | 3 | 35 | 29 |
| Garé de notre côté de la table | 13 | 35 | 47 |
| Vient nous gêner (va et vient devant notre château) | 40 | 35 | 49 |
| Se déplace au hasard sur toute la table | 40 | 40 | 59 |

Pour refaire la mesure : `node simulateur/banc.cjs`.

### Banc gradué, du plus facile au plus dur

100 autres matchs, toujours les mêmes, en 5 niveaux de 20 selon ce que fait
l'adversaire. C'est la mesure à refaire à chaque amélioration
(`node simulateur/banc_niveaux.cjs`, expliqué dans `simulateur/README.md`).
Étape 8 puis étape 9 :

| Niveau | Points | À l'arrêt, dehors | À l'arrêt, à la maison | Rentré (sur 20) |
|---|---|---|---|---|
| 1. il reste chez lui | 60,0 puis 89,0 | 0 s puis 0 s | 0 s puis 0 s | 20 puis 20 |
| 2. il s'avance jusqu'au milieu | 59,7 puis 83,9 | 0 s puis 3 s | 0 s puis 0 s | 20 puis 19 |
| 3. il traverse toute la table | 34,2 puis 53,1 | 19 s puis 17 s | 1 s puis 0 s | 9 puis 14 |
| 4. il vient nous gêner devant notre château | 33,0 puis 47,6 | 24 s puis 26 s | 4 s puis 2 s | 11 puis 12 |
| 5. il se gare dans notre zone | 19,6 puis 35,4 | 32 s puis 42 s | 13 s puis 3 s | 10 puis 2 |
| Les 100 matchs | 41,3 puis 61,8 | 15 s puis 18 s | 3 s puis 1 s | 70 puis 67 |

« À l'arrêt » ne compte que les arrêts de plus de 3 s, par match ; « dehors »
veut dire hors de la salle du trône. Les points montent à tous les niveaux
(88 matchs sur 100 font mieux, 11 font moins bien). Le temps à l'arrêt ne
baisse pas, et le robot attend plus souvent dehors qu'à l'étape 8.

## Limites connues

- **Le robot s'arrête autant qu'à l'étape 8, et plus souvent dehors.** Sur le
  banc gradué, dès que l'adversaire vient de notre côté (niveaux 3 à 5), le
  robot reste arrêté 17 à 45 s par match, comme avant. Mais l'étape 8 rentrait
  attendre dans sa salle du trône ; chargée de 15 pierres, l'étape 9 ne passe
  plus la porte et reste bloquée dehors : 39 matchs sur 100 ont un arrêt de
  plus de 10 s hors de la salle du trône, contre 32. Au niveau 5 (adversaire
  garé dans notre zone), le robot ne rentre que dans 2 matchs sur 20, contre
  10 à l'étape 8.
- **Adversaire garé dans notre porte ou juste devant.** Le robot chargé
  mesure jusqu'à 660 x 560 mm : il ne passe plus. Il pose ce qu'il peut, puis
  il attend, parfois sans pouvoir rentrer. C'est le cas des matchs 1 et 2 de
  Jean (21 et 36 points) et de l'adversaire garé en (900, 1000) ou
  (900, 1300) (21 et 16 points). Les 3 matchs de Jean rapportent moins qu'à
  l'étape 8 (29 contre 35 de moyenne) : le robot charge maintenant 15 pierres
  avant de poser, et il est plus encombrant quand l'adversaire arrive.
  Idée pas encore programmée : poser une pile par terre pour se dégager.
- **Adversaire garé contre notre château, en (900, 700).** Il ne reste que
  des tours à poser, et l'endroit où tourner la came est à 30 mm de lui : le
  robot, vide, attend dans sa salle du trône (34 points). Un essai avec un
  second endroit a donné une tour de plus, mais le robot ne pouvait plus
  rentrer (30 points) : pas gardé.
- **Adversaire qui vient se coller au robot et n'en bouge plus.** Le robot
  s'écarte s'il a la place. Coincé contre une carrière et le bord de la table,
  il attend (1 match du banc sur 80 : 0 point).
- **Chocs avec un adversaire qui roule sans regarder.** Dans les 80 matchs
  avec un adversaire en mouvement : 123 fois il rentre dans notre robot arrêté,
  80 fois dans notre robot qui roule. Notre robot le touche 17 fois par son
  propre mouvement, toujours dans les 5 s qui suivent un choc venu de lui.
- **Pierres frôlées** : 4 dans les 102 matchs (2 en prenant une pile, 2 en
  posant). À chaque fois, la position mesurée était fausse de 13 à 22 mm à cet
  instant, plus que les 5 à 10 mm attendus.
- **Calcul** : sur le PC, une décision prend moins de 0,15 s quand le robot
  suit son plan, et jusqu'à 1,2 s quand il doit le quitter. Pas mesuré sur le
  Pi.
- **Hypothèses à confirmer sur le vrai mécanisme** : 0,6 s pour prendre ou
  poser, 1 s pour le quart de tour de la came, une glissière de linteau qui
  sort de 12 cm.
- **Pierres virtuelles seulement** : le vrai robot ne touche rien. Sa taille dans
  le programme est celle du robot v2 (230 x 340 mm), pas celle du châssis
  plexiglas qui roule aujourd'hui.

## Changer la stratégie

La liste des actions est `VOYAGE`, dans [strategie.py](strategie.py), écrite
pour le jaune (le bleu est son miroir). Après un changement :

[PC], depuis le dossier `localisation_tapis` :

```
python -m scripts.simuler_partie
python -m pytest tests/test_jeu_partie.py tests/test_suivi_chemin.py
```

La première commande affiche les points et le nombre de contacts, et dessine
`donnees/jeu/partie_jaune.png`. Puis reporter le changement dans le simulateur
en ligne : voir [simulateur/README.md](../simulateur/README.md).
