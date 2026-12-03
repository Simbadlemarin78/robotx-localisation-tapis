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
| La pierre du linteau : si l'adversaire est sur la carrière prévue, le robot la prend dans une autre, une fois sa came chargée | sans elle, la porte vaut 2 points au lieu de 23 |
| Les piliers sans la pierre du linteau comptent comme une perte de 21 points tant qu'il reste le temps d'aller la chercher (le détour, 13 s pour la porte, le retour) | ils fermaient la porte pour 2 points |
| Pierre du linteau à bord et temps compté : la porte (23 points) avant la dernière tour (6 points). Le compte : le chemin jusqu'à la tour, la pose, 1,5 s, 10 s pour la porte, le retour ; 3 s de plus si l'adversaire roule à moins de 1,2 m de la place de la tour | la tour se pose de dehors, à découvert : gêné là, le robot perdait la porte |
| La porte commencée se finit avant de rentrer, s'il en reste le temps | 21 points contre 10 pour le retour |
| Adversaire immobile, déjà plus près que la marge : seul un mouvement qui en rapproche est refusé | tout chemin qui partait de là était refusé, et le robot attendait qu'il parte |
| Une action que l'adversaire gêne : se rapprocher en attendant, jusqu'à 250 mm de lui | être prêt quand il part |
| Rien de possible pendant 8 s : rentrer attendre dans la salle du trône, et y rester tant que l'adversaire n'a pas bougé ; dans les 25 dernières secondes, rentrer tout de suite | le retour vaut 10 points ; sinon il faisait la navette |
| Pour rentrer : le centre de la salle du trône, ou une place décalée de 5 ou 10 cm où le corps du robot tient tout entier | chargé, il ne tenait pas toujours au centre, et finissait à moitié rentré (5 points) |
| Chargé, il ne peut pas rentrer, mais vide il passerait : quand il reste juste le temps (lâchers et chemin comptés, plus 3 s), poser par terre ce qui l'empêche de passer, le moins de pierres possible, puis rentrer | ces pierres ne rapporteraient plus rien ; le retour vaut 10 points |
| Une pierre posée par terre ne doit pas faire baisser le score ; le robot s'en écarte comme après une pose | tombée dans une zone déjà construite, elle pouvait défaire une porte |
| Bloqué depuis 7 s (rien de possible, adversaire garé) : poser par terre ce qui empêche d'avancer, un emplacement à la fois, le moins de pierres possible, seulement si une pose redevient possible ensuite (tout de suite, ou après 2 actions au plus : une prise, un quart de tour de la came). La décision est rejouée à blanc avant de lâcher | règle de Jean (03/12/2026) : chargé d'une pile de trop, le robot attendait jusqu'à la fin alors qu'il avait la place d'en poser d'autres |
| Une pile posée par terre pour avancer ne prend aucune zone libre et ne tombe pas dans la salle du trône ; sans place là où il est, le robot glisse de 10 à 30 cm en ligne droite pour la poser à côté | elle fermerait la porte, condamnerait une tour ou empêcherait de rentrer en entier |
| Le robot ne lâche rien si une pose reste possible et laisse autant de points à marquer, même celle qu'il ne ferait qu'après 12 s parce qu'elle coûte au plan | au banc, il lâchait à 7 s une pile de mur qu'il aurait posée à 12 s : 8 points perdus |
| Le robot ne lâche pas une pile pour une pose qui l'enfermerait dehors, tant que vide il pourrait encore rentrer | 8 points de mur gagnés, les 10 du retour perdus |
| Poser par terre pour rentrer, à la fin du match : la même glissade de 10 à 30 cm quand il n'a pas la place là où il est | sans place sur le côté, il restait dehors |
| Point d'approche d'une place trop près de l'adversaire garé (moins de 3 cm) : la même place s'aborde de plus près ou de plus loin. Pas quand il roule | un recul de 10 cm passait à 2 cm de lui, et le mur n'était jamais posé |
| La prise que le plan prévoit dans une carrière reste proposée même avant la fin du premier voyage | bloqué, le robot peut commencer le second voyage par les pierres du milieu |
| Pierre du linteau à bord : les 2 pierres des bouts de la came sont pour les piliers. En poser une sur une tour compte comme une perte de 21 points | le linteau pris, puis 2 tours posées, et plus de porte |
| Adversaire collé à nous (moins de 3 cm) : s'écarter de 16 cm, sinon de 11, 7 ou 4 cm, même au milieu d'un recul | sinon aucun chemin ne part de là |
| Adversaire contre la pile à prendre : ne pas la prendre ; après 1 s, autre chose | y mettre la pince, ce serait le toucher |
| Pile entière prise : le robot peut repartir dans n'importe quelle direction | ne pas attendre que l'adversaire libère le recul |
| Position mesurée qui dépasse de la table d'un rien : le robot repart quand même, sans sortir davantage | une pile au ras du bord l'arrêtait 85 s (0 point) |
| Le retour se décide sur le vrai chemin, recalculé toutes les 3 s dans les 30 dernières secondes | un détour peut être long |

Le code : `_decider`, `_choix`, `_suite`, `_perte_plan`, `_essayer`,
`_pourra_deposer`, `_pourra_rentrer`, `_pourra_sortir`, `_degager`,
`_delester`, `_lacher`, `_lacher_pour_avancer`, `_ou_lacher`, `_avancerait`,
`_rentre_vide`, `_autre_approche`, `_rentrerait`, `_porte_dabord`,
`_porte_avant_retour`, `_finir_porte` et `_barre` dans
[partie.py](partie.py) ;
`poses_retour` dans [strategie.py](strategie.py) ; `bord_depart` dans
[planificateur.py](planificateur.py).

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

Étape 9 puis étape 11 (poser par terre pour rentrer, plusieurs places dans la
salle du trône, retour immédiat à la fin, petits pas pour s'écarter) :

| Niveau | Points | À l'arrêt, dehors | À l'arrêt, à la maison | Rentré (sur 20) |
|---|---|---|---|---|
| 1. il reste chez lui | 89,0 puis 89,0 | 0 s puis 0 s | 0 s puis 0 s | 20 puis 20 |
| 2. il s'avance jusqu'au milieu | 83,9 puis 83,9 | 3 s puis 2 s | 0 s puis 0 s | 19 puis 19 |
| 3. il traverse toute la table | 53,1 puis 53,5 | 17 s puis 14 s | 0 s puis 2 s | 14 puis 15 |
| 4. il vient nous gêner devant notre château | 47,6 puis 51,6 | 26 s puis 19 s | 2 s puis 5 s | 12 puis 15 |
| 5. il se gare dans notre zone | 35,4 puis 39,0 | 42 s puis 34 s | 3 s puis 3 s | 2 puis 10 |
| Les 100 matchs | 61,8 puis 63,4 | 17,6 s puis 13,7 s | 1,0 s puis 1,8 s | 67 puis 79 |

Le robot rentre plus souvent (79 matchs sur 100 au lieu de 67) et attend 4 s
de moins dehors par match. Les points bougent peu (+ 1,6). Le détail, le
second tirage et ce qui bloque encore sont dans `simulateur/README.md`.

Étape 11 puis étape 12 (la porte du château n'est plus laissée de côté).
Depuis l'étape 12, chaque version joue les 100 adversaires avec 6 tirages de
l'erreur de position, soit 600 matchs (`node simulateur/banc_tirages.cjs`) ;
c'est pourquoi les chiffres de l'étape 11 diffèrent un peu de ceux du tableau
du dessus :

| Niveau | Points | À l'arrêt, dehors | À l'arrêt, à la maison | Rentré (sur 100) |
|---|---|---|---|---|
| 1. il reste chez lui | 89,0 puis 89,0 | 0,0 s puis 0,0 s | 0,0 s puis 0,0 s | 100 puis 100 |
| 2. il s'avance jusqu'au milieu | 85,2 puis 87,0 | 0,3 s puis 0,4 s | 0,0 s puis 0,0 s | 99 puis 98 |
| 3. il traverse toute la table | 53,4 puis 56,4 | 10,8 s puis 10,9 s | 1,8 s puis 1,9 s | 78 puis 81 |
| 4. il vient nous gêner devant notre château | 51,7 puis 53,8 | 17,6 s puis 17,0 s | 4,8 s puis 4,8 s | 77 puis 78 |
| 5. il se gare dans notre zone | 37,6 puis 37,6 | 35,3 s puis 35,3 s | 4,0 s puis 4,0 s | 49 puis 49 |
| Les 600 matchs | 63,4 puis 64,8 | 12,8 s puis 12,7 s | 2,1 s puis 2,1 s | 81 puis 81 |

Les points montent aux niveaux 2, 3 et 4 (+ 1,4 ± 0,2 sur l'ensemble ;
59 matchs font mieux, 21 moins bien). Le temps à l'arrêt et les retours ne
bougent pas : le robot est plus malin, il n'est ni plus rapide ni plus fluide.
Les essais rejetés et ce qui bloque encore sont dans `simulateur/README.md`.

Étape 12 puis étape 13 (bloqué depuis 7 s, le robot pose par terre ce qui
l'empêche d'avancer ; demande de Jean après 4 matchs du simulateur où le robot
attendait alors qu'il avait la place) :

| Niveau | Points | À l'arrêt, dehors | À l'arrêt, à la maison | Rentré (sur 100) |
|---|---|---|---|---|
| 1. il reste chez lui | 89,0 puis 89,0 | 0,0 s puis 0,0 s | 0,0 s puis 0,0 s | 100 puis 100 |
| 2. il s'avance jusqu'au milieu | 87,0 puis 87,0 | 0,4 s puis 0,4 s | 0,0 s puis 0,0 s | 98 puis 98 |
| 3. il traverse toute la table | 56,4 puis 57,4 | 10,9 s puis 8,7 s | 1,9 s puis 2,6 s | 81 puis 85 |
| 4. il vient nous gêner devant notre château | 53,8 puis 53,8 | 17,0 s puis 17,0 s | 4,8 s puis 4,0 s | 78 puis 68 |
| 5. il se gare dans notre zone | 37,6 puis 39,6 | 35,3 s puis 31,3 s | 4,0 s puis 5,3 s | 49 puis 46 |
| Les 600 matchs | 64,8 puis 65,4 | 12,7 s puis 11,5 s | 2,1 s puis 2,4 s | 81 puis 80 |

Le robot attend moins dehors (− 1,2 ± 0,3 s par match) et marque un peu plus
(+ 0,6 ± 0,2 point), aux niveaux 3 et 5 ; 53 matchs font mieux, 24 moins bien.
Le niveau 4 ne gagne rien et le robot y rentre moins souvent (78 puis
68 matchs sur 100) : il travaille plus longtemps dehors, et l'adversaire vient
se garer devant notre porte avant qu'il rentre. Les 6 matchs de Jean : 26, 36,
30, 18, 46 et 36 points, puis 26, 46, 44, 63, 46 et 52. Le détail et les
essais rejetés sont dans `simulateur/README.md`.

## Temps de calcul (étape 14, 03/12/2026)

Sur le vrai robot, la partie décide dans un fil à part (`Partie.boucle`). Mais
Python ne fait avancer qu'un fil à la fois : une décision longue ralentit
aussi la localisation et l'asservissement. L'étape 14 raccourcit les décisions
**sans en changer une seule**.

Le temps partait dans des répétitions. Dans un match où l'adversaire bloque
(immobile en (1500, 700)), le planificateur reçoit 262 demandes de chemin,
dont 75 différentes seulement : `_pourra_sortir` repose à chaque décision les
mêmes questions sur les mêmes mondes imaginés (98 demandes, 7 différentes).

Trois changements, tous dans `planificateur.py` :

1. **Une recherche déjà faite n'est pas refaite.** `planifier` range chaque
   réponse sous tout ce dont elle dépend, sans rien arrondir : les pièces du
   robot (donc la pile portée), les obstacles, l'adversaire quand la recherche
   en tient compte, le départ, les buts, les marges et les options. Si un seul
   chiffre change, même de 0,1 mm, la recherche est refaite. La recherche
   elle-même est dans `_chercher`. `moteur.js` fait pareil (`chercher`). La
   réserve est vidée quand elle atteint 4000 réponses.
2. **Les lignes droites sans espoir partent d'un coup.** Les chaînes directes
   sont essayées de la moins chère à la plus chère, et la première libre
   gagne : c'est le choix d'avant. Après 4 essais ratés, quand il y a au moins
   16 chaînes, `_sans_espoir` regarde une pose sur cinq de toutes celles qui
   restent, en un seul calcul, et écarte celles qui en ont une d'occupée.
3. **La carte des places libres** (`_colorier`) est calculée pour les 48 caps
   en un seul calcul, et seulement sur les lignes de la grille que chaque
   obstacle peut toucher.

Durées sur le PC, branché et au calme, étape 13 puis étape 14, adversaire
immobile (`python -m scripts.simuler_partie --adversaire X Y 0`) :

| Match simulé | Décision la plus longue | Toutes les décisions du match | Décisions de plus de 0,5 s |
|---|---|---|---|
| Adversaire en (1500, 700) | 3,4 s puis **0,5 s** | 14,3 s puis 4,6 s | 5 puis 0 |
| Le même, 5 mm d'erreur de position | 3,8 s puis **0,6 s** | 26,3 s puis 3,8 s | 9 puis 1 |
| Adversaire en (1200, 700) | 1,6 s puis 0,8 s | 7,9 s puis 5,1 s | 6 puis 2 |
| Adversaire en (900, 1300) | 1,9 s puis 1,1 s | 7,5 s puis 3,9 s | 3 puis 1 |
| Adversaire en (900, 700) | 1,7 s puis 1,3 s | 7,6 s puis 5,3 s | 3 puis 2 |
| Adversaire en (1200, 1300) | 1,05 s puis 0,98 s | 4,8 s puis 4,1 s | 3 puis 3 |
| Sans adversaire | 0,18 s puis 0,08 s | 0,5 s puis 0,4 s | 0 puis 0 |

Les pics de 2 à 4 s ont disparu : ils venaient des questions répétées. Ce qui
reste, autour d'une seconde, ce sont des questions vraiment nouvelles :

- choisir où se placer parmi plusieurs centaines de positions (`_poses`,
  `_approche`) : 0,2 à 0,6 s dans les décisions les plus longues ;
- chercher quoi poser par terre pour avancer (`_lacher_pour_avancer`) :
  environ 1 s et 70 à 90 demandes de chemin, une fois par blocage ;
- une recherche de chemin jamais vue : 1 ms quand une ligne droite suffit,
  70 ms quand il faut contourner, 20 ms quand il n'y a pas de chemin (6, 160
  et 69 ms à l'étape 13).

**Ces durées dépendent de l'état du PC.** Sur batterie presque vide, le même
calcul est 3 fois plus lent : les 9,8 s notés à l'étape 13 venaient de là
(PC branché, la même décision prenait 3,4 s). Pour comparer deux versions,
les mesurer l'une après l'autre, PC branché, sans rien d'autre qui tourne.

**Sur le Pi 5** (mesure du 03/12, version de l'étape 13, commande
ci-dessous) : 3,9 s pour la décision la plus longue, et 0,18 s sans
adversaire. Ce PC affiche 3,8 s et 0,18 s : le Pi 5 calcule donc à peu près
aussi vite que ce PC, et les durées du tableau devraient valoir pour lui.
L'étape 14 n'y est pas encore mesurée. Pas mesuré non plus pendant un vrai
match, où les caméras et la localisation tournent en même temps. La commande
ne fait pas bouger le robot (simulation pure, pas de port série) ; la ligne
« Durée simulée » donne la décision la plus longue :

```
[Pi] python3 -m scripts.simuler_partie --adversaire 1500 700 0
```

Sur le PC, elle affiche 546 ms à l'étape 14 et 3 791 ms à l'étape 13 (elle
compte tout le pas de calcul, un peu plus que la décision seule du tableau).

Comment savoir que rien n'a changé dans le jeu :

- le banc de 6 tirages (600 matchs, plus les 6 matchs de Jean à chaque
  tirage) rejoué avec le nouveau `moteur.js` donne 636 matchs identiques à
  ceux de l'étape 13, un par un ;
- `python -m simulateur.verifier` : mêmes gestes et mêmes points dans
  41 matchs sur 41 entre Python et JavaScript ;
- 582 recherches de chemin enregistrées pendant des matchs de l'étape 13,
  rejouées avec le nouveau planificateur : 582 réponses identiques, en
  14,7 s au lieu de 38,8 s ;
- 160 cartes des places libres identiques case par case ; 28 779 lignes
  droites, dont 23 422 écartées par `_sans_espoir`, aucune à tort ;
- 3 tests de plus dans `tests/test_jeu_moteur.py`.

## Limites connues

- **Le robot s'arrête encore quand l'adversaire vient de notre côté.** Sur le
  banc gradué (étape 13, 600 matchs), il reste arrêté hors de sa salle du
  trône 9 s par match au niveau 3, 17 s au niveau 4, 31 s au niveau 5 ;
  31 matchs sur 100 ont un arrêt de plus de 10 s dehors, et 78 sur 100 au
  niveau 5 (étape 12 : 11, 17 et 35 s ; 34 et 88 matchs). Presque tout ce temps, le robot dit
  « aucune action possible » : l'adversaire est garé sur ce qui reste à
  construire ou devant notre porte. Une partie de ce temps vient du banc :
  son adversaire reste figé contre notre robot après un contact. Avec un
  adversaire qui recule, le même code s'arrête 10,4 s par match au lieu de
  12,9 (voir `simulateur/README.md`).
- **Faire la porte d'abord coûte la tour T4.** La tour T4 se pose de dehors ;
  la porte fermée, le robot est dedans. Quand le temps est compté, le match
  finit à 83 points au lieu de 89 (retard de 8 s devant une tour : 83 points,
  rentré à 93,5 s).
- **Aller chercher la pierre du linteau est un pari.** Sur le banc, 21 matchs
  sur 600 perdent des points à l'étape 12 : le robot part chercher la pierre,
  l'adversaire vient se garer devant notre porte ou roule dans la carrière
  visée, et le robot ne pose plus rien ou ne rentre pas (68 points puis 50).
  59 matchs en gagnent.
- **Le robot rentre moins souvent au niveau 4 depuis l'étape 13** (78 puis
  68 matchs sur 100). Sur les 600 matchs, 23 retours perdus et 13 gagnés ;
  dans 10 des 23, le match gagne quand même des points. Le robot construit
  plus longtemps au lieu d'attendre dans sa salle du trône, et l'adversaire
  vient se garer devant notre porte.
- **Poser par terre pour avancer est un pari.** Une pile de mur lâchée, c'est
  8 points perdus si l'adversaire s'en va juste après (24 matchs sur 600
  perdent des points à l'étape 13, 53 en gagnent).
- **Passage étroit devant la porte.** Le calcul de chemin se fait sur une
  grille : dans un passage de 428 mm, où le robot (382 mm environ) passerait,
  il ne trouve pas de chemin (il lui faut 432 mm). Match de Jean du 03/12,
  rapport à 83 s : 46 points, pareil qu'à l'étape 12.
- **Lâcher de fin de match annoncé puis annulé** (défaut de l'étape 11,
  trouvé à l'étape 13, pas encore corrigé). L'heure de rentrer passée, le
  lâcher « pour rentrer » fait sur place est annulé au pas suivant et relancé
  chaque seconde jusqu'à la fin. De même, arrêté au milieu d'un recul que
  l'adversaire barre, le robot prévoit de lâcher au bout de ce recul, qu'il ne
  peut pas finir.
- **Adversaire garé dans notre porte ou juste devant.** Le robot chargé
  mesure jusqu'à 660 x 560 mm : il ne passe plus. Il pose ce qu'il peut, il
  attend, et à la fin il pose par terre ce qui l'empêche de rentrer. Cela ne
  suffit pas dans trois cas : même vide il ne passe pas (l'adversaire devant
  la porte, et les carrières qui restent ferment les autres passages) ; la pile lâchée barrerait son propre chemin (match 2 de Jean) ;
  enfermé dans sa cour, il ne peut pas s'écarter de la pile lâchée sans
  frôler l'adversaire. Les 3 matchs de Jean du 02/12 : 26 points (rentré), 46
  (rentré) et 44 (pas rentré) à l'étape 13, contre 26, 36 et 30 à l'étape 12 :
  le robot charge 15 pierres avant de poser, et il est plus encombrant quand
  l'adversaire arrive. Adversaire garé en (900, 1000) ou (900, 1300) :
  26 points, rentré.
- **Poser par terre est un pari.** Le robot le fait au dernier moment, mais si
  l'adversaire s'en va juste après, ces pierres sont perdues (1 match du banc
  gradué : 36 points à l'étape 9, 30 à l'étape 11).
- **Adversaire garé contre notre château, en (900, 700) : 26 points à
  l'étape 13, 34 à l'étape 12.** Bloqué, le robot commence maintenant par la
  carrière du centre ; son plan passe ensuite, il charge sa came, qui ne sert
  à rien à cet endroit (l'endroit où la tourner est à 30 mm de l'adversaire) ;
  avec 2 piles à gauche et la came pleine, il n'entre plus dans sa cour pour
  le mur du fond, et les pierres lâchées barreraient son propre chemin. C'est
  la seule des 18 places d'adversaire immobile du vérificateur qui perd des
  points ; 4 en gagnent (34 puis 52, 52 puis 58, 30 puis 60, 54 puis 60).
- **Adversaire qui vient se coller au robot et n'en bouge plus.** Le robot
  s'écarte s'il a la place. Coincé contre une carrière et le bord de la table,
  il attend (1 match du banc sur 80 : 0 point).
- **Chocs avec un adversaire qui roule sans regarder.** Dans les 80 matchs
  avec un adversaire en mouvement : 123 fois il rentre dans notre robot arrêté,
  80 fois dans notre robot qui roule. Notre robot le touche 17 fois par son
  propre mouvement, toujours dans les 5 s qui suivent un choc venu de lui.
  Sur le banc gradué (étape 12, pour 100 matchs) : 89, 69 et 15 fois, comme à
  l'étape 11. Rien de mesurable n'a été trouvé pour les réduire.
- **Pierres frôlées** : 4 dans les 102 matchs (2 en prenant une pile, 2 en
  posant). À chaque fois, la position mesurée était fausse de 13 à 22 mm à cet
  instant, plus que les 5 à 10 mm attendus.
- **Temps de calcul : encore environ 1 s quand l'adversaire bloque.** Sur
  le PC, après l'étape 14, une décision prend moins de 0,1 s quand le robot
  suit son plan. Quand l'adversaire le bloque, la plus longue du match prend
  0,5 à 1,3 s (1 à 3,8 s à l'étape 13). Le Pi 5 calcule à peu près aussi vite
  que ce PC (3,9 s contre 3,8 s à l'étape 13) ; l'étape 14 n'y est pas encore
  mesurée, ni aucune version pendant un vrai match. Ce qui reste long et la
  commande de mesure sont dans « Temps de calcul » plus haut.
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
