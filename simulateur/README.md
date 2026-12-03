# Simulateur de match en ligne

Page privée : https://claude.ai/artifact/S6o3NBCb53NPeGn2YtN7g7

Notre robot (rouge) joue seul. Tu diriges l'adversaire (violet) : clic pour
l'envoyer à un point, clic glissé pour choisir aussi sa direction.

Quand le robot fait une bêtise : écris-la, « Noter ce moment », puis « Copier
pour Claude » et colle le texte dans la conversation. Le texte contient tes
ordres, donc le match peut être rejoué à l'identique :

```
node simulateur/jouer.cjs rejouer rapport.json
```

| Fichier | Rôle |
|---|---|
| `moteur.js` | traduction en JavaScript de `jeu/` (planification, stratégie, garde) et du régulateur |
| `page.html`, `construire.py` | la page ; `python -m simulateur.construire` l'assemble |
| `jouer.cjs` | joue ou rejoue un match sans page |
| `verifier.py` | compare `moteur.js` au code du robot |
| `banc_niveaux.cjs`, `bancs/` | banc gradué : 100 matchs en 5 niveaux, du plus facile au plus dur, et les résultats gardés pour chaque version |
| `banc_tirages.cjs`, `bancs/tirages/` | le banc gradué joué avec 6 tirages (600 matchs), et la comparaison de deux versions match par match avec son incertitude |
| `arrets.cjs` | pourquoi le robot est arrêté : rejoue les matchs du banc gradué et classe chaque arrêt de plus de 3 s par cause |
| `banc.cjs` | premier banc : 102 matchs par sorte d'adversaire (aucun, garé, au hasard, vient gêner) |
| `retours/` | les matchs de Jean (rejouables), pour vérifier qu'une faille corrigée le reste |

## Banc gradué : y a-t-il un vrai progrès ?

`banc_niveaux.cjs` joue 100 matchs, toujours les mêmes, rangés en 5 niveaux de
20, du plus facile au plus dur. À chaque amélioration, on rejoue les 100 matchs
et on compare niveau par niveau avec la version d'avant.

| Niveau | Ce que fait l'adversaire | Part du match qu'il passe dans notre moitié de table |
|---|---|---|
| 1. reste chez lui | il va et vient dans son tiers de la table (x de 2100 à 2700) | 0 % |
| 2. s'avance jusqu'au milieu | il va et vient dans sa moitié, jusqu'aux carrières du centre (x de 1700 à 2700) | 0 % |
| 3. traverse toute la table | il va partout, un nouvel endroit toutes les 4 à 8 s | 50 % |
| 4. vient nous gêner | après 8 à 28 s, il va et vient devant notre château (x de 800 à 1500) et reste 8 à 22 s à chaque endroit | 65 % |
| 5. se gare dans notre zone | après 5 à 45 s, il vient se garer devant notre porte ou dans notre château et il y reste ; une fois sur deux, il change de place 20 à 40 s plus tard | 70 % |

Dans tous les matchs : 600 mm/s, 100 s, position mesurée à 5 mm près.
L'adversaire roule tout droit, sans regarder. Ses ordres sont tirés au sort par
le banc avec des graines fixes : ils sont les mêmes pour toutes les versions du
robot. Les matchs de Jean (`retours/`, 6 depuis le 03/12/2026) sont rejoués à
la suite, hors total.

[PC] Jouer les 100 matchs avec le code actuel et garder le résultat sous un nom
(une dizaine de minutes) :

```
node simulateur/banc_niveaux.cjs --nom etape12
```

[PC] Comparer avec une version déjà jouée (immédiat) :

```
node simulateur/banc_niveaux.cjs --comparer etape11 etape12
```

Les résultats sont gardés dans `simulateur/bancs/`, un fichier par version.
`--voir etape11` réaffiche un résultat, `-v` ajoute le détail match par match,
`--moteur fichier.js` joue avec une autre version de `moteur.js`.

**Pour décider si un changement est gardé : 6 tirages.** Un match dépend du
tirage de l'erreur de position : sur un seul tirage (100 matchs), la moyenne
bouge toute seule d'un demi-point. `banc_tirages.cjs` joue les mêmes
100 adversaires avec 6 tirages (600 matchs, 16 matchs à la fois, 7 à
10 minutes) et compare deux versions match par match.

[PC] Jouer les 600 matchs avec le code actuel et garder le résultat sous un
nom :

```
node simulateur/banc_tirages.cjs --nom etape13
```

[PC] Comparer avec la version d'avant (immédiat) :

```
node simulateur/banc_tirages.cjs --comparer etape12 etape13
```

Il affiche le tableau par niveau, puis l'écart sur tous les matchs avec son
incertitude, par exemple « points + 1,4 ± 0,2 ». **Règle depuis l'étape 12 :
un changement n'est gardé que si l'écart vaut au moins 2 fois son
incertitude, et qu'aucune autre colonne ne recule.** `-v` liste les matchs qui
changent, `--moteur fichier.js` joue une autre version de `moteur.js`. Les
résultats sont dans `simulateur/bancs/tirages/`. Le tirage 0 est exactement le
banc de `banc_niveaux.cjs`.

Ce que le banc mesure :

| Colonne | Sens |
|---|---|
| points | moyenne des points du niveau |
| à l'arrêt | temps moyen par match où notre robot ne bouge pas, hors de sa salle du trône, en ne comptant que les arrêts de plus de 3 s (prendre ou poser dure moins de 1 s) |
| à la maison | le même temps pour les arrêts dans la salle du trône : le robot y est rentré attendre, ses 10 points de retour sont à l'abri |
| coincé | nombre de matchs avec un arrêt de plus de 10 s hors de la salle du trône |
| rentré | nombre de matchs finis dans la salle du trône |
| touche adv. | notre robot touche l'adversaire par son propre mouvement |
| pierre | notre robot touche une pierre ou le bord |
| choc en roulant | choc alors que les deux robots roulent |
| il nous percute | il rentre dans notre robot arrêté |

### Étape 8 puis étape 9 (02/12/2026)

| Niveau | Points | À l'arrêt, dehors | À l'arrêt, à la maison | Coincé (sur 20) | Rentré (sur 20) |
|---|---|---|---|---|---|
| 1. reste chez lui | 60,0 puis **89,0** | 0 s puis 0 s | 0 s puis 0 s | 0 puis 0 | 20 puis 20 |
| 2. s'avance jusqu'au milieu | 59,7 puis **83,9** | 0 s puis 3 s | 0 s puis 0 s | 0 puis 1 | 20 puis 19 |
| 3. traverse toute la table | 34,2 puis **53,1** | 19 s puis 17 s | 1 s puis 0 s | 9 puis 9 | 9 puis 14 |
| 4. vient nous gêner | 33,0 puis **47,6** | 24 s puis 26 s | 4 s puis 2 s | 12 puis 11 | 11 puis 12 |
| 5. se gare dans notre zone | 19,6 puis **35,4** | 32 s puis 42 s | 13 s puis 3 s | 11 puis 18 | 10 puis 2 |
| **Les 100 matchs** | 41,3 puis **61,8** | 15 s puis 18 s | 3 s puis 1 s | 32 puis 39 | 70 puis 67 |
| Les 3 matchs de Jean | 34,7 puis 29,0 | 7 s puis 50 s | 18 s puis 0 s | 0 puis 3 (sur 3) | 3 puis 0 (sur 3) |

- **Points : mieux à tous les niveaux.** Match par match, l'étape 9 fait mieux
  dans 88 matchs sur 100, pareil dans 1, moins bien dans 11.
- **Temps à l'arrêt : moins bien quand l'adversaire se gare chez nous.** En
  tout (dehors et à la maison), le robot reste arrêté aussi longtemps qu'à
  l'étape 8 : 17 à 45 s par match aux niveaux 3 à 5. Mais l'étape 8 rentrait
  attendre dans sa salle du trône, et l'étape 9 reste bloquée dehors : au
  niveau 5, 32 s puis 42 s par match, 11 matchs coincés puis 18 ; dans les
  3 matchs de Jean, 7 s puis 50 s.
- **Retour à la maison : moins bien au niveau 5** (10 matchs sur 20, puis 2).
  Chargé de 15 pierres, le robot ne passe plus quand l'adversaire est garé
  devant la porte.
- Chocs sur les 100 matchs : notre robot touche l'adversaire 37 fois puis 22,
  chocs en roulant 87 puis 66, l'adversaire nous percute à l'arrêt 88 fois
  puis 89.
- La colonne « pierre » ne se compare pas entre ces deux étapes : le
  simulateur de l'étape 8 comptait un contact à partir de 3 mm, celui de
  l'étape 9 à partir de 10 mm pour la pile que le robot est en train de
  prendre (31 puis 3).

### Étape 9 puis étape 11 (02/12/2026)

Demande de Jean : que le robot ne reste presque jamais arrêté. L'étape 11
ajoute quatre choses :

1. **Poser par terre pour rentrer.** Chargé, le robot ne peut pas rentrer
   (l'adversaire tient la porte, ou ses piles ne passent plus). Quand il reste
   juste le temps de rentrer, il pose par terre ce qui l'empêche de passer, le
   moins de pierres possible, puis il rentre. Ces pierres n'auraient plus rien
   rapporté ; le retour vaut 10 points.
2. **Plusieurs places dans la salle du trône.** Chargé, le robot ne tient pas
   toujours au centre. Il se gare aussi à une place décalée, tant que son
   corps reste tout entier dans la salle.
3. **Rentrer tout de suite à la fin.** Dans les 25 dernières secondes, si rien
   n'est possible, il rentre sans attendre 8 s dehors.
4. **Petits pas pour s'écarter.** Collé à l'adversaire, il essaie 16 cm, puis
   11, 7 et 4 cm.

| Niveau | Points | À l'arrêt, dehors | À l'arrêt, à la maison | Coincé (sur 20) | Rentré (sur 20) |
|---|---|---|---|---|---|
| 1. reste chez lui | 89,0 puis 89,0 | 0 s puis 0 s | 0 s puis 0 s | 0 puis 0 | 20 puis 20 |
| 2. s'avance jusqu'au milieu | 83,9 puis 83,9 | 3 s puis 2 s | 0 s puis 0 s | 1 puis 1 | 19 puis 19 |
| 3. traverse toute la table | 53,1 puis 53,5 | 17 s puis 14 s | 0 s puis 2 s | 9 puis 7 | 14 puis 15 |
| 4. vient nous gêner | 47,6 puis 51,6 | 26 s puis 19 s | 2 s puis 5 s | 11 puis 11 | 12 puis 15 |
| 5. se gare dans notre zone | 35,4 puis 39,0 | 42 s puis 34 s | 3 s puis 3 s | 18 puis 18 | 2 puis **10** |
| **Les 100 matchs** | 61,8 puis 63,4 | 17,6 s puis **13,7 s** | 1,0 s puis 1,8 s | 39 puis 37 | 67 puis **79** |
| Les 3 matchs de Jean | 29,0 puis 30,7 | 50 s puis 35 s | 0 s puis 13 s | 3 puis 2 (sur 3) | 0 puis 1 (sur 3) |

Chaque version a été jouée avec deux tirages de l'erreur de position. Second
tirage (`--graine 1000`) : 61,7 puis 63,0 points, 17,2 puis 13,0 s à l'arrêt
dehors, 40 puis 34 matchs coincés, 70 puis 81 matchs rentrés.

- **Retour à la maison : vrai progrès.** 79 matchs sur 100 au lieu de 67 ; au
  niveau 5, 10 sur 20 au lieu de 2.
- **Temps à l'arrêt dehors : 4 s de moins par match**, sur les deux tirages
  (la mesure bouge toute seule de 0,4 s). Mais il reste 13,7 s par match, et
  au niveau 5 rien n'a changé pour le nombre de matchs coincés : 18 sur 20.
  **La demande de Jean n'est pas atteinte** quand l'adversaire vient se garer
  chez nous.
- **Points : + 1,6 et + 1,3.** C'est moins que les 2 points de la règle
  ci-dessous, mais le même écart sur les deux tirages : 16 matchs font mieux,
  80 pareil, 4 moins bien. Le gain vient surtout des 10 points de retour.
- **Poser par terre est un pari.** Niveau 5, match 14 : le robot pose 2 pierres
  par terre à 74 s, l'adversaire s'en va 1 s plus tard et vient se garer dans
  notre porte. Le robot ne rentre pas, et il n'a plus les pierres de la tour
  qu'il posait à l'étape 9 (36 points puis 30).
- **Chocs** : notre robot touche l'adversaire 22 fois puis 16 (12 puis 18 au
  second tirage) : pas de différence. Chocs en roulant : 66 puis 73 (54 puis
  70) ; trois tirages de l'étape 9 donnaient 66, 54 et 65. Sans doute un peu
  plus, parce que le robot roule davantage.

Ce qui bloque encore, vu match par match au niveau 5 : l'adversaire garé
devant notre porte, quand les carrières qui restent ferment les autres
passages. Même vide, le robot ne passe pas. Deux cas plus rares :
la pile lâchée barrerait son propre chemin (match 2 de Jean), ou le robot est
enfermé dans sa cour et ne peut pas s'écarter de la pile lâchée sans frôler
l'adversaire.

### Étape 11 puis étape 12 (03/12/2026)

Demande de Jean : comparer chaque nouvelle version à la dernière sur le banc
et ne garder que la meilleure ; aller plus vite, de manière plus fluide, être
plus malin ; regarder ce qui n'a pas marché sur le banc et chercher une
solution pour chaque cas.

Chaque essai a joué les 600 matchs (6 tirages) et a été comparé match par
match à la version d'avant. Résultat de ce qui est gardé :

| Niveau | Points | À l'arrêt, dehors | À l'arrêt, à la maison | Coincé (sur 100) | Rentré (sur 100) |
|---|---|---|---|---|---|
| 1. reste chez lui | 89,0 puis 89,0 | 0,0 s puis 0,0 s | 0,0 s puis 0,0 s | 0 puis 0 | 100 puis 100 |
| 2. s'avance jusqu'au milieu | 85,2 puis **87,0** | 0,3 s puis 0,4 s | 0,0 s puis 0,0 s | 1 puis 2 | 99 puis 98 |
| 3. traverse toute la table | 53,4 puis **56,4** | 10,8 s puis 10,9 s | 1,8 s puis 1,9 s | 28 puis 29 | 78 puis 81 |
| 4. vient nous gêner | 51,7 puis **53,8** | 17,6 s puis 17,0 s | 4,8 s puis 4,8 s | 53 puis 53 | 77 puis 78 |
| 5. se gare dans notre zone | 37,6 puis 37,6 | 35,3 s puis 35,3 s | 4,0 s puis 4,0 s | 88 puis 88 | 49 puis 49 |
| **Les 600 matchs** | 63,4 puis **64,8** | 12,8 s puis 12,7 s | 2,1 s puis 2,1 s | 34 puis 34 | 81 puis 81 |
| Les 3 matchs de Jean | 30,7 puis 30,7 | 35 s puis 35 s | 13 s puis 13 s | 2 puis 2 (sur 3) | 1 puis 1 (sur 3) |

Écart sur les 600 matchs comparés un à un : points + 1,4 ± 0,2 ; arrêt
dehors − 0,1 ± 0,1 s ; matchs rentrés + 0,7 ± 0,7 sur 100 ; matchs coincés
+ 0,3 ± 0,5 sur 100. 59 matchs font mieux, 520 pareil, 21 moins bien. Les
6 tirages disent la même chose : 63,4 puis 64,7 ; 63,0 puis 64,5 ; 63,2 puis
64,9 ; 63,5 puis 64,8 ; 63,1 puis 64,4 ; 64,0 puis 65,2.

- **Plus malin : oui, + 1,4 point.** Le gain vient de la porte du château
  (23 points), que le robot ne laisse plus tomber.
- **Plus vite, plus fluide : non.** Le temps à l'arrêt, les matchs coincés et
  les matchs rentrés n'ont pas bougé. Le niveau 5 et les 3 matchs de Jean
  sont exactement pareils. Aucun des essais pour s'arrêter moins n'a fait
  mieux que l'étape 11 sur le banc (tableau ci-dessous).

Ce qui est gardé :

1. **La pierre du linteau se prend ailleurs.** Quand l'adversaire est sur la
   carrière prévue, le robot prend la pierre du haut d'une autre carrière,
   une fois sa came chargée (elle porte les 2 piliers). Avant, il posait les
   piliers seuls : 2 points au lieu de 23.
2. **Les piliers seuls ne ferment plus la porte trop tôt.** Tant qu'il reste
   le temps d'aller chercher la pierre du linteau, les poser sans elle compte
   comme une perte de 21 points. Le temps du détour est compté : aller à la
   carrière, revenir à la porte, 13 s pour les piliers, le demi-tour et le
   linteau, puis le retour.
3. **La porte avant la tour quand le temps manque.** Avec la pierre du
   linteau à bord, la porte (23 points) passe avant la dernière tour
   (6 points) s'il ne reste pas le temps des deux. Le compte : le chemin
   jusqu'à la tour, la pose, 1,5 s, 10 s pour la porte, le retour. Et 3 s de
   plus si l'adversaire roule à moins de 1,2 m de la place d'où la tour se
   pose : elle se pose de dehors, à découvert.
4. **La porte commencée se finit.** À l'heure de rentrer, le robot finit
   d'abord la porte s'il en a le temps (21 points contre 10 pour le retour).
5. **Collé à un adversaire immobile, le robot peut s'en éloigner.** Avant,
   tout chemin qui partait de là était refusé (l'adversaire était déjà plus
   près que la marge). Maintenant, seul un mouvement qui en rapproche est
   refusé.

Les matchs ratés de l'étape 11, rangés par cause, et ce que chaque essai a
donné (écart avec la version d'avant, 600 matchs sauf mention) :

| Cause | Essai | Points | À l'arrêt, dehors | Décision |
|---|---|---|---|---|
| 1. Collé à l'adversaire, le robot ne s'écarte pas | point 5 ci-dessus | + 0,1 ± 0,1 | − 0,1 ± 0,1 s | gardé : rien ne recule (8 matchs mieux, 4 moins bien), mais l'écart est trop petit pour être sûr |
| | chercher un pas d'écart dans plus de directions, en glissant le long des pierres qu'il vient de poser (2 façons) | + 0,1 ± 0,2 | 0,0 ± 0,3 s | rejeté : 51 matchs mieux, 39 moins bien. Il débloque un match (30 puis 54 points) et en bloque un autre (52 puis 13), parce que l'adversaire du banc reste figé contre nous |
| 2. La porte : la pierre du linteau oubliée | points 1, 2 et 4, la porte avant la tour avec 10 s comptées pour la porte, le détour par une autre carrière à tout moment | + 1,0 ± 0,2 | + 0,3 ± 0,1 s | pas gardé tel quel : des points, mais plus d'arrêts et moins de retours (− 1,2 ± 0,7 sur 100) |
| | le détour seulement une fois la came chargée, et 13 s comptées pour la porte | + 0,2 ± 0,1 | − 0,2 ± 0,1 s | gardé : les retours reviennent (+ 1,3 ± 0,5 sur 100) |
| | 13 s avant le détour, mais 10 s une fois devant la porte | − 0,1 ± 0,1 | + 0,2 ± 0,1 s | rejeté : un match perd sa porte à chaque tirage (83 puis 56 points), l'adversaire roulait tout près |
| | la même chose, avec 3 s de plus quand l'adversaire roule à moins de 1,2 m (point 3) | + 0,1 ± 0,0 | 0,0 s | gardé : 13 matchs mieux, aucun moins bien que les 13 s partout |
| | ne pas faire ce détour quand l'adversaire roule à moins de 1,2 m de la carrière visée (essai fait après avoir regardé les 21 matchs qui perdent des points) | − 0,2 ± 0,1 | + 0,1 ± 0,0 s | rejeté : 2 matchs mieux, 7 moins bien |
| 3. Patience avant une pose qui fait perdre des points (5 s) | 2 s, 3 s, 8 s (300 matchs chacun) | − 0,3 ± 0,4 ; + 0,1 ± 0,2 ; − 0,3 ± 0,2 | + 0,5 ; + 0,2 ; + 0,2 s | rejeté |
| 4. Second voyage abandonné trop tôt (5 ou 6 matchs sur 100 finissent à 60 points entre 76 et 88 s) | y repenser dès que l'adversaire bouge pendant le retour ; rentré et vide, ne pas finir le match tant qu'une prise a encore 20 s | 0,0 ± 0,1 | 0,0 ± 0,1 s | rejeté : 6 matchs mieux, 5 moins bien. La tour T4 posée, la came ne peut plus faire son quart de tour dans la cour ; chargé, le robot ne rentre pas si l'adversaire est garé près de la porte. Il a raison d'attendre |
| 5. Une carrière bouche le passage | compté seulement | | | 10 longs arrêts sur 63 : piste pour plus tard |
| 6. Chocs en roulant | rien trouvé de mesurable | | | pas réglé : 70 puis 69 chocs pour 100 matchs |

Ce qui n'est pas réglé :

- **Le robot s'arrête autant qu'à l'étape 11** : 12,7 s par match hors de la
  salle du trône, 34 matchs sur 100 avec un arrêt de plus de 10 s, 88 sur
  100 au niveau 5.
- **Faire la porte d'abord coûte la tour T4.** La tour T4 se pose de dehors ;
  la porte fermée, le robot est dedans. Ces matchs finissent à 83 points au
  lieu de 89 quand tout se serait bien passé, mais à 83 au lieu de 68 ou de
  56 quand l'adversaire vient gêner.
- **Aller chercher la pierre du linteau est un pari.** 21 matchs sur 600
  perdent des points. Niveau 3, match 18 (3 tirages sur 6, 68 puis
  50 points) : à 68 s le robot part chercher la pierre au centre ; à 77 s
  l'adversaire vient se garer devant notre porte et n'en bouge plus. Le
  robot, chargé, reste dehors jusqu'à la fin. À l'étape 11 il était déjà
  rentré dans sa cour à ce moment-là. Niveau 2, match 11 (3 tirages sur 6,
  68 points puis 60, 60 et 50) : à 76 s il va chercher la pierre dans une
  carrière du côté adverse, l'adversaire y roule, le robot s'écarte
  plusieurs fois, le touche une fois et n'a plus le temps de poser.
- **Chocs** pour 100 matchs : notre robot touche l'adversaire 15,5 fois puis
  15,5 ; chocs en roulant 70 puis 69 ; il nous percute à l'arrêt 91 fois
  puis 89. Pas de changement.

Pour information, le match sans adversaire dure 89,3 s. Mesuré dans le
simulateur : avec une accélération de 480 mm/s² au lieu de 400, il durerait
86,9 s ; avec un freinage de 400 mm/s² au lieu de 300, 87,5 s ; avec les
deux, 84,3 s. Ce sont des réglages du vrai robot : à essayer sur la table
avant de les mettre dans le programme.

### Étape 12 puis étape 13 (03/12/2026)

Demande de Jean, à partir de 4 matchs joués dans le simulateur : le robot dit
« aucune action possible : j'attends que l'adversaire bouge » alors qu'il a la
place de faire autre chose. Ses règles : « au pire après 7 secondes en restant
bloqué t'as le droit de lâcher ce que tu portes pour avancer » ; « pourquoi tu
ne prends jamais le tas de pierre au milieu haut, c'est pas interdit ».

Chaque essai a joué les 600 matchs (6 tirages) et a été comparé match par
match à l'étape 12. Résultat de ce qui est gardé :

| Niveau | Points | À l'arrêt, dehors | À l'arrêt, à la maison | Coincé (sur 100) | Rentré (sur 100) |
|---|---|---|---|---|---|
| 1. reste chez lui | 89,0 puis 89,0 | 0,0 s puis 0,0 s | 0,0 s puis 0,0 s | 0 puis 0 | 100 puis 100 |
| 2. s'avance jusqu'au milieu | 87,0 puis 87,0 | 0,4 s puis 0,4 s | 0,0 s puis 0,0 s | 2 puis 2 | 98 puis 98 |
| 3. traverse toute la table | 56,4 puis **57,4** | 10,9 s puis **8,7 s** | 1,9 s puis 2,6 s | 29 puis **24** | 81 puis 85 |
| 4. vient nous gêner | 53,8 puis 53,8 | 17,0 s puis 17,0 s | 4,8 s puis 4,0 s | 53 puis 51 | 78 puis **68** |
| 5. se gare dans notre zone | 37,6 puis **39,6** | 35,3 s puis **31,3 s** | 4,0 s puis 5,3 s | 88 puis **78** | 49 puis 46 |
| **Les 600 matchs** | 64,8 puis **65,4** | 12,7 s puis **11,5 s** | 2,1 s puis 2,4 s | 34 puis **31** | 81 puis 80 |

Écart sur les 600 matchs comparés un à un : points + 0,6 ± 0,2 ; arrêt
dehors − 1,2 ± 0,3 s ; arrêt à la maison + 0,2 ± 0,1 s ; matchs coincés
− 3,3 ± 1,0 sur 100 ; matchs rentrés − 1,7 ± 1,0 sur 100. 53 matchs font
mieux, 523 pareil, 24 moins bien. Les 6 tirages vont dans le même sens :
64,7 puis 65,1 ; 64,5 puis 65,2 ; 64,9 puis 65,2 ; 64,8 puis 65,3 ; 64,4 puis
65,5 ; 65,2 puis 65,9.

- **Moins d'attente : oui, aux niveaux 3 et 5.** 1,2 s d'arrêt de moins par
  match hors de la salle du trône, 3 matchs coincés de moins sur 100. Au
  niveau 5 : 4 s de moins, et 78 matchs coincés sur 100 au lieu de 88.
- **Plus de points : + 0,6**, aux niveaux 3 et 5 (+ 1,0 et + 2,0).
- **Le niveau 4 ne gagne rien, et le robot y rentre moins souvent** : 78 puis
  68 matchs rentrés sur 100. Sur l'ensemble, l'écart des retours
  (− 1,7 ± 1,0) est sous le seuil de 2 fois son incertitude, mais au
  niveau 4 il est net. Voir « pas réglé ».
- **Moins de chocs**, pour 100 matchs : notre robot touche l'adversaire
  15,5 fois puis 13,3 ; chocs en roulant 69 puis 67 ; il nous percute à
  l'arrêt 89 fois puis 85.

Les matchs de Jean, rejoués jusqu'à 100 s avec leurs réglages (les ordres de
l'adversaire restent ceux du rapport) :

| Match | Étape 12 | Étape 13 | Ce qui change |
|---|---|---|---|
| 02/12, match 1 | 26 points, rentré | 26 points, rentré | rien |
| 02/12, match 2 | 36 points, pas rentré | 46 points, rentré | les mêmes zones (D2, B2, B1, T2, T4), et il rentre |
| 02/12, match 3 | 30 points, pas rentré | 44 points, pas rentré | le mur D2 et la tour T2 en plus |
| 03/12, rapport à 73 s | 18 points, rentré | 63 points, rentré | à 39,5 s, bloqué, il pose par terre la pile arrière droite ; puis le mur D2, le mur du fond B1, la pierre du linteau prise au bord bas, la tour T4, les piliers et le linteau ; rentré à 89 s |
| 03/12, rapport à 83 s | 46 points, rentré | 46 points, rentré | rien : voir « pas réglé » |
| 03/12, rapport à 100 s | 36 points, pas rentré | 52 points, rentré | la tour T4 en plus, et il rentre ; toujours ni mur D2 ni porte |

Le rapport à 59 s est arrivé sans ses données : il n'a pas pu être rejoué.
Le vérificateur rejoue ces 6 matchs sans erreur de position : 26, 46, 44, 26,
46 et 48 points. Le match à 73 s tient donc à peu de chose : 63 points avec
les réglages de Jean (erreur de position de 5 mm), 26 sans erreur.

Ce qui est gardé :

1. **Bloqué depuis 7 s, le robot pose par terre ce qui l'empêche d'avancer.**
   Rien de possible depuis 7 s, l'adversaire garé (immobile depuis 2 s), le
   robot à l'arrêt : il cherche le plus petit lot de pierres à lâcher (un
   emplacement, puis deux, puis trois) pour qu'une pose redevienne possible,
   tout de suite ou après 2 actions au plus (une prise, un quart de tour de
   la came). La vraie décision est rejouée à blanc dans le monde d'après le
   lâcher : mêmes places, mêmes marges. S'il n'a pas la place de lâcher là où
   il est, il glisse de 10 à 30 cm en ligne droite. Après le lâcher, le match
   continue normalement.
2. **Ce qu'il ne lâche pas.** Rien dans une zone encore libre (la porte, une
   tour), rien dans la salle du trône. Rien si une pose reste possible et
   laisse autant de points à marquer, y compris la pose que le robot ne
   ferait qu'après 12 s parce qu'elle coûte au plan. Rien pour une pose qui
   l'enfermerait dehors, tant que vide il pourrait encore rentrer.
3. **Un autre point d'approche près d'un adversaire garé.** Le point d'où le
   robot aborde une place était choisi sans regarder l'adversaire. Si la
   dernière ligne droite passe à moins de 3 cm de lui, la même place s'aborde
   de plus près ou de plus loin. Chez Jean : un recul de 10 cm passait à 2 cm
   de l'adversaire, le mur n'était jamais posé ; à 7,5 cm il passe.
4. **Le tas du milieu.** La carrière du centre était gardée pour le second
   voyage. La prise que le plan y prévoit reste maintenant proposée à tout
   moment : bloqué, le robot peut commencer le second voyage par là, quitte à
   vider sa came par terre pour la recharger.
5. **Les pierres des bouts de la came sont pour la porte.** Pierre du linteau
   à bord, en poser une sur une tour (6 points) compte comme une perte de
   21 points. Chez Jean : le linteau pris, puis 2 tours posées, et plus de
   porte.
6. **Poser par terre pour rentrer, à la fin du match :** la même glissade de
   10 à 30 cm quand il n'a pas la place là où il est.

Ce que chaque essai a donné (600 matchs contre l'étape 12, sauf mention) :

| Essai | Points | À l'arrêt, dehors | Rentré (sur 100) | Décision |
|---|---|---|---|---|
| Un autre point d'approche (point 3), que l'adversaire roule ou soit garé, seul | + 0,1 ± 0,2 | + 0,2 ± 0,2 s | − 2,0 ± 0,7 | gardé seulement devant un adversaire garé : sans lui, le match de Jean à 73 s reste à 36 points |
| Points 1, 3, 4 et 6, et la patience ramenée de 12 s à 7 s pour les poses qui coûtent au plan | + 0,6 ± 0,2 | − 1,4 ± 0,3 s | − 1,5 ± 1,1 | rejeté : un match passe de 60 à 16 points (niveau 3, match 4 : une pose qui coûte au plan, faite à 29 s pendant que l'adversaire roulait), et le match de Jean à 73 s restait à 36 points |
| Ne lâcher que 2 emplacements au plus (3 tirages) | 64,6 ; 65,1 ; 64,5 au lieu de 64,7 ; 64,5 ; 64,9 | | | rejeté : un match passe de 44 à 18 points |
| Points 1 à 6, mais le lâcher comparé seulement aux poses qui ne coûtent rien au plan | + 0,5 ± 0,2 | − 1,5 ± 0,3 s | − 1,7 ± 1,0 | remplacé : au niveau 4, bloqué devant sa porte, le robot lâchait à 7 s une pile de mur qu'il aurait posée à 12 s |
| Points 1 à 6 tels qu'écrits plus haut | + 0,6 ± 0,2 | − 1,2 ± 0,3 s | − 1,7 ± 1,0 | **gardé.** Contre la ligne du dessus : + 0,1 ± 0,1 point, mais + 0,3 ± 0,1 s d'arrêt (il attend 12 s au lieu de lâcher à 7 s) ; 16 matchs mieux, 9 moins bien. Choisi pour ne pas jeter une pile qui peut encore être posée |
| En plus : ne rien lâcher dans un carré de 50 cm devant la porte | 6 matchs du niveau 4 : 28, 44, 52, 30, 54, 54 points au lieu de 60, 52, 60, 22, 52, 60 | | | rejeté ; et le match 2 de Jean du 02/12 retombe de 46 à 36 points |

Ce qui n'est pas réglé :

- **Le robot rentre moins souvent au niveau 4** : 78 puis 68 matchs sur 100
  (81 puis 85 au niveau 3, 49 puis 46 au niveau 5, 81 puis 80 sur les 600).
  Sur 600 matchs, 23 retours perdus et 13 gagnés. Dans 10 des 23, le match
  gagne quand même des points (46 puis 50, 40 puis 50) : le robot construit
  plus longtemps, puis l'adversaire vient se garer devant notre porte ; à
  l'étape 12, il n'avait plus rien à faire et attendait déjà dans sa salle du
  trône. Dans les 13 autres il en perd (niveau 4, match 15 : 60 puis 50).
- **Rapport de Jean à 83 s : pareil (46 points).** Le passage devant la porte
  fait 428 mm de large. Le robot a besoin de 382 mm environ, mais le calcul
  de chemin, fait sur une grille, en demande 432. Piste : un calcul de chemin
  plus fin dans les passages étroits.
- **Rapport de Jean à 100 s** : 36 puis 52 points, mais toujours ni mur D2 ni
  porte.
- **« L'adversaire barre mon recul »** : rien de changé. Le robot reste figé
  au milieu d'un recul (niveau 4, match 3, tirage 3000 : 52 points puis 30).
- **Adversaire immobile en (900, 700) : 34 points puis 26.** Le robot
  commence maintenant par la carrière du centre ; son plan passe ensuite, il
  charge sa came, qui ne sert à rien à cet endroit ; avec 2 piles à gauche et
  la came pleine, il n'entre plus dans sa cour pour le mur du fond, et les
  pierres lâchées barreraient son propre chemin. Les 17 autres places
  d'adversaire immobile du vérificateur : 4 font mieux (34 puis 52, 52 puis
  58, 30 puis 60, 54 puis 60 points), les autres pareil.
- **Poser par terre pour avancer est un pari.** Une pile de mur lâchée, c'est
  8 points perdus si l'adversaire s'en va juste après. 24 matchs sur 600
  perdent des points.
- **Temps de calcul : long quand l'adversaire bloque.** Presque tout ce temps
  vérifie, pour chaque pose essayée, que le robot pourra ressortir ensuite :
  une recherche de chemin dans un monde imaginé, jusqu'à 46 par décision ;
  adversaire immobile en (1500, 700), le robot de l'étape 13 se retrouve dans
  une situation où presque rien ne passe. Le banc ne le voit pas : le temps du
  match ne coule pas pendant une décision. Réduit à l'étape 14, voir
  ci-dessous. Les durées notées ici d'abord (9,8 s en Python, 2,9 s dans le
  simulateur) avaient été mesurées sur un PC ralenti, batterie presque vide ;
  PC branché, la même décision prenait 3,4 s en Python.
- **Défaut trouvé pendant cette étape, pas corrigé ici** (il date de
  l'étape 11). L'heure de rentrer passée, le robot annonce « chargé, je ne
  peux pas rentrer : je pose par terre », et ce lâcher est annulé au pas
  suivant (« il faut rentrer : on change de route »), puis relancé chaque
  seconde jusqu'à la fin. La correction tient en une ligne ; essayée sur
  6 matchs qui avaient perdu leur retour, elle n'en change aucun. Autre cas
  vu (niveau 5, match 7) : arrêté au milieu d'un recul que l'adversaire
  barre, le robot prévoit de lâcher au bout de ce recul, qu'il ne peut pas
  finir. Les deux sont à passer au banc à l'étape suivante.
- **Piste pour le niveau 4** : bloqué depuis 7 s devant un adversaire garé,
  faire tout de suite la pose qui coûte au plan quand lâcher ne vaut pas
  mieux, au lieu d'attendre 12 s. Les 6 matchs de Jean restent pareils. Faite
  aussi quand l'adversaire roule, elle redonne le match à 16 points du
  tableau ci-dessus. Pas encore passée au banc.

### Étape 14 (03/12/2026) : les mêmes décisions, calculées plus vite

Avant l'essai sur le Pi : raccourcir les décisions sans en changer une seule.
Il n'y a pas de tableau avant et après par niveau, il serait le même à la
virgule près : le banc de 6 tirages rejoué avec le nouveau `moteur.js` donne
**636 matchs identiques à ceux de l'étape 13, un par un** (les 600 du banc et
les 6 matchs de Jean à chaque tirage). La référence du banc reste donc
`bancs/tirages/etape13_g*.json`.

Ce qui change dans `moteur.js` : `planifier` garde chaque réponse, rangée
sous tout ce dont elle dépend sans rien arrondir (pièces du robot, obstacles,
adversaire quand la recherche en tient compte, départ, buts, marges,
options), et ne refait pas une recherche déjà faite. La recherche elle-même
est dans `chercher`. Dans un match où l'adversaire bloque, 262 demandes de
chemin n'en font que 75 différentes. Le code Python reçoit la même réserve et
deux accélérations de plus (lignes droites sans espoir, carte des places
libres), expliquées dans `jeu/README.md` avec toutes les durées.

Décision la plus longue du match, adversaire immobile, PC branché, étape 13
puis étape 14 :

| Adversaire en | Simulateur (JavaScript) | Robot (Python) |
|---|---|---|
| (1500, 700) | 1,5 s puis **0,35 s** | 3,4 s puis **0,5 s** |
| (1200, 700) | 0,71 s puis 0,67 s | 1,6 s puis 0,8 s |
| (900, 1300) | 0,65 s puis 0,65 s | 1,9 s puis 1,1 s |
| (900, 700) | 0,83 s puis 0,59 s | 1,7 s puis 1,3 s |
| (1200, 1300) | 0,37 s puis 0,40 s | 1,05 s puis 0,98 s |

Une mesure par case : un écart de moins de 10 % ne veut rien dire. Les pics
venaient des questions répétées, ils ont disparu. Ce qui reste, autour d'une
seconde en Python, ce sont des questions nouvelles : choisir où se placer
parmi plusieurs centaines de positions, chercher quoi poser par terre. Le
Pi 5 calcule à peu près aussi vite que ce PC (mesure du 03/12 à l'étape 13 :
3,9 s contre 3,8 s) ; l'étape 14 n'y est pas encore mesurée.

Ces durées dépendent de l'état du PC : sur batterie presque vide, le même
calcul est 3 fois plus lent. Pour comparer deux versions, les mesurer l'une
après l'autre, PC branché, sans rien d'autre qui tourne.

### De combien une moyenne bouge toute seule

Un match dépend du tirage de l'erreur de position : le même code, rejoué avec
un autre tirage (`--graine 1000`, `--graine 2000`), ne donne pas exactement les
mêmes points. Mesuré sur l'étape 9, 3 tirages :

| Niveau | Points des 3 tirages |
|---|---|
| 1 | 89,0 / 89,0 / 89,0 |
| 2 | 83,9 / 84,8 / 85,8 |
| 3 | 53,1 / 48,6 / 51,5 |
| 4 | 47,6 / 53,2 / 46,2 |
| 5 | 35,4 / 32,6 / 36,0 |
| Les 100 matchs | 61,8 / 61,7 / 61,7 |

Le temps à l'arrêt hors de la salle du trône a donné 17,6 / 17,2 / 16,9 s sur
les 100 matchs (39 / 40 / 38 matchs coincés), mais 25,9 / 20,3 / 28,2 s sur le
seul niveau 4. Le nombre de fois où notre robot touche l'adversaire :
22 / 12 / 24.

Sur un seul tirage : sur un seul niveau, un écart de moins de 7 points ou de
moins de 8 s à l'arrêt ne prouve rien ; sur les 100 matchs, il faut plus de
2 points ou plus de 1 s à l'arrêt. C'est trop grossier pour choisir entre
deux réglages. Depuis l'étape 12, les décisions se prennent sur 6 tirages
comparés match par match (`banc_tirages.cjs`, plus haut) : un écart de
0,4 point ou de 0,3 s à l'arrêt se voit.

### Pourquoi le robot est-il arrêté ?

`arrets.cjs` rejoue les matchs des niveaux 3 à 5 et range chaque arrêt de plus
de 3 s d'après ce que le robot disait à ce moment-là.

[PC] Le temps arrêté par cause (4 à 5 minutes) :

```
node simulateur/arrets.cjs
```

[PC] Un niveau, avec la liste des arrêts de chaque match (où est le robot, ce
qu'il porte, où est l'adversaire) :

```
node simulateur/arrets.cjs --niveau 5 -v
```

[PC] Un seul match, avec le journal du robot (ici le niveau 5, match 7) :

```
node simulateur/arrets.cjs --match 5 7
```

Sur les 60 matchs des niveaux 3 à 5, arrêts dehors et à la maison ensemble
(1796 s à l'étape 9, 1520 s à l'étape 11) :

| Ce que dit le robot | Étape 9 | Étape 11 | Ce qui se passe |
|---|---|---|---|
| « aucune action possible » | 1591 s | 1336 s | l'adversaire est garé sur ce qui reste à construire, ou collé au robot ; à l'étape 9, chargé, le robot ne passait pas non plus la porte pour rentrer |
| « l'adversaire barre mon recul » | 166 s | 152 s | après une pose, le robot doit reculer, et l'adversaire est juste derrière, souvent collé à lui |
| il s'écarte de l'adversaire | 28 s | 28 s | |
| évitement | 11 s | 4 s | |

Défaut connu du simulateur : après un contact, l'adversaire reste collé à
notre robot même quand on lui donne un nouvel ordre (pour repartir il doit
tourner, et son coin toucherait notre robot : le simulateur le laisse sur
place). Un essai où il glisse le long de notre robot donne 1 point de plus et
1 s d'arrêt de moins, à l'étape 8 comme à l'étape 9. Les comparaisons entre
versions ne changent pas, donc le banc n'a pas été modifié.

À l'étape 12, autre essai : un adversaire qui recule de 15 cm après 1,5 s de
contact, comme un robot qui a une détection d'obstacle. Avec le même code du
robot, sur 300 matchs : 64,7 puis 65,8 points (+ 1,1 ± 0,3), 12,9 puis 10,4 s
à l'arrêt dehors (− 2,5 ± 0,5), 81 puis 84 % de matchs rentrés, 36 puis 31 %
de matchs coincés. Le gain de l'étape 12 y est le même (64,5 puis 65,8
points). **Une partie du temps à l'arrêt mesuré vient donc de cet adversaire
figé, pas de notre robot.** Ce banc n'est pas dans le dépôt : c'est à Jean de
dire lequel ressemble le plus aux vrais adversaires. Le changer décale tous
les chiffres, il faudra alors rejouer l'étape 12 dessus pour repartir d'une
base propre.

Le banc joue avec `moteur.js`. Le code Python du robot prend les mêmes
décisions tant que la comparaison ci-dessous passe.

## Tenir `moteur.js` à jour

**À chaque changement de `jeu/`, reporter le changement dans `moteur.js`** puis
lancer la comparaison :

```
python -m simulateur.verifier --court
python -m simulateur.verifier
```

La première joue 7 matchs (2 à 3 minutes), la seconde 41 (35 minutes à
l'étape 13 ; 5 minutes depuis l'étape 14, PC branché : 290 s mesurées). Le
03/12/2026, à la fin de l'étape 13 puis de l'étape 14 : **mêmes gestes et
mêmes points dans 41 matchs sur 41**, dont les 6 matchs de Jean, et des cartes
de cases libres identiques. Les pierres posées par terre, pour rentrer ou pour avancer,
comptent comme un geste. Trois matchs ajoutés à l'étape 12 : la pierre du
linteau prise dans une autre carrière, la porte posée avant la tour, le second
voyage retardé. Trois à l'étape 13 : les matchs de Jean du 03/12.

Pour que les deux programmes choisissent le même chemin, les coûts de chemin
sont des multiples exacts de 1/1024 mm dans les deux. Sans cela, deux chemins
de même longueur étaient départagés par le dernier chiffre d'une addition, qui
n'est pas le même en JavaScript et en Python.

Différences avec le vrai robot : pas de caméras (seulement une erreur de
position de ± 5 mm), pas de glissement des roues, calculs instantanés, et notre
robot connaît toujours la position exacte de l'adversaire.

Le glissement compte : le 03/12/2026, le vrai robot ne faisait que 79 % du
crabe demandé et posait le mur D2 à 70 s, contre 56 s ici. La même partie
jouée en Python avec un robot qui glisse autant le pose à 62,3 s : 6,5 s
des 14 s d'écart viennent de là. Depuis l'étape 15, la calibration mesure ce
glissement et le Pi le corrige (`facteur_crabe`, voir le `README.md` du
dossier `localisation_tapis`) ; avec la correction, la même partie pose D2 à
56,1 s.
