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
robot. Les 3 matchs de Jean (`retours/`) sont rejoués à la suite, hors total.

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

Règle pratique : sur un seul niveau, un écart de moins de 7 points ou de moins
de 8 s à l'arrêt ne prouve rien. Sur les 100 matchs, un écart de plus de
2 points ou de plus de 1 s à l'arrêt est un vrai changement. Dans le doute,
rejouer les deux versions avec `--graine 1000`.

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

Le banc joue avec `moteur.js`. Le code Python du robot prend les mêmes
décisions tant que la comparaison ci-dessous passe.

## Tenir `moteur.js` à jour

**À chaque changement de `jeu/`, reporter le changement dans `moteur.js`** puis
lancer la comparaison :

```
python -m simulateur.verifier --court
python -m simulateur.verifier
```

La première joue 6 matchs (2 minutes), la seconde 35 (20 minutes). Le
02/12/2026, à la fin de l'étape 11 : **mêmes gestes et mêmes points dans
35 matchs sur 35**, dont les 3 matchs de Jean, et des cartes de cases libres
identiques. Les pierres posées par terre pour rentrer comptent comme un
geste.

Pour que les deux programmes choisissent le même chemin, les coûts de chemin
sont des multiples exacts de 1/1024 mm dans les deux. Sans cela, deux chemins
de même longueur étaient départagés par le dernier chiffre d'une addition, qui
n'est pas le même en JavaScript et en Python.

Différences avec le vrai robot : pas de caméras (seulement une erreur de
position de ± 5 mm), pas de glissement des roues, calculs instantanés, et notre
robot connaît toujours la position exacte de l'adversaire.
