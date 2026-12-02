# La stratégie de la partie simulée

Ce que le robot fait, dans quel ordre, et pourquoi. Pour lancer une partie, voir
la section « Partie simulée » du [README principal](../README.md).

**En bref** : un seul voyage, 15 pierres, 7 constructions, retour. **60 points en
98 s** en simulation sans caméras. Pas encore essayé sur le vrai robot.

## Le plan

![Chargement, murs du fond, fin de partie](apercu.png)

Temps à 600 mm/s, avec les accélérations et les freinages du robot (pilote
`ConducteurRealiste`, sans caméras).

| # | Action | Pierres à bord après | Points gagnés | Fini à |
|---|---|---|---|---|
| 1 | La came (avant du robot) prend une carrière du centre | 3 | | 6 s |
| 2 | Côté droit, pile avant | 6 | | 11 s |
| 3 | Côté droit, pile arrière | 9 | | 16 s |
| 4 | Côté gauche, pile avant | 12 | | 24 s |
| 5 | Côté gauche, pile arrière | 15 | | 30 s |
| 6 | Mur du fond B1 | 12 | 8 | 40 s |
| 7 | Mur du fond B2 | 9 | 8 | 47 s |
| 8 | Quart de tour de la came : ses 3 pierres passent debout | 9 | | 50 s |
| 9 | Tour T1 | 8 | 6 | 55 s |
| 10 | Tour T2 | 7 | 6 | 63 s |
| 11 | Mur en diagonale D1 | 4 | 8 | 72 s |
| 12 | Mur en diagonale D2 | 1 | 8 | 83 s |
| 13 | Tour T3 | 0 | 6 | 92 s |
| 14 | Retour dans la salle du trône | 0 | 10 | 98 s |

Un mur vaut 8 points (3 pierres + 5 de bonus), une tour 6 (1 pierre + 5).

**À 100 s, le robot s'arrête là où il est**, quoi qu'il arrive. S'il est en
retard, il essaie de rentrer juste avant, car le retour vaut 10 points.

**Attention : avec les caméras simulées, on fait 46 points** à 600 mm/s sur le
PC. D2, T3 et le retour ne sont pas finis à 100 s.

## Pourquoi ces actions

- **Tout charger d'un coup.** Le robot v2 a 5 places pour des piles. Un seul
  aller-retour évite de traverser la table plusieurs fois.
- **C'est le voyage 1 de la vidéo** « Camelot, came et canon », sans la porte,
  le linteau ni le second voyage : ils ne sont pas programmés.
- **Les carrières choisies sont du côté de notre château**, sauf celle du centre.

## Pourquoi cet ordre

Chaque ligne a été essayée avec `ConducteurIdeal`, un pilote parfait sans
caméra. L'ordre choisi donne 60 points.

| Si on change... | Résultat | Raison |
|---|---|---|
| les côtés avant la came | 42 points | les piles de côté passent à 10 mm de la carrière du centre : la came ne peut plus s'approcher |
| la carrière x = 750 avant x = 1250 | 44 points | la pile déjà tenue bute sur la carrière voisine |
| les murs D avant les murs B | 26 points | les piles avant gênent, et la came ne peut pas tourner |
| les murs D avant T1 et T2 | 38 points | les murs D ferment l'accès aux tours du fond ; le robot n'a pas trouvé de chemin de retour |
| T3 avant les murs D | 52 points | T3 ferme l'accès à D1 |

Les règles à retenir : **charger la came d'abord**, et **construire du fond vers
l'avant** pour ne pas s'enfermer dehors (ou dedans).

Le quart de tour se fait après B1 et B2, car la pile qui tourne taperait les
piles avant des côtés.

## Comment le robot choisit sa position

Pour chaque action, le programme :

1. calcule les positions possibles (2 pour une carrière ou un mur, 8 pour une tour) ;
2. élimine celles où quelque chose se touche ;
3. cherche un chemin vers celles qui restent, et prend le plus court trouvé ;
4. finit en ligne droite sur 200 mm (moins si la place manque), prend ou pose, recule.

## Face au robot adverse

| Situation | Réaction |
|---|---|
| Il est sur la table | les chemins gardent 70 mm d'écart |
| Il coupe le chemin | le robot s'arrête et cherche un autre chemin |
| Il bloque une action | le robot fait d'abord une autre action possible |
| Rien d'autre n'est possible | il attend, puis abandonne l'action après 30 s |
| Il est à moins de 50 mm | le robot freine |

Essais avec un adversaire **immobile** (600 mm/s, 100 s, 5 cm) :

| Adversaire en | y = 400 | y = 700 | y = 1000 | y = 1300 | y = 1600 |
|---|---|---|---|---|---|
| x = 900 (devant notre château) | 10 | 10 | 0 | 10 | 10 |
| x = 1200 | 18 | 0 | 16 | 24 | 24 |
| x = 1500 (milieu de table) | 10 | 10 | 42 | 30 | 30 |
| x = 1800 ou 2100 | 60 | 60 | 60 | 60 | 60 |

**C'est le point faible** : un robot garé devant notre château suffit à nous
bloquer, car le robot chargé mesure 660 x 560 mm.

## Limites connues

- **Calcul quand on est coincé** (corrigé le 02/12/2026). Avec l'adversaire en
  (900, 700), le PC calcule 19 s au lieu de 395 s. Avant de chercher un chemin,
  le programme regarde s'il en existe un. Pas encore mesuré sur le Pi.
- **Adversaire qui bouge.** La garde regarde où il est, pas où il va. Dans 40
  matchs avec un adversaire qui se déplace au hasard, il y a souvent des chocs.
- **Si l'adversaire bouscule l'ordre**, le robot peut faire le quart de tour hors
  du château, et les nouvelles positions peuvent en empêcher d'autres.
- **Contact voulu** : pendant l'approche et le recul, la garde ignore la pile que
  le robot prend ou vient de poser. Sur une partie normale, aucun recouvrement
  n'a été trouvé même en comptant ces piles.
- **Pierres virtuelles seulement** : le vrai robot ne touche rien. Sa taille dans
  le programme est celle du robot v2 (230 x 340 mm), pas celle du châssis
  plexiglas qui roule aujourd'hui.

## Changer la stratégie

La liste des actions est `VOYAGE_1`, dans [strategie.py](strategie.py), écrite
pour le jaune (le bleu est son miroir). Après un changement :

[PC], depuis le dossier `localisation_tapis` :

```
python -m scripts.simuler_partie
```

La commande affiche les points et le nombre de collisions.
