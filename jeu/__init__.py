"""Partie simulée sur le vrai robot (Robot'X, Eurobot 2027 « Camelot »).

Les pierres et le robot adverse sont virtuels : ils n'existent que dans le
programme et sur la carte de la page de pilotage. Le robot, lui, roule
vraiment (ou dans la simulation de scripts/piloter.py --simulation).

  geometrie.py      rectangles orientés, collisions (axes séparateurs)
  table2027.py      plan de la table : carrières, châteaux, salles du trône
  monde.py          pierres, robot (hitbox + emplacements des piles), adversaire, score
  planificateur.py  chemins sans collision pour le robot chargé (A* en x, y, cap)
  strategie.py      le match : voyage 1 de la vidéo « Camelot, came et canon »
  partie.py         déroulement du match (actions, évitement de l'adversaire, garde)

Repère table et conventions : voir tapis/reperes.py (mm, degrés, cap 0 vers +x).
"""
