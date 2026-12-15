"""
Tester la came à ventouses seule, sur la table (la base ne bouge pas).

Carte de la came (arduino/came/came.ino) branchée en USB sur le Pi,
alimentation du servo et des pompes allumée. MAINS LOIN DE LA CAME : la
première fois, le servo va d'un coup à l'angle demandé.

  python3 -m scripts.tester_came                 # test guidé : servo, pompes, prise d'une pierre à la main
  python3 -m scripts.tester_came --clavier       # commander la came au clavier, une touche = une action
  python3 -m scripts.tester_came --regler        # régler les angles transport / prise / bascule
  python3 -m scripts.tester_came --lister        # quels ports série, et quelle carte sur chacun ?
  python -m scripts.tester_came --simulation     # sur le PC, sans matériel, pour voir le déroulé

Le port est trouvé tout seul (la carte qui répond « PRET came ») ; sinon
--port /dev/ttyUSB0 (ou /dev/ttyACM1...). Ctrl+C arrête tout : pompes
éteintes, servo relâché (et la carte coupe tout seule au bout de 1 s sans
nouvelles du Pi).

Mode --clavier : une touche suffit, sans Entrée. Au lancement la came va à
la position de départ. Les touches et leurs angles sont dans config/came.json
(« touches »). Avec les réglages de Jean (15/12/2026) :
  z         came à 225°                         s   came à 140°
  a         pompes allumées                      q   pompes éteintes
  Ctrl+S    arrêter le programme (Ctrl+C aussi) : pompes éteintes, servo relâché

Mode --regler : taper une commande puis Entrée. Les angles sont de vrais
degrés, de 0 à la course du servo (course_servo_deg dans config/came.json).
  +  -      un degré de plus / de moins        ++  --   dix degrés
  75        aller à 75°
  t  p  b   enregistrer l'angle actuel comme position transport / prise / bascule
            (dans config/came.json)
  a         pompes allumées / éteintes           l   lâcher (pompes éteintes, vanne)
  e         état de la carte                     q   quitter
"""

import argparse
import os
import sys
import time

from tapis import came as C

NOMS = {"t": "transport", "p": "prise", "b": "bascule"}


def ouvrir_came(args, course_deg=180.0):
    if args.simulation:
        return C.CameSimulee(course_deg=course_deg)
    port = args.port
    if port in (None, "auto"):
        print("Je cherche la carte de la came sur les ports série (chaque essai redémarre la carte)...", flush=True)
        port = C.trouver_port_came()
        if port is None:
            raise SystemExit("Carte de la came introuvable : aucun port ne répond « PRET came ».\n"
                             "  - câble USB de la carte de la came branché sur le Pi ?\n"
                             "  - programme arduino/came/came.ino téléversé dessus ?\n"
                             "  - moniteur série de l'IDE Arduino fermé ?\n"
                             "  python3 -m scripts.tester_came --lister   montre ce qui répond sur chaque port.")
    print(f"Carte de la came : {port}", flush=True)
    return C.LiaisonCame(port, course_deg=course_deg)


def afficher_etat(liaison):
    e = liaison.etat()
    angle = "pas encore commandé" if e.get("angle") is None else f"{e['angle']:.1f}°"
    vise = "" if e.get("vise") is None else f" (visé {e['vise']:.1f}°)"
    frais = "" if e.get("frais", True) else "   ATTENTION : plus de nouvelles de la carte"
    print(f"  état : pompes {'ALLUMÉES' if e.get('pompes') else 'éteintes'}, servo {angle}{vise}"
          f"{', vanne ouverte' if e.get('vanne') else ''}{frais}", flush=True)


def attendre_servo(liaison, delai_max=4.0):
    """Attend que le servo soit arrivé à l'angle visé (d'après la carte)."""
    fin = time.monotonic() + delai_max
    while time.monotonic() < fin:
        e = liaison.etat()
        if e.get("angle") is not None and e.get("vise") is not None and abs(e["angle"] - e["vise"]) < 0.2:
            return True
        time.sleep(0.05)
    return False


def entree(texte, auto):
    if auto:
        print(texte + " [suite automatique]", flush=True)
        return ""
    return input(texte + " ")


def test_guide(liaison, reglages, auto=False):
    came = C.Came(liaison, reglages)
    a = reglages["angles_deg"]
    print("\n=== 1. Servo ===", flush=True)
    print(f"Angles de config/came.json : transport {a['transport']}°, prise {a['prise']}°, bascule {a['bascule']}°.")
    entree("MAINS LOIN DE LA CAME. Entrée : la came va en position de transport (d'un coup la première fois).", auto)
    came.aller("transport")
    attendre_servo(liaison)
    afficher_etat(liaison)
    for pos in ("prise", "bascule", "transport"):
        entree(f"Entrée : la came va en position « {pos} » ({came.angle_de(pos):.1f}°), à "
               f"{reglages['vitesse_servo_deg_s']:.0f}°/s.", auto)
        came.aller(pos)
        ok = attendre_servo(liaison)
        afficher_etat(liaison)
        if not ok:
            print("  le servo n'est pas arrivé à l'angle visé dans les 4 s (carte muette ?)", flush=True)
    print("Tu dois avoir vu la came tourner doucement à chaque étape. Sinon : alimentation du servo, fil signal "
          "sur la broche 9, masses reliées.", flush=True)

    print("\n=== 2. Pompes ===", flush=True)
    entree("Entrée : pompes allumées 3 s (tu dois les entendre).", auto)
    liaison.pompes(True)
    time.sleep(0.5)
    afficher_etat(liaison)
    time.sleep(2.5)
    liaison.pompes(False)
    time.sleep(0.3)
    afficher_etat(liaison)

    print("\n=== 3. Prise d'une pierre à la main ===", flush=True)
    came.aller("prise")
    attendre_servo(liaison)
    entree("Tiens une pierre (boîte carton) bien à plat contre les ventouses, puis Entrée : pompes allumées.", auto)
    t0 = time.monotonic()
    came.geste("aspirer")
    time.sleep(reglages["temps_vide_s"])
    entree(f"Pompes allumées depuis {time.monotonic() - t0:.1f} s. Lâche doucement la pierre. Entrée quand "
           "tu as vu si elle tient toute seule.", auto)
    tient = entree("Elle tient ? (o/n)", auto).strip().lower()
    entree("Entrée : la came lâche la pierre (pompes éteintes, et vanne ouverte s'il y en a une). "
           "Garde la main dessous.", auto)
    t1 = time.monotonic()
    came.geste("lacher")
    entree("Entrée dès que la pierre est tombée (pour mesurer le temps de lâcher).", auto)
    duree = time.monotonic() - t1
    afficher_etat(liaison)
    print("\n=== Bilan ===", flush=True)
    print(f"  la pierre tient : {'oui' if tient.startswith('o') else 'non' if tient else '?'}")
    print(f"  temps de lâcher (avec ton temps de réaction) : {duree:.1f} s "
          f"(la partie compte {reglages['temps_lacher_s']:.1f} s)")
    print("Envoie ce bilan à Claude (copie de cette fenêtre).", flush=True)


def regler(liaison, reglages, chemin, lignes=None):
    """Boucle de réglage des angles. `lignes` : commandes données d'avance (essais)."""
    course = float(reglages.get("course_servo_deg", 180.0))
    angle = min(course, max(0.0, float(reglages["angles_deg"]["transport"])))
    pompes = False
    print(f"Course du servo : {course:.0f}° (course_servo_deg). Les angles sont de vrais degrés, de 0 à {course:.0f}.",
          flush=True)
    print(f"MAINS LOIN DE LA CAME : elle va en position de transport ({angle:.1f}°), d'un coup la première fois.",
          flush=True)
    liaison.angle(angle)
    lire = iter(lignes) if lignes is not None else None
    while True:
        try:
            c = (next(lire) if lire is not None else input(f"[{angle:.1f}°] commande (+ - ++ -- angle t p b a l e q) : "))
        except StopIteration:
            break
        c = c.strip().lower()
        if c in ("q", "quitter"):
            break
        pas = {"+": 1.0, "-": -1.0, "++": 10.0, "--": -10.0}.get(c)
        if pas is not None:
            angle = min(course, max(0.0, angle + pas))
            liaison.angle(angle)
        elif c in NOMS:
            C.enregistrer_angle(NOMS[c], angle, chemin)
            reglages["angles_deg"][NOMS[c]] = angle
            print(f"  position « {NOMS[c]} » = {angle:.1f}° enregistrée dans {chemin}", flush=True)
        elif c == "a":
            pompes = not pompes
            liaison.pompes(pompes)
            print(f"  pompes {'allumées' if pompes else 'éteintes'}", flush=True)
        elif c == "l":
            pompes = False
            liaison.lacher()
            print("  lâcher", flush=True)
        elif c == "e":
            afficher_etat(liaison)
        else:
            try:
                angle = min(course, max(0.0, float(c.replace(",", "."))))
                liaison.angle(angle)
            except ValueError:
                print("  commande inconnue (+ - ++ -- un angle, t p b, a, l, e, q)", flush=True)
    a = reglages["angles_deg"]
    print(f"Angles : transport {a['transport']}°, prise {a['prise']}°, bascule {a['bascule']}°.", flush=True)


def lire_touche():
    """Une touche du clavier, sans attendre Entrée. Ctrl+S donne « \\x13 », Ctrl+C « \\x03 » (ou
    l'arrêt habituel) ; une touche spéciale (flèche, F1...) donne une chaîne vide."""
    if os.name == "nt":                          # Windows (essais sur le PC)
        import msvcrt
        c = msvcrt.getwch()
        if c in ("\x00", "\xe0"):               # touche spéciale : un deuxième code suit, à jeter
            msvcrt.getwch()
            return ""
        return c
    import termios                               # Linux (le Pi, par SSH)
    fd = sys.stdin.fileno()
    ancien = termios.tcgetattr(fd)
    try:
        nouveau = termios.tcgetattr(fd)
        nouveau[0] &= ~termios.IXON              # sans ça, Ctrl+S fige l'affichage au lieu d'arriver ici
        nouveau[3] &= ~(termios.ICANON | termios.ECHO)
        nouveau[6][termios.VMIN], nouveau[6][termios.VTIME] = 1, 0
        termios.tcsetattr(fd, termios.TCSADRAIN, nouveau)
        c = sys.stdin.read(1)
        if c == "":                              # plus de clavier (SSH coupé) : on arrête
            raise EOFError
        return c
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, ancien)


def clavier(liaison, reglages, touches=None):
    """Commander la came au clavier, une touche = une action (sans Entrée). Les touches qui
    déplacent la came et leurs angles viennent de reglages["touches"] ; a allume les pompes,
    q les éteint ; seul Ctrl+S (ou Ctrl+C) arrête. `touches` : touches données d'avance (essais)."""
    r = reglages.get("touches") or {}
    course = float(reglages.get("course_servo_deg", 180.0))
    angles = {str(k).lower(): min(course, max(0.0, float(v))) for k, v in r.items()
              if len(str(k)) == 1 and str(k).lower() not in ("a", "q") and not isinstance(v, str)}
    if not angles:
        raise SystemExit("Aucune touche réglée : ajoute « touches » dans config/came.json, par exemple "
                         '"touches": {"z": 225, "s": 140, "au_demarrage": "z"}.')
    depart = str(r.get("au_demarrage", "")).lower()
    if depart not in angles:
        depart = next(iter(angles))
    aide = "   ".join([f"{t} : came à {a:g}°" for t, a in angles.items()]
                      + ["a : pompes allumées", "q : pompes éteintes", "Ctrl+S : arrêter"])
    print("Commande au clavier, une touche suffit (pas besoin d'Entrée).", flush=True)
    print("  " + aide, flush=True)
    print(f"MAINS LOIN DE LA CAME : elle va à {angles[depart]:g}° (touche {depart}), d'un coup la première fois.",
          flush=True)
    liaison.angle(angles[depart])
    lire = iter(touches) if touches is not None else None
    while True:
        try:
            c = next(lire) if lire is not None else lire_touche()
        except (StopIteration, EOFError):
            break
        if c in ("\x13", "\x03"):                # Ctrl+S, Ctrl+C
            print("Arrêt demandé.", flush=True)
            break
        c = c.lower()
        if c in angles:
            liaison.angle(angles[c])
            print(f"  {c} : came à {angles[c]:g}°", flush=True)
        elif c == "a":
            liaison.pompes(True)
            print("  a : pompes ALLUMÉES", flush=True)
        elif c == "q":
            liaison.pompes(False)
            print("  q : pompes éteintes", flush=True)
        elif c.strip() and c.isprintable():
            print(f"  touche « {c} » sans effet.   {aide}", flush=True)


def lister():
    ports = C.ports_serie()
    if not ports:
        print("Aucun port série. Carte branchée en USB ?")
    for p in ports:
        qui = C.identifier(p)
        print(f"  {p} : {'rien reçu (pas une de nos cartes, ou déjà ouvert ailleurs)' if qui is None else qui}",
              flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="auto", help="port de la carte de la came (défaut : trouvé tout seul)")
    ap.add_argument("--simulation", action="store_true", help="sans matériel")
    ap.add_argument("--regler", action="store_true", help="régler les angles des positions")
    ap.add_argument("--clavier", action="store_true",
                    help="commander la came au clavier : une touche = une action, Ctrl+S pour arrêter")
    ap.add_argument("--lister", action="store_true", help="ports série et carte annoncée sur chacun")
    ap.add_argument("--config", default=C.CHEMIN_CONFIG, help="réglages de la came (défaut config/came.json)")
    ap.add_argument("--auto", action="store_true", help="test guidé sans attendre Entrée (essais)")
    args = ap.parse_args()
    if args.lister:
        lister()
        return
    reglages = C.charger_reglages(args.config)
    liaison = ouvrir_came(args, course_deg=float(reglages["course_servo_deg"]))
    for m in list(liaison.messages):
        print("Carte :", m, flush=True)
    try:
        liaison.vitesse(reglages["vitesse_servo_deg_s"])
        if args.clavier:
            clavier(liaison, reglages)
        elif args.regler:
            regler(liaison, reglages, args.config)
        else:
            test_guide(liaison, reglages, auto=args.auto)
    except KeyboardInterrupt:
        print("\nArrêt demandé.", flush=True)
    finally:
        liaison.fermer()
        print("Pompes éteintes, servo relâché.", flush=True)


if __name__ == "__main__":
    main()
