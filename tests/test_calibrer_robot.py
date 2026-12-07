"""Contrôles et installation de scripts/calibrer_robot.py, sur des résultats
de calibration fabriqués (le calcul lui-même est vérifié en simulation)."""

import copy
import json
import math
import os

import pytest

from scripts.calibrer_en_roulant import PHASES, PHASES_CRABE
from scripts.calibrer_robot import Journal, controler, crabe_a_installer, installer, ranger_roulages, restaurer
from tapis.camera import Montage
from tapis.config_cameras import CameraRobot, charger_cameras, sauver_cameras

ROBOT = (1500.0, 1000.0, 0.0)


def camera(nom, index, lacet, x):
    return CameraRobot(nom, index, "pi_camera_3", Montage(hauteur_mm=155, inclinaison_deg=27.7, roulis_deg=-1.0,
                                                          lacet_deg=lacet, x_mm=x, y_mm=20.0), retourner=True)


def poses_vues(cam, robot=ROBOT, decalage=(0.0, 0.0)):
    """Poses d'une caméra (comme pose_camera) pour un robot immobile, aux 4 arrêts."""
    c, s = math.cos(math.radians(robot[2])), math.sin(math.radians(robot[2]))
    m = cam.montage
    p = {"x": robot[0] + c * m.x_mm - s * m.y_mm + decalage[0], "y": robot[1] + s * m.x_mm + c * m.y_mm + decalage[1],
         "direction": robot[2] + m.lacet_deg}
    return [(float(k), phase, dict(p)) for k, phase in enumerate(("arret0", "arret1", "arret2", "arret3") * 3)]


def resultat(images=50, total=89):
    return {"images": images, "images_total": total, "residu_px_median": 0.6,
            "hauteur_p5_p95": [154, 157], "inclinaison_p5_p95": [27.5, 27.9], "roulis_p5_p95": [-1.2, -0.8],
            "lacet_p5_p95": [-0.5, 0.5], "x_p5_p95": [118, 124], "y_p5_p95": [17, 23],
            "passes": [{}, {}], "centre_rotation": [1500.0, 1000.0],
            "ecart_dernieres_passes": {"hauteur": 0.1, "inclinaison": 0.01, "roulis": 0.01, "lacet": 0.01,
                                       "x_mm": 0.2, "y_mm": 0.2}}


@pytest.fixture
def calibration():
    a, b = camera("avant", 1, 0.0, 120.0), camera("arriere", 0, 180.0, -60.0)
    return {"meta": {"phases": [{"nom": p, "debut": 0.0, "fin": 1.0} for p in PHASES]},
            "cameras": [a, b], "resultats": {"avant": resultat(), "arriere": resultat(52)},
            "poses": {"avant": poses_vues(a), "arriere": poses_vues(b)}, "erreurs": {},
            "roues": {"facteur_distance": 0.957, "facteur_rotation": 0.94, "mesures_distance": [0.955, 0.958, 0.957],
                      "mesures_rotation": [0.939, 0.941]}}


def echecs(c):
    return [k["titre"] for k in controler(c) if not k["ok"]]


def avec_crabe(c, mesures=(0.79, 0.80, 0.78, 0.79)):
    """La même calibration, enregistrée avec l'aller-retour en crabe."""
    c["meta"]["phases_prevues"] = list(PHASES + PHASES_CRABE)
    c["meta"]["phases"] = [{"nom": p, "debut": 0.0, "fin": 1.0} for p in PHASES + PHASES_CRABE]
    c["roues"].update(crabe_prevu=True, mesures_crabe=list(mesures),
                      facteur_crabe=sum(mesures) / len(mesures) if mesures else None,
                      crabe_gauche_arduino_mm=400.0, crabe_droite_arduino_mm=400.0,
                      derive_avant_crabe=0.07, rotation_crabe_deg=0.8)
    return c


def test_tout_va_bien(calibration):
    assert echecs(calibration) == []


def test_sequence_interrompue(calibration):
    calibration["meta"]["phases"] = calibration["meta"]["phases"][:4]
    assert "séquence complète" in echecs(calibration)


def test_sequence_interrompue_pendant_le_crabe(calibration):
    """Ctrl+C pendant l'aller-retour en crabe : la séquence n'est pas complète,
    rien ne s'installe (comme pour toute séquence interrompue)."""
    avec_crabe(calibration)
    calibration["meta"]["phases"] = calibration["meta"]["phases"][:8]
    k = [k for k in controler(calibration) if k["titre"] == "séquence complète"][0]
    assert not k["ok"] and k["bloquant"] and "arret4" in k["detail"]


def test_crabe_mesure(calibration):
    avec_crabe(calibration)
    assert echecs(calibration) == []
    k = [k for k in controler(calibration) if k["titre"] == "crabe mesuré"][0]
    assert "0.7900" in k["detail"]
    assert "11 phases" in controler(calibration)[0]["detail"]


def test_ancien_essai_sans_crabe(calibration):
    """Essai d'avant l'aller-retour en crabe : rien à reprocher, pas de facteur."""
    k = [k for k in controler(calibration) if k["titre"] == "crabe mesuré"][0]
    assert k["ok"] and "ancienne séquence" in k["detail"]
    assert "7 phases" in controler(calibration)[0]["detail"]


@pytest.mark.parametrize("mesures, mot", [
    ((), "pas vu le robot"),
    ((0.79, 0.45, 0.78, 0.46), "pas cohérentes"),
    ((0.40, 0.41), "hors de ce qu'on attend"),
    ((0.05, 0.04), "presque pas bougé"),
    ((-0.79, -0.80), "DROITE"),
])
def test_crabe_pas_sur_ne_bloque_pas(calibration, mesures, mot):
    """Une mesure de crabe douteuse est signalée, mais n'empêche pas d'installer
    les caméras et la ligne droite ; elle n'est pas installée."""
    avec_crabe(calibration, mesures)
    k = [k for k in controler(calibration) if not k["ok"]]
    assert [x["titre"] for x in k] == ["crabe mesuré"] and not k[0]["bloquant"] and mot in k[0]["conseil"]
    assert crabe_a_installer(calibration["roues"], "pas_de_fichier.json")[0] is None


def test_camera_sans_images(calibration):
    calibration["cameras"].pop(1)
    calibration["erreurs"]["arriere"] = "arriere (connecteur 0) : seulement 0 images reconnues sur 89."
    assert echecs(calibration) == ["arriere : calibration"]


def test_trop_peu_d_images(calibration):
    calibration["resultats"]["avant"]["images"] = 15
    assert echecs(calibration) == ["avant : assez d'images reconnues"]


def test_mesures_instables(calibration):
    calibration["resultats"]["arriere"]["inclinaison_p5_p95"] = [26.0, 29.5]
    assert echecs(calibration) == ["arriere : mesures stables"]


def test_montage_pas_converge(calibration):
    calibration["resultats"]["avant"]["ecart_dernieres_passes"]["hauteur"] = 6.0
    assert echecs(calibration) == ["avant : mesures stables"]


def test_cameras_en_desaccord(calibration):
    b = calibration["cameras"][1]
    calibration["poses"]["arriere"] = poses_vues(b, decalage=(25.0, 0.0))
    assert echecs(calibration) == ["les caméras sont d'accord sur la position du robot"]
    calibration["poses"]["arriere"] = poses_vues(b)
    calibration["resultats"]["arriere"]["centre_rotation"] = [1512.0, 1000.0]
    assert echecs(calibration) == ["les caméras sont d'accord sur la position du robot"]


@pytest.mark.parametrize("roues, mot", [
    ({"facteur_rotation": -0.94, "mesures_rotation": [-0.94]}, "PIVOT_G"),
    ({"facteur_distance": 0.05, "mesures_distance": [0.05]}, "presque pas bougé"),
    ({"facteur_distance": 0.5, "mesures_distance": [0.5]}, "MICROPAS"),
    ({"facteur_rotation": 1.6, "mesures_rotation": [1.6]}, "L_MM"),
    ({"mesures_distance": [0.90, 0.99]}, "patine"),
])
def test_roues_pas_plausibles(calibration, roues, mot):
    calibration["roues"].update(roues)
    k = [k for k in controler(calibration) if not k["ok"]]
    assert [x["titre"] for x in k] == ["roues plausibles"] and mot in k[0]["conseil"]


def test_ranger_garde_les_plus_recents(tmp_path):
    """5 roulages : on garde les 3 plus récents et l'essai en cours, on ne
    touche pas à un dossier qui n'est pas un roulage."""
    for k, nom in enumerate(["a", "b", "c", "d", "e"]):
        (tmp_path / nom).mkdir()
        (tmp_path / nom / "sequence.json").write_text("{}", encoding="utf-8")
        os.utime(tmp_path / nom / "sequence.json", (1000 + k, 1000 + k))     # a = le plus vieux
    (tmp_path / "autre").mkdir()                                            # pas de sequence.json
    ranger_roulages(str(tmp_path / "a"), Journal(), garder=3, dossier=str(tmp_path))
    assert sorted(os.listdir(tmp_path)) == ["a", "autre", "c", "d", "e"]
    ranger_roulages(str(tmp_path / "e"), Journal(), garder=3, dossier=str(tmp_path))
    assert sorted(os.listdir(tmp_path)) == ["autre", "c", "d", "e"]


def test_installer_puis_restaurer(calibration, tmp_path):
    base, essai = tmp_path / "robot", tmp_path / "essai"
    (base / "config").mkdir(parents=True)
    (base / "donnees" / "localisabilite").mkdir(parents=True)
    anciennes = [camera("avant", 0, 0.0, 120.0), camera("arriere", 1, 180.0, -120.0)]
    sauver_cameras(anciennes, str(base / "config" / "cameras.json"))
    (base / "donnees" / "localisabilite" / "localisabilite.csv").write_text("ancienne", encoding="utf-8")
    proposition = essai / "proposition"
    (proposition / "localisabilite").mkdir(parents=True)
    for nom in ("avant", "arriere"):
        (proposition / f"camera_{nom}_calibree.json").write_text("{}", encoding="utf-8")
    for f in ("localisabilite.csv", "localisabilite.png"):
        (proposition / "localisabilite" / f).write_text("nouvelle", encoding="utf-8")
    (proposition / "localisabilite" / "cameras.json").write_text('{"taille": "640x360"}', encoding="utf-8")

    journal = Journal()
    hist = installer(copy.deepcopy(calibration), str(proposition), str(base), str(essai), journal)
    nouvelles = charger_cameras(str(base / "config" / "cameras.json"))
    assert [c.index for c in nouvelles] == [1, 0]
    assert nouvelles[0].modele.endswith("config/camera_avant_calibree.json")
    roues = json.load(open(base / "config" / "roues.json", encoding="utf-8"))
    assert roues["facteur_distance"] == 0.957 and roues["facteur_crabe"] is None       # essai sans crabe
    assert (base / "donnees" / "localisabilite" / "localisabilite.csv").read_text(encoding="utf-8") == "nouvelle"
    assert json.load(open(base / "donnees" / "localisabilite" / "cameras.json", encoding="utf-8"))["taille"] == "640x360"
    # L'ancienne configuration est gardée telle quelle.
    assert [c.index for c in charger_cameras(os.path.join(hist, "config", "cameras.json"))] == [0, 1]
    assert open(os.path.join(hist, "donnees", "localisabilite", "localisabilite.csv")).read() == "ancienne"
    assert not os.path.exists(os.path.join(hist, "config", "roues.json"))

    assert restaurer(str(tmp_path), None, journal) == 1             # pas une sauvegarde : refus
    assert restaurer(hist, None, journal) == 0                      # revient là d'où elle vient : base
    assert [c.index for c in charger_cameras(str(base / "config" / "cameras.json"))] == [0, 1]
    assert not (base / "config" / "roues.json").exists()           # pas de correction des roues avant
    assert (base / "donnees" / "localisabilite" / "localisabilite.csv").read_text(encoding="utf-8") == "ancienne"
    assert len(os.listdir(base / "config" / "historique")) == 2     # la restauration est elle-même annulable


def installer_dans(tmp_path, c, nom="essai"):
    """Installe la calibration c dans tmp_path/robot ; renvoie (roues.json lu, journal)."""
    base, essai = tmp_path / "robot", tmp_path / nom
    (base / "config").mkdir(parents=True, exist_ok=True)
    (essai / "proposition").mkdir(parents=True)
    journal = Journal()
    installer(copy.deepcopy(c), str(essai / "proposition"), str(base), str(essai), journal)
    return json.load(open(base / "config" / "roues.json", encoding="utf-8")), journal


def test_installer_le_crabe_puis_le_garder(calibration, tmp_path):
    """Le facteur de crabe mesuré est installé. Une calibration suivante qui ne
    le mesure pas (ancien essai, ou mesure douteuse) garde celui en place
    plutôt que de revenir à un crabe non corrigé."""
    sans_crabe = copy.deepcopy(calibration)
    roues, journal = installer_dans(tmp_path, avec_crabe(calibration), "essai1")
    assert roues["facteur_crabe"] == pytest.approx(0.79) and roues["origine_crabe"] == "mesuré par cet essai"
    assert any("facteur mesuré, 0.7900" in l for l in journal.lignes)

    roues, journal = installer_dans(tmp_path, sans_crabe, "essai2")                 # ancien essai rejoué
    assert roues["facteur_crabe"] == pytest.approx(0.79) and roues["origine_crabe"].startswith("gardé de l'essai")
    assert "essai1" in roues["origine_crabe"] and roues["essai"].endswith("essai2")
    assert any("déjà en place est gardé" in l for l in journal.lignes)

    douteux = avec_crabe(copy.deepcopy(sans_crabe), (0.79, 0.45))                   # robot gêné au retour
    roues, _ = installer_dans(tmp_path, douteux, "essai3")
    assert roues["facteur_crabe"] == pytest.approx(0.79) and "essai1" in roues["origine_crabe"]

    roues, _ = installer_dans(tmp_path, avec_crabe(copy.deepcopy(sans_crabe), (0.81, 0.82)), "essai4")
    assert roues["facteur_crabe"] == pytest.approx(0.815) and roues["origine_crabe"] == "mesuré par cet essai"


def test_installer_sans_crabe_ni_avant_ni_maintenant(calibration, tmp_path):
    roues, journal = installer_dans(tmp_path, avec_crabe(calibration, (0.79, 0.45)))
    assert roues["facteur_crabe"] is None and roues["origine_crabe"] is None
    assert any("PAS corrigé" in l for l in journal.lignes)


def test_depart_vu_robot_pas_a_sa_place():
    """07/12/2026 : --depart 1000 1000 0, robot posé au centre. La pose de
    départ vue par la caméra (premier arrêt, ou amorçage par les tags) sert à
    la passe suivante, et le rapport le dit."""
    from scripts.calibrer_en_roulant import depart_vu, ecart_depart, phrase_ecart_depart
    vrai, donne = (1520.0, 995.0, 2.0), (1000.0, 1000.0, 0.0)
    cam = camera("avant", 1, 1.4, 144.0)
    vu = depart_vu(poses_vues(cam, robot=vrai), cam.montage, donne)
    assert vu == pytest.approx(vrai, abs=1e-6)
    # Sans image au premier arrêt : d'après l'amorçage, dont le montage met
    # l'écart de position du robot dans x et y (caméra vue au même endroit).
    sans_arret0 = [p for p in poses_vues(cam, robot=vrai) if p[1] != "arret0"]
    c0, s0 = math.cos(math.radians(donne[2])), math.sin(math.radians(donne[2]))
    xc, yc, _ = poses_vues(cam, robot=vrai)[0][2].values()
    dx, dy = xc - donne[0], yc - donne[1]
    amorce = Montage(hauteur_mm=330, inclinaison_deg=33, lacet_deg=vrai[2] + 1.4 - donne[2],
                     x_mm=c0 * dx + s0 * dy, y_mm=-s0 * dx + c0 * dy)
    assert depart_vu(sans_arret0, cam.montage, donne, amorce) == pytest.approx(vrai, abs=1e-6)
    assert depart_vu(sans_arret0, cam.montage, donne) is None
    d_mm, d_deg = ecart_depart(vu, donne)
    assert d_mm == pytest.approx(520.0, abs=0.1) and d_deg == pytest.approx(2.0)
    assert "(1000, 1000, cap 0°)" in phrase_ecart_depart(vu, donne) and "52 cm" in phrase_ecart_depart(vu, donne)


def test_phrase_depart():
    from scripts.calibrer_robot import phrase_depart
    assert phrase_depart((1500, 1000, 0)) == "Robot au centre de la table (1500, 1000), avant vers le côté bleu"
    assert "100 cm du bord de la table côté jaune, au milieu dans la largeur" in phrase_depart((1000, 1000, 0))
    assert phrase_depart((2750, 1000, 180)).endswith("25 cm du bord de la table côté bleu, au milieu dans la "
                                                     "largeur, avant vers le côté jaune")


def test_conseil_camera_sans_images_suit_le_depart(calibration):
    calibration["meta"]["depart"] = [1000.0, 1000.0, 0.0]
    calibration["erreurs"] = {"avant": "avant (connecteur 1) : seulement 0 images reconnues sur 179."}
    conseils = " ".join(str(x) for x in controler(calibration))
    assert "100 cm du bord de la table côté jaune" in conseils and "au centre de la table" not in conseils


def test_suiveur_suit_la_pose_predite_tant_qu_il_ne_reconnait_rien():
    """Sans aucune image reconnue, la recherche suit la pose prédite (vitesses
    de l'Arduino) au lieu de rester au départ (caméra arrière, 07/12/2026)."""
    import types
    from tapis.suivi import Suiveur
    cherche = []

    class FauxLocalisateur:
        def localiser(self, image, depart, garder_debug=False):
            cherche.append(depart)
            vu = image is not None
            return types.SimpleNamespace(succes=vu, pose=depart, n_inliers=50, raison="")

    s = Suiveur(FauxLocalisateur(), pose_initiale=lambda t: (1000.0 + 100.0 * t, 1000.0, 0.0))
    for t in (0.0, 1.0, 2.0):
        assert not s.traiter(None, t).accepte
    assert [d[0] for d in cherche] == [1000.0, 1100.0, 1200.0]
    assert s.traiter("image", 3.0).accepte and s.derniere == (3.0, (1300.0, 1000.0, 0.0))
    fixe = Suiveur(FauxLocalisateur(), pose_initiale=(1000.0, 1000.0, 0.0))
    fixe.traiter(None, 0.0), fixe.traiter(None, 5.0)
    assert cherche[-2:] == [(1000.0, 1000.0, 0.0)] * 2


def test_stabilite_suit_la_hauteur_des_cameras(calibration):
    """07/12/2026 : caméras à 33 cm, hauteur à 14,7 mm près d'une image à
    l'autre (limite 12 mm, réglée à 16 cm) : accepté, la limite suit la hauteur."""
    from scripts.calibrer_robot import dispersion_max
    assert dispersion_max(150.0)[0]["hauteur"] == 12.0
    limites, k = dispersion_max(337.4)
    assert k == pytest.approx(337.4 / 160) and limites["hauteur"] == pytest.approx(25.3, abs=0.1)
    assert limites["inclinaison"] == 1.5
    for cam in calibration["cameras"]:
        calibration["resultats"][cam.nom]["hauteur_p5_p95"] = [328.3, 343.0]
        calibration["resultats"][cam.nom]["y_p5_p95"] = [-20.0, 1.8]
    assert any("mesures stables" in e for e in echecs(calibration))      # caméras à 155 mm : refusé
    for cam in calibration["cameras"]:
        cam.montage.hauteur_mm = 337.4
    assert not any("mesures stables" in e for e in echecs(calibration))
