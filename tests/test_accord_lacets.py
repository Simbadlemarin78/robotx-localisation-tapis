"""Alignement de la direction de deux caméras rigides (accorder_lacets)."""
import copy

import pytest

from scripts import calibrer_en_roulant as cr
from tapis.config_cameras import depuis_liste


def sortie(ecart_de, n=20):
    cams = depuis_liste([dict(nom=nom, index=i, modele="pi_camera_3", hauteur_mm=156, inclinaison_deg=25,
                              roulis_deg=0, lacet_deg=lacet, x_mm=x, y_mm=0, retourner=False)
                         for i, (nom, lacet, x) in enumerate((("avant", 0.0, 120.0), ("arriere", 180.0, -40.0)))])
    poses = {"avant": [(k * 0.2, "arret0", {"direction": 10 + ecart_de(k)}) for k in range(n)],
             "arriere": [(k * 0.2, "avance", {"direction": 190.0}) for k in range(n)]}
    return {"cameras": cams, "poses": poses, "resultats": {"avant": {}, "arriere": {}}, "meta": {"phases": []}}


@pytest.fixture
def geo(monkeypatch):
    monkeypatch.setattr(cr, "geometrie", lambda p, ph, lacet=None: {"lacet": lacet, "x_mm": 1.0, "y_mm": 2.0})


def test_ecart_constant_aligne(geo):
    s = sortie(lambda k: 1.8)
    cr.accorder_lacets(s, lambda t: None)
    m = {c.nom: c.montage for c in s["cameras"]}
    assert m["avant"].lacet_deg == pytest.approx(1.8)
    assert m["arriere"].lacet_deg == 180.0


@pytest.mark.parametrize("ecart_de,n", [(lambda k: 0.2 * k, 20), (lambda k: 8.0, 20), (lambda k: 1.8, 5)])
def test_ecart_variable_trop_grand_ou_peu_d_images(geo, ecart_de, n):
    s = sortie(ecart_de, n)
    avant = copy.deepcopy(s["cameras"])
    cr.accorder_lacets(s, lambda t: None)
    assert [c.montage for c in s["cameras"]] == [c.montage for c in avant]
