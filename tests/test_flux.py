"""Heure de prise de vue des images (tapis/flux.py) : métadonnées de rpicam-vid, choix de l'horloge, repli."""

import io
import sys
import textwrap

import pytest

from tapis.flux import Flux, HorlogeCapteur, heures_metadonnees


def test_lecture_des_metadonnees():
    texte = (b"ExposureTime=4000\nSensorTimestamp=1500000000000\nLux=300\n\n"
             b"ExposureTime=4000\nLux=310\n\n"                       # bloc sans heure : None, sans décaler
             b"SensorTimestamp=1500033333333\n\n")
    assert list(heures_metadonnees(io.BytesIO(texte))) == pytest.approx([1500.0, None, 1500.033333333])


def test_choix_de_l_horloge():
    # Heure du capteur sur CLOCK_MONOTONIC (décalage 0) ou CLOCK_BOOTTIME (5 s d'avance).
    candidates = {"CLOCK_MONOTONIC": 0.0, "CLOCK_BOOTTIME": -5.0}
    h = HorlogeCapteur(candidates)
    assert h.convertir(99.96, 100.0) == pytest.approx(99.96) and h.nom == "CLOCK_MONOTONIC"
    h = HorlogeCapteur(candidates)
    assert h.convertir(104.96, 100.0) == pytest.approx(99.96) and h.nom == "CLOCK_BOOTTIME"
    # Heure impossible (2 s avant la réception, ou après) : refusée.
    assert HorlogeCapteur(candidates).convertir(98.0, 100.0) is None
    assert HorlogeCapteur(candidates).convertir(100.2, 100.0) is None
    assert HorlogeCapteur(candidates).convertir(None, 100.0) is None


FAUX_RPICAM = textwrap.dedent("""
    import sys, time
    args = sys.argv[1:]
    if "--refuser" in args and "--metadata" in args:
        sys.exit(1)                                   # vieille version qui ne connaît pas --metadata
    meta = open(args[args.index("--metadata") + 1], "w") if "--metadata" in args else None
    W, H = 64, 8
    for k in range(15):
        t_prise = time.monotonic_ns() - 40_000_000     # image prise il y a 40 ms (CLOCK_MONOTONIC)
        sys.stdout.buffer.write(bytes([k]) * (W * H * 3 // 2))
        sys.stdout.buffer.flush()
        if meta:
            meta.write(f"ExposureTime=4000\\nSensorTimestamp={t_prise}\\nLux=300\\n\\n")
            meta.flush()
        time.sleep(0.03)
""")


def lire_tout(flux):
    images, vu = [], 0
    while True:
        r = flux.suivante(vu, delai=3.0)
        if r is None:
            return images
        image, t, vu = r
        images.append((int(image[0, 0]), t, flux.t_reception))


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="tuyau /dev/fd : Linux (le Pi) seulement")
def test_flux_date_les_images_a_la_prise_de_vue(tmp_path):
    faux = tmp_path / "faux_rpicam.py"
    faux.write_text(FAUX_RPICAM, encoding="utf-8")
    flux = Flux([sys.executable, str(faux)], 64, 8, metadonnees=True)
    flux.start()
    images = lire_tout(flux)
    assert len(images) >= 5
    assert flux.horodatage == "capteur"
    assert 0.035 <= flux.retard_median_s() <= 0.2
    assert all(t < t_rec for _, t, t_rec in images)


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="tuyau /dev/fd : Linux (le Pi) seulement")
def test_flux_repli_si_metadata_refuse(tmp_path):
    faux = tmp_path / "faux_rpicam.py"
    faux.write_text(FAUX_RPICAM, encoding="utf-8")
    flux = Flux([sys.executable, str(faux), "--refuser"], 64, 8, metadonnees=True)
    flux.start()
    images = lire_tout(flux)
    assert len(images) >= 5 and flux.horodatage == "réception" and not flux.metadonnees


def test_flux_sans_metadonnees_partout(tmp_path):
    # Sans métadonnées (ffmpeg, Windows) : heure de réception moins 20 ms.
    faux = tmp_path / "faux_rpicam.py"
    faux.write_text(FAUX_RPICAM, encoding="utf-8")
    flux = Flux([sys.executable, str(faux)], 64, 8, metadonnees=False)
    flux.start()
    images = lire_tout(flux)
    assert len(images) >= 5 and flux.horodatage == "réception"
    assert all(t_rec - t == pytest.approx(0.02) for _, t, t_rec in images)
