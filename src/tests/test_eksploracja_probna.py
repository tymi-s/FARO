"""Test raportu pokrycia probnej eksploracji (bez sprzetu): uv run pytest tests/test_eksploracja_probna.py"""
import csv
import json
import sys
from pathlib import Path

import numpy as np

SRC = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SRC / "mapowanie"))
sys.path.insert(1, str(SRC / "tests" / "symulator"))

import eksploracja_probna as ep  # noqa: E402
import slam  # noqa: E402
from swiat import prostokat  # noqa: E402
from test_siatka import mapa_pokoju  # noqa: E402


def zapisz_eksploracje(folder, m, postoje, powod="mapa kompletna: test"):
    """Zapis jak w eksploracja.zapisz: mapa_zajetosci.npz, klatki.csv i info.json."""
    ys, xs = np.nonzero(m.obserwowane)
    y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
    np.savez_compressed(folder / "mapa_zajetosci.npz", L=m.L[y0:y1, x0:x1],
                        obserwowane=m.obserwowane[y0:y1, x0:x1], wirtualne=m.wirtualne[y0:y1, x0:x1],
                        x0=m.p0 + x0 * m.k, y0=m.p0 + y0 * m.k, komorka=m.k,
                        prog_zajete=slam.PROG_ZAJETE, prog_wolne=slam.PROG_WOLNE)
    with open(folder / "klatki.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["nr", "x", "y", "zgodnosc", "poprawka_m"])
        for i, (x, y) in enumerate(postoje):
            w.writerow([i, x, y, "" if i == 0 else 0.98, "" if i == 0 else 0.03])
    (folder / "info.json").write_text(json.dumps({"wyniki": {"powod": powod, "droga_m": 3.0, "czas_s": 60.0}}))


def test_raport_pokrycia(tmp_path):
    sc = {"pokoj": prostokat(0, 0, 4.0, 2.6), "bryly": [], "kola": [], "niskie": []}
    start = (0.8, 1.3, 0.0)
    postoje_pokoju = [(1.6, 1.3), (2.4, 1.3), (3.2, 1.3)]
    m = mapa_pokoju(sc, start, postoje_pokoju)
    # robot przejechal tylko pierwsza polowe toru: postoje w ukladzie mapy (x do przodu, y w lewo)
    tor = [(0.0, 0.0), (0.8, 0.0), (1.6, 0.0)]
    zapisz_eksploracje(tmp_path, m, tor)
    w = ep.raport(tmp_path)
    assert (tmp_path / "pokrycie.png").exists() and (tmp_path / "pokrycie.json").exists()
    assert w["postojow"] == 3
    assert w["odwiedzone_m2"] <= w["dostepne_m2"] <= w["wolne_m2"] <= w["zobaczone_m2"]
    assert w["dostepne_m2"] > 3.0
    assert 0 < w["odwiedzone_proc"] < 100                   # tor nie objal calego pokoju
    assert w["nieodwiedzone_plamy"]                          # a nieodwiedzona czesc jest opisana
    assert w["zgodnosc_mediana"] == 0.98 and w["poprawka_max_cm"] == 3.0

    # ten sam pokoj, tor przez caly pokoj: odwiedzone wyraznie wiecej
    pelny = tmp_path / "pelny"
    pelny.mkdir()
    zapisz_eksploracje(pelny, m, [(0.0, 0.0), (0.8, 0.0), (1.6, 0.0), (2.4, 0.0), (2.4, 0.6), (0.0, 0.6),
                                  (0.0, -0.6), (2.4, -0.6)])
    assert ep.raport(pelny)["odwiedzone_proc"] > w["odwiedzone_proc"] + 20
