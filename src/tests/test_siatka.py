"""Testy siatki punktow pomiarowych (bez sprzetu): uv run pytest tests/test_siatka.py"""
import itertools
import math
import sys
from pathlib import Path

import numpy as np

SRC = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SRC / "mapowanie"))
sys.path.insert(1, str(SRC / "tests" / "symulator"))

import siatka  # noqa: E402
import slam  # noqa: E402
from robot import OBRYS  # noqa: E402
from swiat import Pokoj, _w_wielokacie, prostokat  # noqa: E402


def mapa_pokoju(sc, start, postoje, ziarno=0):
    """Mapa zajetosci ze skanow z kilku postojow o znanym polozeniu. start = (x, y, kurs [st.]) robota
    w ukladzie pokoju; postoje = punkty (x, y) w ukladzie pokoju, robot nie obraca sie (jak w eksploracji)."""
    pokoj = Pokoj(sc)
    rng = np.random.default_rng(ziarno)
    sk = math.radians(start[2])
    m = slam.Mapa()
    n = 1300
    for wx, wy in [start[:2]] + list(postoje):
        phi = np.linspace(0, 2 * np.pi, n, endpoint=False)
        d, _, _ = pokoj.promienie(np.full(n, wx), np.full(n, wy), sk + phi)
        d = d + rng.normal(0, 0.005, n)
        ok = np.isfinite(d) & (d > 0.15) & (d < 12)
        dx, dy = wx - start[0], wy - start[1]
        poza = (math.cos(sk) * dx + math.sin(sk) * dy, -math.sin(sk) * dx + math.cos(sk) * dy, 0.0)
        m.dodaj_skan(poza, d[ok] * np.cos(phi[ok]), d[ok] * np.sin(phi[ok]), obrys=OBRYS)
    return m


def obrys_w_pokoju(start, x, y):
    """Rogi obrysu robota stojacego w wezle (x, y) ukladu mapy, w ukladzie pokoju."""
    xt, xp, ymin, ymax = OBRYS
    rx, ry = np.array([xp, xp, xt, xt]) + x, np.array([ymin, ymax, ymax, ymin]) + y
    sk = math.radians(start[2])
    return start[0] + math.cos(sk) * rx - math.sin(sk) * ry, start[1] + math.sin(sk) * rx + math.cos(sk) * ry


def test_kierunek_scian():
    rng = np.random.default_rng(1)
    t = np.arange(0, 1, 0.004)
    obwod = np.concatenate([np.column_stack([4 * t, 0 * t]), np.column_stack([4 + 0 * t, 3 * t]),
                            np.column_stack([4 * t, 3 + 0 * t]), np.column_stack([0 * t, 3 * t])])
    k = slam.KOMORKA
    for kat in (-30.0, -12.5, 0.0, 3.0, 20.0, 44.0):
        a = math.radians(kat)
        x = obwod[:, 0] * math.cos(a) - obwod[:, 1] * math.sin(a) + rng.normal(0, 0.01, len(obwod))
        y = obwod[:, 0] * math.sin(a) + obwod[:, 1] * math.cos(a) + rng.normal(0, 0.01, len(obwod))
        komorki = np.unique(np.column_stack([np.floor(x / k), np.floor(y / k)]), axis=0)   # jak komorki mapy
        wynik = math.degrees(siatka.kierunek_scian((komorki[:, 0] + 0.5) * k, (komorki[:, 1] + 0.5) * k))
        assert abs((wynik - kat + 45) % 90 - 45) < 1.0, (kat, wynik)


def test_siatka_w_obroconym_pokoju():
    sc = {"pokoj": prostokat(0, 0, 3.0, 2.4), "bryly": [], "kola": [], "niskie": []}
    start = (1.0, 1.2, 12.0)                         # robot stal na starcie ukosnie do scian
    m = mapa_pokoju(sc, start, [(2.0, 1.2), (1.5, 0.7), (1.5, 1.7)])
    s = siatka.zbuduj_siatke(m, krok=0.5)
    assert abs(math.degrees(s["kat"]) + 12.0) < 1.0  # linie siatki rownolegle do scian
    w = s["wezly"]
    assert len(w) >= 15
    assert [e["id"] for e in w] == list(range(1, len(w) + 1))
    assert all(math.isfinite(e["droga_od_startu_m"]) for e in w)
    wnetrze = prostokat(0.03, 0.03, 2.97, 2.37)      # caly robot w pokoju, co najmniej 3 cm od scian
    for e in w:
        assert _w_wielokacie(*obrys_w_pokoju(start, e["x"], e["y"]), wnetrze).all(), e
    odstep = min(math.hypot(a["x"] - b["x"], a["y"] - b["y"]) for a, b in itertools.combinations(w, 2))
    assert odstep >= 0.5 - 0.003
    c, s_ = math.cos(s["kat"]), math.sin(s["kat"])
    for e in w[1:]:                                  # wezly nie sa przesuwane: wszystkie dokladnie na siatce
        dx, dy = e["x"] - w[0]["x"], e["y"] - w[0]["y"]
        u, v = (c * dx + s_ * dy) / 0.5, (-s_ * dx + c * dy) / 0.5
        assert abs(u - round(u)) < 0.01 and abs(v - round(v)) < 0.01, e
    wg_miejsca = {(e["wiersz"], e["kolumna"]): e for e in w}
    sasiedzi = 0
    for (r, k), e in wg_miejsca.items():
        for dr, dk in ((1, 0), (0, 1)):
            n = wg_miejsca.get((r + dr, k + dk))
            if n:
                sasiedzi += 1
                assert abs(math.hypot(e["x"] - n["x"], e["y"] - n["y"]) - 0.5) < 0.003
    assert sasiedzi >= 10


def test_wezly_omijaja_mebel():
    szafka = (1.3, 1.0, 1.9, 1.5)
    sc = {"pokoj": prostokat(0, 0, 3.2, 2.6), "bryly": [prostokat(*szafka)], "kola": [], "niskie": []}
    start = (0.6, 0.6, 0.0)
    m = mapa_pokoju(sc, start, [(2.6, 0.6), (2.6, 2.0), (0.6, 2.0)])
    s = siatka.zbuduj_siatke(m, krok=0.5)
    assert len(s["wezly"]) >= 12
    for e in s["wezly"]:
        rx, ry = obrys_w_pokoju(start, e["x"], e["y"])
        odstep = max(szafka[0] - rx.max(), rx.min() - szafka[2], szafka[1] - ry.max(), ry.min() - szafka[3])
        assert odstep >= 0.03, e                      # robot w wezle nie dotyka szafki
    # punkty siatki na szafce albo tuz przy niej sa pominiete (bez pomiaru)
    przy_szafce = [p for p in s["pominiete"]
                   if szafka[0] - 0.3 <= start[0] + p["x"] <= szafka[2] + 0.3
                   and szafka[1] - 0.3 <= start[1] + p["y"] <= szafka[3] + 0.3]
    assert przy_szafce


def test_wczytanie_mapy_z_eksploracji(tmp_path):
    sc = {"pokoj": prostokat(0, 0, 3.0, 2.0), "bryly": [], "kola": [], "niskie": []}
    m = mapa_pokoju(sc, (1.0, 1.0, 0.0), [])
    ys, xs = np.nonzero(m.obserwowane)                # zapis jak w eksploracja.zapisz
    y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
    np.savez_compressed(tmp_path / "mapa_zajetosci.npz", L=m.L[y0:y1, x0:x1],
                        obserwowane=m.obserwowane[y0:y1, x0:x1], wirtualne=m.wirtualne[y0:y1, x0:x1],
                        x0=m.p0 + x0 * m.k, y0=m.p0 + y0 * m.k, komorka=m.k,
                        prog_zajete=slam.PROG_ZAJETE, prog_wolne=slam.PROG_WOLNE)
    w = siatka.wczytaj_mape(tmp_path)
    assert np.array_equal(w.L, m.L)
    assert np.array_equal(w.obserwowane, m.obserwowane)
