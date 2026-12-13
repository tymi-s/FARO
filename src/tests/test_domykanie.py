"""Testy widoku granic i domykania pokrycia (bez sprzetu): uv run pytest tests/test_domykanie.py"""
import math
import sys
from pathlib import Path

import numpy as np

SRC = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SRC / "mapowanie"))
sys.path.insert(1, str(SRC / "tests" / "symulator"))

import planowanie as pl  # noqa: E402
import slam  # noqa: E402
from swiat import prostokat  # noqa: E402
from test_siatka import mapa_pokoju  # noqa: E402

# pokoj w ksztalcie L bez mebli: dol 5 x 2,5 m, lewe skrzydlo 3 x 2 m (uklad pokoju)
POKOJ_L = {"pokoj": [(0, 0), (5, 0), (5, 2.5), (3, 2.5), (3, 4.5), (0, 4.5)], "bryly": [], "kola": [], "niskie": []}


def mapa_syntetyczna(wolne, zajete):
    """Mapa z prostokatow (x0, y0, x1, y1) [m, uklad mapy]: wolne i zajete komorki, reszta nieznana.
    Przeszkody sa 'dobrze obejrzane', zeby nie byly celem dogladania."""
    m = slam.Mapa()
    m.L[:] = 0.0
    m.obserwowane[:] = False
    for wartosc, prostokaty in ((-2.0, wolne), (2.0, zajete)):
        for x0, y0, x1, y1 in prostokaty:
            iy0, ix0 = m.komorka(x0, y0)
            iy1, ix1 = m.komorka(x1, y1)
            m.L[iy0:iy1, ix0:ix1] = wartosc
            m.obserwowane[iy0:iy1, ix0:ix1] = True
            if wartosc > 0:
                m.dobre[iy0:iy1, ix0:ix1] = True
    return m


def jedz_po_mapie(planer, poza, tryb, maks=150):
    """Idealna jazda po stalej mapie: robot przejezdza dokladnie zaplanowane odcinki."""
    ruchy = []
    for _ in range(maks):
        r = planer.plan(poza, tryb)
        if r["typ"] == "koniec":
            return poza, ruchy, r["powod"]
        poza = (poza[0] + r["dlugosc"] * math.cos(r["kierunek"]), poza[1] + r["dlugosc"] * math.sin(r["kierunek"]), 0.0)
        planer.odwiedz(poza)
        ruchy.append(r)
    return poza, ruchy, "limit"


def test_zakazany_kierunek_odjazdu_jest_pomijany():
    """Odjazd od przeszkody: gdy zabezpieczenie odrzuci kierunek (zakaz_kierunku), planer wybiera inny,
    np. boczny, zamiast powtarzac ten sam ruch."""
    m = slam.Mapa()
    p = pl.Planer(m)
    ny, nx = 21, 21
    przej = np.zeros((ny, nx), dtype=bool)
    przej[10, 11:16] = True          # wolne w prawo (wschod)
    przej[11:16, 10] = True          # wolne w gore (polnoc)
    s = {"przej": przej, "kolizja": np.zeros_like(przej), "zaj": np.zeros_like(przej), "y0": 0, "x0": 0}
    d1 = p._ucieczka(s, (10, 10))[0]
    p.zakaz_kierunku(d1)
    d2 = p._ucieczka(s, (10, 10))[0]
    assert d2 != d1
    p.zakaz_kierunku(d2)
    assert p._ucieczka(s, (10, 10)) is None


def test_tarcza_jak_petla():
    rng = np.random.default_rng(1)
    maska = rng.random((40, 50)) < 0.03
    for r in (1, 3, 6):
        wzor = np.zeros_like(maska)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dy * dy + dx * dx <= r * r:
                    wzor |= pl._przesun(maska, dy, dx, False)
        assert np.array_equal(pl.tarcza(maska, r), wzor)


def test_widok_nie_liczy_krawedzi_cienia():
    """Robot stoi przy rogu; skrzydlo pokoju za rogiem jest w cieniu. Granica cienia jest blisko robota
    (stara regula: do 0,6 m po wolnym = obejrzana), ale ze swojego miejsca robot nie widzi nic za nia:
    jego komorka nie moze byc miejscem obserwacji. Miejsca z widokiem w glab cienia istnieja."""
    start = (3.40, 2.10, 0.0)                       # 0,53 m od rogu (3; 2,5)
    m = mapa_pokoju(POKOJ_L, start, [])
    p = pl.Planer(m)
    s = p.przestrzen((0.0, 0.0, 0.0))
    etyk, rozm = p._granice(s)
    ny, nx = etyk.shape
    gy, gx = np.nonzero(etyk >= 0)
    xs, ys = m.srodek(gx + s["x0"]) + start[0], m.srodek(gy + s["y0"]) + start[1]    # uklad pokoju
    w_cieniu = np.unique(etyk[gy, gx][(ys > 2.55) & (xs > 1.5)])      # granice w skrzydle za rogiem
    assert len(w_cieniu)
    w = np.isin(etyk[gy, gx], w_cieniu)
    blisko = np.maximum(np.abs(xs - start[0]), np.abs(ys - start[1]))[w].min()
    assert blisko <= 0.6                             # stara regula (do 12 komorek po wolnym, 8-sasiedztwo)
    #                                                  uznalaby stad te granice za obejrzana
    idx, e, d = p._widok(s, etyk, pl.R_OBSERWACJI)
    ri = s["robot"][0] * nx + s["robot"][1]
    assert not np.any((idx == ri) & np.isin(e, w_cieniu))
    assert np.isin(e, w_cieniu).any()                # ale jest skad zajrzec w cien


def test_eksploracja_zaglada_za_rog_zamiast_odrzucac_granice():
    """Na stalej mapie robot jedzie w strone skrzydla za rogiem, zamiast odrzucic jego granice."""
    start = (3.40, 2.10, 0.0)
    m = mapa_pokoju(POKOJ_L, start, [])
    p = pl.Planer(m)
    p.odwiedz((0.0, 0.0))
    poza, ruchy, powod = jedz_po_mapie(p, (0.0, 0.0, 0.0), "granice", maks=20)
    assert ruchy
    najdalej = max(pt[1] for pt in p.trasa)          # y mapy = y pokoju - 2,10
    assert najdalej + start[1] > 2.8                 # robot wjechal w skrzydlo (y pokoju > 2,8 m)


def test_domykanie_objezdza_nieodwiedzone_miejsca():
    """Pokoj 4 x 2,6 m zmapowany w calosci, robot byl tylko w lewej czesci: domykanie objezdza reszte."""
    sc = {"pokoj": prostokat(0, 0, 4.0, 2.6), "bryly": [], "kola": [], "niskie": []}
    start = (0.8, 1.3, 0.0)
    m = mapa_pokoju(sc, start, [(1.6, 1.3), (2.4, 1.3), (3.2, 1.3), (2.0, 0.6), (2.0, 2.0)])
    m.dobre[:] = True                                # na stalej mapie przeszkody nie zmienia oceny
    p = pl.Planer(m)
    for x, y in ((0.0, 0.0), (0.3, 0.0)):
        p.odwiedz((x, y))
    poza, ruchy, powod = jedz_po_mapie(p, (0.3, 0.0, 0.0), "domykanie")
    assert powod.startswith("pokrycie domkniete"), powod
    assert ruchy and all(r["powod"].startswith("domykanie") for r in ruchy)
    s = p.przestrzen(poza)
    dost = pl.zalej(s["przej"], s["robot"])
    odw = pl.maska_toru(m, s["y0"], s["x0"], dost.shape, p.trasa, pl.PROMIEN_ODWIEDZIN)
    assert (dost & odw).sum() >= 0.9 * dost.sum()
    poza, _, powrot = jedz_po_mapie(p, poza, "start")
    assert powrot == "robot na starcie"


def test_domykanie_odpuszcza_miejsce_ktorego_nie_widac():
    """Stala mapa: nieznane za granica nigdy sie nie odslania (jak za szyba). Robot oglada je z bliska
    MAX_PROB razy, zapisuje powod w dzienniku i konczy domykanie."""
    m = mapa_syntetyczna(wolne=[(-1.0, -1.0, 1.5, 1.0)],
                         zajete=[(-1.1, -1.1, 1.6, -1.0), (-1.1, 1.0, 1.6, 1.1), (-1.1, -1.1, -1.0, 1.1),
                                 (1.5, -1.1, 1.6, -0.3), (1.5, 0.3, 1.6, 1.1)])   # przerwa w scianie x = 1,5
    p = pl.Planer(m)
    p.odwiedz((0.0, 0.0))
    poza, ruchy, powod = jedz_po_mapie(p, (0.0, 0.0, 0.0), "domykanie")
    assert powod != "limit" and len(ruchy) < 40
    niepewne = [d for d in p.dziennik if d["typ"] == "niepewne"]
    assert niepewne and "nadal niepewne" in niepewne[0]["powod"]
    assert any(r["powod"] == "domykanie: miejsce niepewne z bliska" for r in ruchy)
    assert max(x for x, _ in p.trasa) > 0.6          # robot podjechal do przerwy w scianie


def test_odcinek_w_waskim_przejsciu():
    """Robot w przejsciu tak waskim, ze zadna komorka nie ma wszystkich sasiadow przejezdnych, a do celu
    trzeba sie najpierw przesunac o komorke: planer i tak znajduje odcinek (krotki ustawiajacy)."""
    k = 0.05
    przej = np.zeros((30, 30), dtype=bool)
    przej[10:12, 2:16] = True                        # korytarz poziomy, 2 komorki
    przej[11:28, 15:17] = True                       # korytarz pionowy, 2 komorki, przesuniety
    m = slam.Mapa()
    p = pl.Planer(m)
    s = {"przej": przej}
    ny, nx = przej.shape
    D, _, zamk = pl.dijkstra(bytearray(przej.ravel().tobytes()), nx, [1.0] * (ny * nx),
                             [(0.0, 27 * nx + 15, 0)], 10 * nx + 14, k)
    odc = p._odcinek(s, D, zamk, (10, 14), pl.MIN_ODCINEK)
    assert odc is not None and odc[0] <= D[10 * nx + 14] - pl.MIN_POPRAWA


def test_wyjazd_z_ciasnego_miejsca():
    """Robot stoi w kieszeni odcietej od reszty mapy (np. miedzy nogami stolu, ktore po kolejnych skanach
    urosly): przejscie jest wezsze niz obrys z marginesem planowania, ale robot sie w nim miesci. Zamiast
    konczyc, planer wyjezdza prostym odcinkiem z twardym marginesem i objezdza reszte pokoju."""
    m = mapa_syntetyczna(wolne=[(-1.0, -1.0, 2.5, 1.0)],
                         zajete=[(-1.1, -1.1, 2.6, -1.0), (-1.1, 1.0, 2.6, 1.1), (-1.1, -1.1, -1.0, 1.1),
                                 (2.5, -1.1, 2.6, 1.1),
                                 (0.45, -1.0, 0.55, -0.23), (0.45, 0.23, 0.55, 1.0)])  # scianka z przerwa 0,46 m
    p = pl.Planer(m, start=(1.5, 0.0))              # start po drugiej stronie scianki
    p.odwiedz((1.5, 0.0))
    p.odwiedz((0.0, 0.0))
    s = p.przestrzen((0.0, 0.0, 0.0))
    st = p._komorka_startu(s)
    assert not pl.zalej(s["przej"], s["robot"])[st]  # kieszen robota jest odcieta od startu
    poza, ruchy, powod = jedz_po_mapie(p, (0.0, 0.0, 0.0), "domykanie", maks=60)
    assert any(r["powod"] == "wyjazd z ciasnego miejsca" for r in ruchy)
    assert max(x for x, _ in p.trasa[2:]) > 1.2      # robot wyjechal z kieszeni i objechal druga czesc
    assert powod.startswith("pokrycie domkniete"), powod
