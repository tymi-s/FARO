"""Testy modulow eksploracji (bez sprzetu): uv run pytest tests/test_mapowanie.py"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

SRC = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SRC / "mapowanie"))
sys.path.insert(1, str(SRC / "tests" / "symulator"))

import eksploracja  # noqa: E402
import planowanie as pl  # noqa: E402
import robot  # noqa: E402
import slam  # noqa: E402
from swiat import Pokoj, scenariusz  # noqa: E402


def skan(pokoj, x, y, th, n=1300, ziarno=0):
    """Skan z postoju w ukladzie robota (bez brakow odczytu, z malym szumem)."""
    rng = np.random.default_rng(ziarno)
    phi = np.linspace(0, 2 * np.pi, n, endpoint=False) + rng.uniform(0, 0.02)
    d, _, _ = pokoj.promienie(np.full(n, x), np.full(n, y), th + phi)
    d = d + rng.normal(0, 0.005, n)
    ok = np.isfinite(d) & (d > 0.15) & (d < 12)
    return d[ok] * np.cos(phi[ok]), d[ok] * np.sin(phi[ok])


def test_okno_or_jak_petla():
    rng = np.random.default_rng(1)
    m = rng.random((20, 30)) < 0.1
    w = pl.rozszerz(m, -3, 2, -1, 4, poza=False)
    for y in range(20):
        for x in range(30):
            oczek = m[max(0, y - 1):y + 5, max(0, x - 3):x + 3].any()
            assert w[y, x] == oczek


def test_dijkstra_w_metrach():
    ny, nx = 5, 40
    przej = np.zeros((ny, nx), dtype=bool)
    przej[2, 1:-1] = True                       # korytarz jednej komorki
    D, _, zamk = pl.dijkstra(bytearray(przej.ravel().tobytes()), nx, [1.0] * (ny * nx),
                             [(0.0, 2 * nx + 1, 0)], -1, krok=0.05)
    assert abs(D[2 * nx + 31] - 30 * 0.05) < 1e-9


def test_punkty_na_drodze():
    x = np.array([0.20, 0.20, -0.40, 0.0])      # przed robotem, przed i z boku, za robotem, przy boku
    y = np.array([0.00, 0.30, 0.00, 0.20])
    m = eksploracja.punkty_na_drodze(x, y, beta=0.0, zasieg=0.25)
    assert m.tolist() == [True, False, False, False]
    m = eksploracja.punkty_na_drodze(x, y, beta=math.pi / 2, zasieg=0.25)   # jazda w lewo
    assert m.tolist() == [False, False, False, True]


def test_obrys_bezpieczny_obejmuje_robota_i_martwa_strefe_lidaru():
    ob, o = robot.OBRYS_BEZPIECZNY, robot.OBRYS
    assert ob[0] <= o[0] and ob[1] >= o[1] and ob[2] <= o[2] and ob[3] >= o[3]
    assert ob[1] > robot.ZASIEG_MIN and -ob[0] > robot.ZASIEG_MIN
    assert ob[3] > robot.ZASIEG_MIN and -ob[2] > robot.ZASIEG_MIN
    assert ob[1] == -ob[0] == ob[3] == -ob[2]


def test_planer_uzywa_obrysu_bezpiecznego():
    """Okno obrysu w komorkach: +-(16 cm + margines) w kazdym kierunku (kratka 5 cm, zaokraglane ostroznie)."""
    k = 0.05
    n = math.ceil((robot.OBRYS_BEZPIECZNY[1] + pl.MARGINES) / k - 1e-9)
    assert pl.okno_obrysu(k, pl.MARGINES) == (-n, n, -n, n)


def test_katy_padania():
    y = np.linspace(-1.5, 1.5, 300)
    cos_pad, kropka = slam.katy_padania(np.ones_like(y), y)          # sciana x = 1 m
    prawda = 1 / np.sqrt(1 + y ** 2)
    assert np.abs(cos_pad - prawda)[np.abs(y) < 1.0].max() < 0.1
    assert not kropka[np.abs(y) < 1.0].any()


def test_dopasowanie_odnajduje_polozenie():
    pokoj = Pokoj(scenariusz("pokoj_L"))
    m = slam.Mapa()
    x0, y0 = 1.2, 1.5
    m.dodaj_skan((0.0, 0.0, 0.0), *skan(pokoj, x0, y0, 0.0))
    # robot przejechal 0,5 m do przodu i 3 cm w bok, obrocil sie o 1 st.; przewidywanie mowi 0,6 m
    px, py = skan(pokoj, x0 + 0.5, y0 + 0.03, math.radians(1.0), ziarno=1)
    d = m.dopasuj_po_ruchu(px, py, (0.0, 0.0, 0.0), 0.0, 0.6, 0.0)
    x, y, th = d["poza"]
    assert abs(x - 0.5) < 0.015 and abs(y - 0.03) < 0.015 and abs(math.degrees(th) - 1.0) < 0.3
    assert d["zgodnosc"] > slam.DOBRA_ZGODNOSC


def test_dopasowanie_gdy_robot_utknal():
    pokoj = Pokoj(scenariusz("pokoj_L"))
    m = slam.Mapa()
    m.dodaj_skan((0.0, 0.0, 0.0), *skan(pokoj, 1.2, 1.5, 0.0))
    px, py = skan(pokoj, 1.2, 1.5, 0.0, ziarno=2)               # robot sie nie ruszyl
    d = m.dopasuj_po_ruchu(px, py, (0.0, 0.0, 0.0), math.pi / 2, 0.55, 0.0)
    assert math.hypot(*d["poza"][:2]) < 0.02


def test_planer_jedzie_do_nieznanego():
    pokoj = Pokoj(scenariusz("korytarz"))
    m = slam.Mapa()
    m.dodaj_skan((0.0, 0.0, 0.0), *skan(pokoj, 0.6, 0.8, 0.0), obrys=(-0.16, 0.04, -0.11, 0.11))
    p = pl.Planer(m)
    ruch = p.plan((0.0, 0.0, 0.0))
    assert ruch["typ"] == "ruch"
    assert math.cos(ruch["kierunek"]) > 0.5                  # dalsza czesc korytarza jest przed robotem
    assert pl.MIN_ODCINEK - 0.04 <= ruch["dlugosc"] <= pl.MAX_ODCINEK + 0.04     # do srodka komorki


def test_przegrzanie_przerywa(monkeypatch):
    e = eksploracja.Eksploracja(eksploracja.argumenty([]), None, None, None)
    monkeypatch.setattr(eksploracja.robot, "temperatura", lambda: 80.0)
    with pytest.raises(eksploracja.PrzegrzanieError):
        e.sprawdz_temp()
    monkeypatch.setattr(eksploracja.robot, "temperatura", lambda: 55.0)
    e._t_temp = -1e9
    e.sprawdz_temp()
    assert e.temp_max == 80.0          # maksimum zostaje, mimo chwilowego spadku


def test_brak_odczytu_temperatury_nie_przerywa(monkeypatch):
    e = eksploracja.Eksploracja(eksploracja.argumenty([]), None, None, None)
    monkeypatch.setattr(eksploracja.robot, "temperatura", lambda: None)
    e.sprawdz_temp()
    assert e.temp_max is None


class LidarZPrzerwa:
    """Atrapa lidaru: ostatni pomiar jest stary przez kilka pierwszych pytan, potem swiezy."""

    def __init__(self, stary_n):
        self.n, self.stary_n = 0, stary_n

    def wiek(self):
        self.n += 1
        return 0.55 if self.n <= self.stary_n else 0.02


def zegar_testowy(monkeypatch):
    t = [0.0]
    monkeypatch.setattr(eksploracja, "czas", lambda: t[0])
    monkeypatch.setattr(eksploracja, "czekaj", lambda s: t.__setitem__(0, t[0] + s))


def test_czeka_na_swiezy_lidar_przed_jazda(monkeypatch):
    zegar_testowy(monkeypatch)
    lidar = LidarZPrzerwa(stary_n=10)
    e = eksploracja.Eksploracja(eksploracja.argumenty([]), None, None, lidar)
    monkeypatch.setattr(e, "sprawdz_temp", lambda: None)
    assert e.czekaj_na_lidar()
    assert lidar.n > 10                              # poczekal, az dane sie odnowia
    assert 0.1 < e.czekanie_lidar[0] < eksploracja.LIDAR_CZEKAJ_MAX


def test_martwy_lidar_nie_blokuje_na_zawsze(monkeypatch):
    zegar_testowy(monkeypatch)
    e = eksploracja.Eksploracja(eksploracja.argumenty([]), None, None, LidarZPrzerwa(stary_n=10 ** 9))
    monkeypatch.setattr(e, "sprawdz_temp", lambda: None)
    assert not e.czekaj_na_lidar()                   # po limicie oddaje sterowanie (jazda zatrzyma sie sama)
    assert abs(e.czekanie_lidar[0] - eksploracja.LIDAR_CZEKAJ_MAX) < 0.05


def test_swiezy_lidar_nie_opoznia_jazdy(monkeypatch):
    zegar_testowy(monkeypatch)
    e = eksploracja.Eksploracja(eksploracja.argumenty([]), None, None, LidarZPrzerwa(stary_n=0))
    monkeypatch.setattr(e, "sprawdz_temp", lambda: None)
    assert e.czekaj_na_lidar()
    assert e.czekanie_lidar == []
