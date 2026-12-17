"""Testy kalibracji jazdy, balansu kol, mapy 40 x 40 m i promienia domykania (bez sprzetu):
uv run pytest tests/test_kalibracja.py"""
import sys
from pathlib import Path

import numpy as np
import pytest

SRC = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SRC / "mapowanie"))
sys.path.insert(1, str(SRC / "tests"))

import kalibracja_jazdy as kj  # noqa: E402
import planowanie as pl  # noqa: E402
import robot  # noqa: E402
import slam  # noqa: E402
from test_domykanie import jedz_po_mapie, mapa_syntetyczna  # noqa: E402


class Zegar:
    """Czas wirtualny: robot.czas() i robot.czekaj() w testach nie czekaja naprawde."""

    def __init__(self):
        self.t = 0.0

    def czas(self):
        return self.t

    def czekaj(self, s):
        self.t += max(0.0, s)


class Silnik:
    value = 0.0

    def stop(self):
        self.value = 0.0


class Model:
    """Naped z niezrownowazonymi kolami: predkosc kola = wzmocnienie (osobno do przodu i do tylu) * moc;
    predkosc obrotu proporcjonalna do roznicy predkosci prawej i lewej strony [st./s]. Zyroskop calkuje ja
    w czasie wirtualnym (z szumem)."""

    def __init__(self, zegar, g_przod, g_tyl, k=220.0, szum=0.0, ziarno=0):
        self.zegar, self.g_przod, self.g_tyl, self.k = zegar, g_przod, g_tyl, k
        self.naped = robot.Naped.__new__(robot.Naped)
        self.naped.kola = [Silnik() for _ in range(4)]
        self.naped.moc_kol = (0.0,) * 4
        self.naped.balans = {"przod": 0.0, "tyl": 0.0}
        self.yaw, self.t = 0.0, 0.0
        self.szum, self.rng = szum, np.random.default_rng(ziarno)
        self.blad, self.postoj = None, True

    def omega(self):
        v = [(gp if u >= 0 else gt) * u for u, gp, gt in
             zip((kolo.value for kolo in self.naped.kola), self.g_przod, self.g_tyl)]
        return self.k * ((v[1] + v[3]) - (v[0] + v[2])) / 2       # prawe - lewe (fl, fr, rl, rr)

    # interfejs Zyroskop
    def kurs(self):
        t = self.zegar.t
        self.yaw += self.omega() * (t - self.t)
        self.t = t
        return self.yaw + self.szum * self.rng.standard_normal()

    def kalibruj(self, s):
        self.kurs()
        self.zegar.czekaj(s)
        self.kurs()
        self.yaw = 0.0
        return 0.0

    def ustaw_postoj(self, p):
        self.postoj = p

    def swiezy(self, maks_wiek=0.5):
        return True


class Lidar:
    blad = None

    def swiezy(self, maks_wiek=0.5):
        return True


class Eks:
    def __init__(self, model, zajete=False):
        self.naped, self.zyro, self.lidar = model.naped, model, Lidar()
        self.v = {"przod": 0.28, "tyl": 0.28, "bok": 0.22, "skos": 0.18}
        self.zajete = zajete
        self.obroty = []

    def droga_zajeta(self, beta, zasieg=None, t_start=None, v=None):
        return self.zajete

    def czekaj_na_lidar(self):
        return True

    def sprawdz_temp(self):
        pass

    def obroc(self, kat):
        self.zyro.kurs()
        self.zyro.yaw += kat
        self.obroty.append(kat)
        return kat


@pytest.fixture
def zegar(monkeypatch):
    z = Zegar()
    monkeypatch.setattr(robot, "czas", z.czas)
    monkeypatch.setattr(robot, "czekaj", z.czekaj)
    return z


def test_balans_tylko_wzdluz_osi():
    n = robot.Naped.__new__(robot.Naped)
    n.kola = [Silnik() for _ in range(4)]
    n.balans = {"przod": 0.05, "tyl": -0.03}
    assert n.balans_kierunku(1.0, 0.0) == 0.05
    assert n.balans_kierunku(1.0, 0.3) == 0.05            # 16,7 st. od osi
    assert n.balans_kierunku(-1.0, 0.1) == -0.03
    assert n.balans_kierunku(0.0, 1.0) == 0.0             # w bok
    assert n.balans_kierunku(0.7, 0.7) == 0.0             # skos
    assert n.balans_kierunku(0.0, 0.0) == 0.0             # obrot w miejscu
    n.ustaw(1.0, 0.0, 0.0, 0.5)
    fl, fr, rl, rr = (k.value for k in n.kola)
    assert fl == pytest.approx(0.5 * robot.KOR[0] * 1.05) and fr == pytest.approx(0.5 * robot.KOR[1] * 0.95)
    n.ustaw(0.0, 1.0, 0.0, 0.5)                           # w bok: bez balansu
    assert abs(n.kola[0].value) == pytest.approx(0.5 * robot.KOR[0])


@pytest.mark.parametrize("g_przod, g_tyl", [
    ((0.86, 1.00, 0.88, 1.00), (0.86, 1.00, 0.88, 1.00)),     # lewe kola slabsze w obu kierunkach
    ((0.90, 1.05, 0.92, 1.06), (1.02, 0.97, 1.03, 0.99)),     # do tylu odwrotnie i slabiej
])
def test_kalibracja_zbiega_do_progu(zegar, g_przod, g_tyl):
    m = Model(zegar, g_przod, g_tyl, szum=0.02)
    eks = Eks(m)
    w0 = {}
    for kier in kj.KIERUNKI:            # skret przed kalibracja
        w0[kier] = kj.przejazd(eks, kier, 0.5, 0.15)["w"]
    opis = kj.kalibruj(eks, 0.5, 0.15, wypisz=lambda *a: None)
    assert opis["status"] == "skret ponizej progu", opis
    assert len(opis["pary"]) <= 4
    for kier in kj.KIERUNKI:
        assert abs(w0[kier]) > 2.0                                  # bylo wyraznie krzywo
        assert abs(kj.przejazd(eks, kier, 0.5, 0.15)["w"]) < kj.PROG_OBROTU
    # lewe kola slabsze przy jezdzie do przodu: wiecej mocy dla lewych
    assert m.naped.balans["przod"] > 0


def test_kalibracja_robot_prosty(zegar):
    m = Model(zegar, (1 / robot.KOR[0], 1 / robot.KOR[1]) * 2, (1 / robot.KOR[0], 1 / robot.KOR[1]) * 2)
    opis = kj.kalibruj(Eks(m), 0.5, 0.15, wypisz=lambda *a: None)
    assert opis["status"] == "skret ponizej progu" and len(opis["pary"]) == 1
    assert m.naped.balans == {"przod": 0.0, "tyl": 0.0}


def test_kalibracja_bez_miejsca_nie_rusza(zegar):
    m = Model(zegar, (0.9, 1.1, 0.9, 1.1), (0.9, 1.1, 0.9, 1.1))
    m.naped.balans["przod"] = 0.02
    eks = Eks(m, zajete=True)
    opis = kj.kalibruj(eks, 0.5, 0.15, wypisz=lambda *a: None)
    assert opis["status"].startswith("przerwana")
    assert m.naped.balans == {"przod": 0.02, "tyl": 0.0}
    assert all(k.value == 0.0 for k in m.naped.kola)


def test_nachylenie_pomija_rozruch():
    t = np.arange(0, 1.3, 0.01)
    kurs = np.where(t < 0.4, 5.0 * t, 2.0 + 1.5 * (t - 0.4))
    assert kj.nachylenie(t, kurs) == pytest.approx(1.5)


def test_mapa_40_m_i_promien_w_mapie(capsys):
    m = slam.Mapa()
    assert m.n * m.k == pytest.approx(40.0)
    assert pl.Planer(m, max_promien=8.0).max_promien == 8.0
    p = pl.Planer(m, max_promien=30.0)
    assert p.max_promien == pytest.approx(slam.POLOWA - slam.ZASIEG_MAPY - pl.ZAPAS_BRZEGU)
    assert "nie miesci sie" in capsys.readouterr().out


def test_domykanie_nie_wychodzi_poza_promien():
    """Dlugi korytarz 10 m, robot na poczatku, max_promien 4 m: domykanie odwiedza plamy tylko w promieniu
    (przed poprawka z 16.12.2026 jechalo do konca korytarza)."""
    m = mapa_syntetyczna(wolne=[(-0.6, -0.6, 10.0, 0.6)],
                         zajete=[(-0.8, -0.8, 10.2, -0.6), (-0.8, 0.6, 10.2, 0.8), (-0.8, -0.8, -0.6, 0.8),
                                 (10.0, -0.8, 10.2, 0.8)])
    p = pl.Planer(m, max_promien=4.0)
    p.odwiedz((0.0, 0.0, 0.0))
    poza, ruchy, powod = jedz_po_mapie(p, (0.0, 0.0, 0.0), "domykanie")
    assert powod != "limit"
    assert ruchy, "domykanie powinno odwiedzic plamy w promieniu"
    xs = [x for x, _ in p.trasa]
    assert max(xs) <= 4.0 + 0.3
