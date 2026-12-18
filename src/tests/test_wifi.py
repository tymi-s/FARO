"""Testy pomiaru Wi-Fi, dojazdu do wezlow i interpolacji (bez sprzetu): uv run pytest tests/test_wifi.py"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

SRC = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SRC / "mapowanie"))
sys.path.insert(1, str(SRC / "tests" / "symulator"))

import mapa_wifi  # noqa: E402
import planowanie as pl  # noqa: E402
import pomiar_wifi as pw  # noqa: E402
import robot  # noqa: E402
import siatka  # noqa: E402
import slam  # noqa: E402
import wifi  # noqa: E402
from swiat import Pokoj, prostokat  # noqa: E402
from test_domykanie import jedz_po_mapie, mapa_syntetyczna  # noqa: E402

IW_LINK = """Connected to 9c:53:22:aa:bb:cc (on wlan0)
\tSSID: Dom_2G
\tfreq: 2437
\tRX: 1234567 bytes (8910 packets)
\tTX: 234567 bytes (1234 packets)
\tsignal: -57 dBm
\trx bitrate: 65.0 MBit/s MCS 7
\ttx bitrate: 72.2 MBit/s MCS 7 short GI

\tbss flags:\tshort-slot-time
\tdtim period:\t1
\tbeacon int:\t100
"""
PROC = """Inter-| sta-|   Quality        |   Discarded packets               | Missed | WE
 face | tus | link level noise |  nwid  crypt   frag  retry   misc | beacon | 22
 wlan0: 0000   53.  -57.  -256        0      0      0      0     12        0
"""
PING = """--- 192.168.1.1 ping statistics ---
5 packets transmitted, 4 received, 20% packet loss, time 812ms
rtt min/avg/max/mdev = 2.103/4.551/9.870/2.911 ms
"""
SKAN = """BSS 9c:53:22:aa:bb:cc(on wlan0) -- associated
\tfreq: 2437
\tsignal: -56.00 dBm
\tSSID: Dom_2G
BSS 12:34:56:78:9a:bc(on wlan0)
\tfreq: 2412
\tsignal: -81.00 dBm
\tSSID: Sasiad
"""


def test_parsowanie_odczytow():
    d = wifi.parsuj_iw_link(IW_LINK)
    assert d["polaczony"] and d["bssid"] == "9c:53:22:aa:bb:cc" and d["ssid"] == "Dom_2G"
    assert d["rssi_dbm"] == -57 and d["freq_mhz"] == 2437 and d["tx_mbit"] == 72.2 and d["rx_mbit"] == 65.0
    assert wifi.parsuj_iw_link("Not connected.\n") == {"polaczony": False}
    p = wifi.parsuj_proc_wireless(PROC)
    assert p == {"jakosc": 53.0, "poziom_dbm": -57.0, "szum_dbm": None}
    assert wifi.parsuj_proc_wireless("", "wlan0")["jakosc"] is None
    g = wifi.parsuj_ping(PING)
    assert g == {"utracone_proc": 20.0, "rtt_sr_ms": 4.551, "rtt_max_ms": 9.87}
    s = wifi.parsuj_skan(SKAN)
    assert [x["ssid"] for x in s] == ["Dom_2G", "Sasiad"] and s[1]["rssi_dbm"] == -81.0


def test_podsumowanie_serii():
    pr = [{"rssi_dbm": v} for v in (-60, -58, -59, None, -63)]
    r = wifi.podsumuj(pr)
    assert r["n"] == 4 and r["min"] == -63 and r["max"] == -58 and r["mediana"] == -59.5
    assert abs(r["srednia"] - (-60.0)) < 1e-9 and abs(r["odch"] - math.sqrt(14 / 3)) < 0.01
    assert wifi.podsumuj([{"rssi_dbm": None}])["n"] == 0


def test_dojazd_do_punktu():
    """Tryb 'punkt': robot dojezdza do wezla (takze w dowolnym kierunku na ostatnim odcinku) i staje blizej
    niz tolerancja; wezel w przeszkodzie = najblizsze miejsce, gdzie robot sie miesci."""
    m = mapa_syntetyczna([(-0.5, -0.5, 3.0, 2.5)], [(1.2, 0.0, 1.6, 2.5)])     # sciana z przejsciem u dolu
    m.L[m.komorka(0.0, 0.0)[0]:m.komorka(0.0, 0.6)[0], m.komorka(1.2, 0)[1]:m.komorka(1.6, 0)[1]] = -2.0
    p = pl.Planer(m)
    for cel in ((2.43, 1.87), (0.37, 1.21), (2.2, 0.2)):
        p.cel_punktu = cel
        poza, ruchy, powod = jedz_po_mapie(p, (0.0, 0.0, 0.0), "punkt")
        assert powod == "robot w punkcie", (cel, powod)
        assert math.hypot(poza[0] - cel[0], poza[1] - cel[1]) < pl.TOLERANCJA_PUNKTU
        assert ruchy[-1]["powod"] == "dojazd do punktu"
    p.cel_punktu = (1.4, 1.5)                                                   # w scianie
    poza, ruchy, powod = jedz_po_mapie(p, (0.0, 0.0, 0.0), "punkt")
    assert powod.startswith("robot przy punkcie"), powod
    assert math.hypot(poza[0] - 1.4, poza[1] - 1.5) < 0.6       # sciana 0,4 m + obrys 0,16 m + margines


def test_kolejnosc_wezlow():
    pkt = [(0.0, 0.0)] + [(x, y) for y in (0.0, 0.5, 1.0) for x in (0.5, 1.0, 1.5, 2.0)]
    D = np.array([[math.hypot(a[0] - b[0], a[1] - b[1]) for b in pkt] for a in pkt])
    kol, dl = pw.kolejnosc(D)
    assert sorted(kol) == list(range(1, len(pkt)))
    assert dl <= 6.0 + 1e-9                 # 11 krokow po 0,5 m + dojazd 0,5 m (wezykiem)
    D[0, 5] = D[5, 0] = np.inf              # wezel nieosiagalny jest pomijany
    kol, _ = pw.kolejnosc(D)
    assert 5 not in kol


def test_idw_i_gp():
    rng = np.random.default_rng(3)
    X = np.array([(x, y) for x in np.arange(0, 3.01, 0.5) for y in np.arange(0, 2.51, 0.5)])

    def f(x, y):
        return -45 - 6 * np.hypot(x - 3.5, y - 0.5) + 2 * np.sin(1.5 * y)
    y = f(X[:, 0], X[:, 1]) + rng.normal(0, 1.5, len(X))
    assert np.allclose(mapa_wifi.idw(X, y, X), y)          # IDW w punkcie pomiarowym = pomiar
    gp = mapa_wifi.GP(X, y)
    assert 0.3 < math.sqrt(gp.sn2) < 4.0                    # szum oszacowany z danych
    Q = np.column_stack([rng.uniform(0, 3, 200), rng.uniform(0, 2.5, 200)])
    mu, sd = gp.przewiduj(Q, std=True)
    assert np.sqrt(np.mean((mu - f(Q[:, 0], Q[:, 1])) ** 2)) < 1.5
    assert (sd > 0).all()
    wal = mapa_wifi.walidacja(X, y)
    assert wal["GP"]["rmse"] < wal["srednia (bez polozenia)"]["rmse"]
    assert wal["IDW p=2"]["rmse"] < wal["srednia (bez polozenia)"]["rmse"]
    assert len(wal["GP"]["bledy"]) == len(X)


def _eksploracja_syntetyczna(folder, sc, start, postoje):
    """Folder jak po eksploracji: punkty.npz, klatki.csv, info.json, mapa_zajetosci.npz ze skanow
    symulowanego pokoju w znanych polozeniach (robot sie nie obraca)."""
    pokoj = Pokoj(sc)
    rng = np.random.default_rng(0)
    sk = math.radians(start[2])
    m = slam.Mapa()
    kat_all, odl_all, klatki = [], [], []
    n = 1400
    i = 0
    for nr, (wx, wy) in enumerate([start[:2]] + list(postoje)):
        kat = np.linspace(0, 360, n, endpoint=False)               # kat lidaru [st.]
        phi = np.radians(robot.KAT_PRZODU - kat)                   # kierunek w ukladzie robota
        d, _, _ = pokoj.promienie(np.full(n, wx), np.full(n, wy), sk + phi)
        d = np.where(np.isfinite(d), d + rng.normal(0, 0.004, n), 0.0)
        ok = (d > 0.15) & (d < 12)
        dx, dy = wx - start[0], wy - start[1]
        poza = (math.cos(sk) * dx + math.sin(sk) * dy, -math.sin(sk) * dx + math.cos(sk) * dy, 0.0)
        px, py = robot.do_ukladu_robota(kat[ok], d[ok])
        m.dodaj_skan(poza, px, py, obrys=robot.OBRYS)
        kat_all.append(kat[ok])
        odl_all.append(d[ok])
        klatki.append({"nr": nr, "i0": i, "i1": i + int(ok.sum()), "x": poza[0], "y": poza[1], "kurs_deg": 0.0,
                       "faza": "eksploracja"})
        i += int(ok.sum())
    kat, odl = np.concatenate(kat_all), np.concatenate(odl_all)
    np.savez_compressed(folder / "punkty.npz", t=np.zeros(len(kat), np.float32),
                        kat_cst=np.round(kat * 100).astype(np.uint16), odl_mm=np.round(odl * 1000).astype(np.uint16),
                        jakosc=np.full(len(kat), 15, np.uint8), nr_obrotu=np.zeros(len(kat), np.uint32))
    with open(folder / "klatki.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(klatki[0]))
        w.writeheader()
        w.writerows(klatki)
    info = {"robot": {"KAT_PRZODU": robot.KAT_PRZODU, "LIDAR_ZGODNIE_Z_ZEGAREM": robot.LIDAR_ZGODNIE_Z_ZEGAREM,
                      "PRZOD_OD_LIDARU": robot.PRZOD_OD_LIDARU, "DLUGOSC_ROBOTA": robot.DLUGOSC_ROBOTA,
                      "SZEROKOSC_ROBOTA": robot.SZEROKOSC_ROBOTA},
            "planowanie": {"ZASIEG_MAPY": slam.ZASIEG_MAPY}, "wyniki": {}}
    (folder / "info.json").write_text(json.dumps(info), encoding="utf-8")
    ys, xs = np.nonzero(m.obserwowane)
    y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
    np.savez_compressed(folder / "mapa_zajetosci.npz", L=m.L[y0:y1, x0:x1], obserwowane=m.obserwowane[y0:y1, x0:x1],
                        wirtualne=m.wirtualne[y0:y1, x0:x1], x0=m.p0 + x0 * m.k, y0=m.p0 + y0 * m.k, komorka=m.k,
                        prog_zajete=slam.PROG_ZAJETE, prog_wolne=slam.PROG_WOLNE)
    return m


def test_odtworzenie_mapy_i_plan(tmp_path):
    """Mapa odtworzona z zapisu eksploracji ma te sama siatke zajetosci, robot lokalizuje sie na niej
    z przesunietego startu, a plan trasy obejmuje wszystkie wezly siatki."""
    sc = {"pokoj": prostokat(0, 0, 3.2, 2.6), "bryly": [prostokat(2.2, 1.8, 3.2, 2.6)], "kola": [], "niskie": []}
    start = (0.8, 0.8, 0.0)
    m0 = _eksploracja_syntetyczna(tmp_path, sc, start, [(2.4, 0.8), (1.6, 1.8), (0.8, 2.0)])
    m, info = pw.odtworz_mape(tmp_path)
    assert np.array_equal(m.L, m0.L) and np.array_equal(m.obserwowane, m0.obserwowane)
    n = 1400                                   # skan w miejscu (1,9; 1,1) pokoju, czyli (1,1; 0,3) mapy
    kat = np.linspace(0, 360, n, endpoint=False)
    d, _, _ = Pokoj(sc).promienie(np.full(n, 1.9), np.full(n, 1.1), np.radians(robot.KAT_PRZODU - kat))
    ok = np.isfinite(d) & (d > 0.15)
    px, py = robot.do_ukladu_robota(kat[ok], d[ok])
    dop = m.dopasuj(px, py, (1.4, 0.05, math.radians(4)), None, s_wzdl=0.3, s_pop=0.3, okno=slam.SZEROKIE)
    assert dop["zgodnosc"] > slam.DOBRA_ZGODNOSC
    assert math.hypot(dop["poza"][0] - 1.1, dop["poza"][1] - 0.3) < 0.03 and abs(math.degrees(dop["poza"][2])) < 1
    wezly, krok = pw.wezly_siatki(tmp_path, m, krok=0.5)   # maly pokoj testowy; domyslna siatka jest rzadsza
    assert krok == (0.5, 0.5) and len(wezly) >= 10 and (tmp_path / "siatka.json").exists()
    kol, nieos, dl = pw.plan_trasy(pl.Planer(m), wezly)
    assert len(kol) == len(wezly) and not nieos
    assert dl < 1.6 * max(krok) * len(wezly)
