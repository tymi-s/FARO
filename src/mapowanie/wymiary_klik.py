"""Analiza mapy pomieszczenia: strona HTML do zaznaczania rogow i mierzenia odleglosci na chmurze punktow.

Strona ma dwa etapy. W pierwszym zaznacza sie narozniki pokoju (R1, R2, ...), w drugim klika sie
dwa rogi, a odleglosc zapisuje sie na liscie. Pokazywana jest chmura punktow (po przerzedzeniu i usunieciu
szumu), siatka zajetosci robota (kwadraty 5 cm) oraz narozniki wykryte przez narozniki.py.

Program eksploracja.py zapisuje te strone sam (wymiary.html w folderze przejazdu).

Uzycie recznie (z katalogu src):
    uv run python mapowanie/wymiary_klik.py wyjscie.html [folder_eksploracji ...]
Bez podanych folderow bierze wszystkie eksploracje_* z dane/.
"""
import json
import sys
from pathlib import Path

import numpy as np

KATALOG = Path(__file__).resolve().parent
sys.path.insert(0, str(KATALOG))
import czysta_mapa as cm  # noqa: E402
import mapa_eksploracji as me  # noqa: E402
import narozniki as N  # noqa: E402

DANE = KATALOG.parent / "dane"
SZABLON = KATALOG / "wymiary_szablon.html"


def wolne_fn(folder):
    """Czy punkt (u, v) lezy w komorce, ktora robot uznal za wolna (wszystkie 3x3 komorki wokol)."""
    z = np.load(Path(folder) / "mapa_zajetosci.npz")
    x0, y0, k = float(z["x0"]), float(z["y0"]), float(z["komorka"])
    Lg, obs, prog = z["L"], z["obserwowane"], float(z["prog_wolne"])
    ny, nx = Lg.shape

    def f(x_uv):
        u, v = x_uv
        X, Y = v, -u
        ix, iy = int((X - x0) // k), int((Y - y0) // k)
        ok = n = 0
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                jx, jy = ix + dx, iy + dy
                if 0 <= jx < nx and 0 <= jy < ny:
                    n += 1
                    ok += bool(obs[jy, jx] and Lg[jy, jx] <= prog)
        return n > 0 and ok == n
    return f


def siatka(folder):
    """Siatka zajetosci robota w ukladzie strony: u = -y (w prawo), v = x (do gory).
    kody: 0 nieznane, 1 wolne, 2 zajete, 3 wirtualne. Wiersz = v (od gory), kolumna = u (w prawo)."""
    z = np.load(Path(folder) / "mapa_zajetosci.npz")
    k, x0, y0 = float(z["komorka"]), float(z["x0"]), float(z["y0"])
    Lg, obs, wirt = z["L"], z["obserwowane"], z["wirtualne"]
    ny, nx = Lg.shape
    kod = np.zeros((ny, nx), dtype=np.uint8)
    kod[obs & (Lg <= float(z["prog_wolne"]))] = 1
    kod[obs & (Lg >= float(z["prog_zajete"]))] = 2
    kod[wirt] = 3
    obraz = kod[::-1, ::-1].T            # wiersz r <-> ix = nx-1-r, kolumna c <-> iy = ny-1-c
    return {"k": k, "u0": round(-(y0 + ny * k), 4), "v0": round(x0, 4), "nu": int(ny), "nv": int(nx),
            "kody": "".join(map(str, obraz.ravel().tolist()))}


def r3(a):
    return [round(float(x), 3) for x in a]


def zbior(folder, opis):
    folder = Path(folder)
    nazwa = folder.name
    c = me.chmura_eksploracji(folder)
    p = np.asarray(cm.usun_szum(cm.przerzedz(c["u"], c["v"])))
    th, sila = N.kierunek_pokoju(p)
    linie, _ = N.znajdz_linie(p, th)
    linie = N.scal_wspolliniowe(linie)
    nar, zostaja = N.narozniki_ze_schodkami(linie, p, wolne=wolne_fn(folder))
    nar = N.sklej_narozniki(nar, linie)
    stare = sorted(zostaja)
    nowy = {s: i for i, s in enumerate(stare)}
    sciany = []
    for i in stare:
        l = linie[i]
        sciany.append({"c": r3(l.c), "k": r3(l.k), "n": r3(l.n), "rodzina": l.rodzina,
                       "odc": [[round(a, 3), round(b, 3), c_] for a, b, c_ in l.odcinki]})
    narozniki = [{"x": r3(z["x"]), "i": nowy[z["i"]], "j": nowy[z["j"]], "kat": round(z["kat"], 1)} for z in nar]
    konce = []
    for idx in range(len(sciany)):
        lin = linie[stare[idx]]
        odc = sorted(lin.odcinki)
        for q, (s0, s1, _) in enumerate(odc):
            if s1 - s0 < 0.30:
                continue
            kandydaci = []
            if q == 0 or s0 - odc[q - 1][1] >= 0.30:
                kandydaci.append(s0)
            if q == len(odc) - 1 or odc[q + 1][0] - s1 >= 0.30:
                kandydaci.append(s1)
            for s in kandydaci:
                x = lin.punkt(s)
                if all(np.hypot(*(x - np.array(z["x"]))) > 0.10 for z in narozniki) and \
                        all(np.hypot(*(x - np.array(q_))) > 0.05 for q_ in konce):
                    konce.append(r3(x))
    tor = [[round(-k["y"], 3), round(k["x"], 3)] for k in c["klatki"]]
    return {"nazwa": nazwa, "opis": opis, "theta0": round(float(th), 5), "sila": round(float(sila), 2),
            "punkty": [r3(q) for q in p], "sciany": sciany, "narozniki": narozniki, "konce": konce, "tor": tor,
            "siatka": siatka(folder)}


OPISY = {
    "eksploracja_20261211_000142": "pokój, 11.12.2026 00:01",
    "eksploracja_20261213_234423": "pokój (obrócony ok. 21°), 13.12.2026 23:44",
    "eksploracja_20261215_204309": "korytarz, 15.12.2026 20:43",
    "eksploracja_20261210_222256": "pokój, 10.12.2026 22:22",
    "eksploracja_20261210_224741": "pokój, 10.12.2026 22:47",
    "eksploracja_20261210_220011": "pokój, 10.12.2026 22:00",
    "eksploracja_20261210_234950": "pokój, 10.12.2026 23:49 (przerwany)",
}

def zapisz_html(folder, sciezka=None, opis=None):
    """Zapisuje strone do zaznaczania naroznikow i mierzenia scian dla jednego przejazdu (domyslnie
    wymiary.html w folderze przejazdu). Zwraca sciezke pliku."""
    folder = Path(folder)
    sciezka = Path(sciezka) if sciezka else folder / "wymiary.html"
    dane = {"zbiory": [zbior(folder, opis or OPISY.get(folder.name, folder.name))]}
    js = json.dumps(dane, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    sciezka.write_text(SZABLON.read_text(encoding="utf-8").replace("__DANE__", js), encoding="utf-8")
    return sciezka


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    wyj = Path(sys.argv[1])
    foldery = [Path(a) for a in sys.argv[2:]] or sorted(d for d in DANE.glob("eksploracja_*") if d.is_dir())
    dane = {"zbiory": [zbior(f, OPISY.get(f.name, f.name)) for f in foldery]}
    js = json.dumps(dane, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    wyj.write_text(SZABLON.read_text(encoding="utf-8").replace("__DANE__", js), encoding="utf-8")
    print("zapisano", wyj, f"{wyj.stat().st_size / 1e6:.2f} MB", [len(z["punkty"]) for z in dane["zbiory"]])
