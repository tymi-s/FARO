"""Mapy z eksploracji (dane z mapowanie/eksploracja.py): siatka zajetosci, chmura punktow i czysta mapa.

Uzycie (z folderu src):
    uv run python mapowanie/mapa_eksploracji.py                         # najnowsza eksploracja z dane/
    uv run python mapowanie/mapa_eksploracji.py dane/eksploracja_XXXX    # wskazana eksploracja
Wynik w folderze eksploracji: mapa.png (siatka zajetosci, tor i postoje, chmura punktow),
mapa_czysta.png i mapa_czysta.json (sciany z dlugosciami, katy w naroznikach, nozki; czysta_mapa.py).

Do map ida tylko skany z postojow (robot stal, wiec skany nie sa znieksztalcone ruchem), kazdy
w polozeniu z dopasowania do mapy. Punkty dalsze niz ZASIEG_CHMURY od robota sa pomijane: kazde miejsce
pomieszczenia robot widzial z bliska, a z bliska lidar mierzy dokladniej.
"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

FOLDER_DANYCH = Path(__file__).resolve().parent.parent / "dane"
ZASIEG_CHMURY = 3.0     # [m] domyslnie; normalnie bierzemy ZASIEG_MAPY z info.json (z tej odleglosci
                        # eksploracja zobaczyla kazda sciane)
ZASIEG_MIN = 0.15       # [m]
OBRYS_ZAPAS = 0.02      # [m] punkty przy samym robocie pomijamy (jak w eksploracja.py)


def wczytaj(folder):
    folder = Path(folder)
    info = json.loads((folder / "info.json").read_text(encoding="utf-8"))
    p = np.load(folder / "punkty.npz")
    pomiary = {"t": p["t"].astype(float), "kat": p["kat_cst"].astype(float) / 100,
               "odl": p["odl_mm"].astype(float) / 1000}
    klatki = []
    if (folder / "klatki.csv").exists():
        with open(folder / "klatki.csv", newline="", encoding="utf-8") as f:
            for w in csv.DictReader(f):
                klatki.append({k: _liczba(v) for k, v in w.items()})
    return info, pomiary, klatki


def _liczba(v):
    """Pole z klatki.csv: liczba, None (puste) albo tekst (np. faza: eksploracja, domykanie, powrot)."""
    if v in ("", None):
        return None
    try:
        return float(v)
    except ValueError:
        return v


def chmura_eksploracji(folder, zasieg=None):
    """Punkty skanow z postojow w ukladzie mapy. Slownik zgodny z mapa_przejazdu.chmura()
    (klucze uzywane przez czysta_mapa.py) plus punkty w ukladzie mapy (x, y) i numer postoju."""
    folder = Path(folder)
    info, pom, klatki = wczytaj(folder)
    if zasieg is None:
        zasieg = info.get("planowanie", {}).get("ZASIEG_MAPY", ZASIEG_CHMURY)
    rob = info["robot"]
    o = (rob["PRZOD_OD_LIDARU"] - rob["DLUGOSC_ROBOTA"], rob["PRZOD_OD_LIDARU"],
         -rob["SZEROKOSC_ROBOTA"] / 2, rob["SZEROKOSC_ROBOTA"] / 2)
    znak = 1.0 if rob["LIDAR_ZGODNIE_Z_ZEGAREM"] else -1.0
    xs, ys, nr = [], [], []
    for k in klatki:
        i0, i1 = int(k["i0"]), int(k["i1"])
        kat, odl = pom["kat"][i0:i1], pom["odl"][i0:i1]
        phi = np.radians(znak * (rob["KAT_PRZODU"] - kat))
        px, py = odl * np.cos(phi), odl * np.sin(phi)
        ok = (odl >= ZASIEG_MIN) & (odl <= zasieg)
        ok &= ~((px >= o[0] - OBRYS_ZAPAS) & (px <= o[1] + OBRYS_ZAPAS) &
                (py >= o[2] - OBRYS_ZAPAS) & (py <= o[3] + OBRYS_ZAPAS))
        th = math.radians(k["kurs_deg"])
        c, s = math.cos(th), math.sin(th)
        xs.append(k["x"] + c * px[ok] - s * py[ok])
        ys.append(k["y"] + s * px[ok] + c * py[ok])
        nr.append(np.full(int(ok.sum()), int(k["nr"])))
    x, y, nr = np.concatenate(xs), np.concatenate(ys), np.concatenate(nr)
    # punkty w miejscach, ktore koncowa siatka zajetosci uznala za wolne, to rzeczy chwilowe (np. czlowiek,
    # ktory przeszedl obok) - pomijamy je
    plik = folder / "mapa_zajetosci.npz"
    if plik.exists():
        z = np.load(plik)
        ix = np.floor((x - float(z["x0"])) / float(z["komorka"])).astype(int)
        iy = np.floor((y - float(z["y0"])) / float(z["komorka"])).astype(int)
        ny, nx = z["L"].shape
        w = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        wolne = np.zeros(len(x), dtype=bool)
        wolne[w] = (z["L"][iy[w], ix[w]] <= float(z["prog_wolne"])) & z["obserwowane"][iy[w], ix[w]]
        x, y, nr = x[~wolne], y[~wolne], nr[~wolne]
    xk = np.array([k["x"] for k in klatki])
    yk = np.array([k["y"] for k in klatki])
    kurs = np.radians([k["kurs_deg"] for k in klatki])
    ust = {"PRZOD_OD_LIDARU": rob["PRZOD_OD_LIDARU"], "DLUGOSC_ROBOTA": rob["DLUGOSC_ROBOTA"],
           "SZEROKOSC_ROBOTA": rob["SZEROKOSC_ROBOTA"]}
    return {"folder": folder, "ust": ust, "wyn": info["wyniki"], "info": info, "klatki": klatki,
            "x": x, "y": y, "nr": nr, "u": -y, "v": x,
            "xk": xk, "yk": yk, "kurs_k": kurs}


def _obraz_siatki(folder):
    """Siatka zajetosci w ukladzie rysunku (u = -y w prawo, v = x do gory): obraz 0..1 i zakres."""
    z = np.load(Path(folder) / "mapa_zajetosci.npz")
    L, obs, wirt = z["L"], z["obserwowane"], z["wirtualne"]
    k, x0, y0 = float(z["komorka"]), float(z["x0"]), float(z["y0"])
    obraz = np.full(L.shape, 0.75)
    obraz[obs & (L <= float(z["prog_wolne"]))] = 1.0
    obraz[obs & (L >= float(z["prog_zajete"]))] = 0.0
    obraz[wirt] = 0.35
    ny, nx = L.shape
    img = obraz.T[:, ::-1]                       # wiersze = x (do gory), kolumny = -y (w prawo)
    zakres = (-(y0 + ny * k), -y0, x0, x0 + nx * k)
    return img, zakres


def _obrys(x, y, kurs, ust):
    przod = ust["PRZOD_OD_LIDARU"]
    tyl = przod - ust["DLUGOSC_ROBOTA"]
    pol = ust["SZEROKOSC_ROBOTA"] / 2
    rogi = np.array([[przod, pol], [przod, -pol], [tyl, -pol], [tyl, pol], [przod, pol]])
    c, s = math.cos(kurs), math.sin(kurs)
    return -(y + s * rogi[:, 0] + c * rogi[:, 1]), x + c * rogi[:, 0] - s * rogi[:, 1]


def zbuduj_mapy(folder, c=None):
    """mapa.png (siatka zajetosci + chmura punktow) i czysta mapa. Zwraca slownik chmury."""
    folder = Path(folder)
    c = chmura_eksploracji(folder) if c is None else c
    wyn, ust = c["wyn"], c["ust"]
    tor_u, tor_v = -c["yk"], c["xk"]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 8), constrained_layout=True)
    if (folder / "mapa_zajetosci.npz").exists():
        img, zakres = _obraz_siatki(folder)
        ax1.imshow(img, cmap="gray", vmin=0, vmax=1, origin="lower", extent=zakres, interpolation="nearest")
    sc = ax2.scatter(c["u"], c["v"], c=c["nr"], s=1.0, cmap="viridis", linewidths=0)
    fig.colorbar(sc, ax=ax2, label="numer postoju", shrink=0.8)
    for ax in (ax1, ax2):
        ax.plot(tor_u, tor_v, "-", color="red", lw=1.0, alpha=0.8, label="tor robota (srodek lidaru)")
        ax.plot(tor_u, tor_v, ".", color="red", ms=4, label=f"postoje ({len(tor_u)})")
        ou, ov = _obrys(c["xk"][0], c["yk"][0], c["kurs_k"][0], ust)
        ax.plot(ou, ov, "-", color="tab:blue", lw=1.5, label="robot na starcie")
        ou, ov = _obrys(c["xk"][-1], c["yk"][-1], c["kurs_k"][-1], ust)
        ax.plot(ou, ov, "-", color="tab:red", lw=1.5, label="robot na koncu")
        pu = np.concatenate([c["u"], tor_u])
        pv = np.concatenate([c["v"], tor_v])
        ax.set_xlim(pu.min() - 0.3, pu.max() + 0.3)
        ax.set_ylim(pv.min() - 0.3, pv.max() + 0.3)
        ax.set_aspect("equal")
        ax.grid(alpha=0.25)
        ax.set_xlabel("w prawo [m]")
        ax.set_ylabel("do przodu [m]")
    ax1.set_title("Siatka zajetosci: czarne = przeszkoda, biale = wolne, szare = nieznane")
    ax2.set_title("Chmura punktow ze skanow na postojach (kolor = numer postoju)")
    ax1.legend(loc="lower left", fontsize=8)
    zg = [k["zgodnosc"] for k in c["klatki"] if k.get("zgodnosc") is not None]
    linie = [f"postojow: {len(c['klatki'])}, czas: {wyn.get('czas_s')} s, droga: {wyn.get('droga_m')} m",
             f"koniec: {wyn.get('powod')}" + (f"; powrot: {wyn['powrot']}" if wyn.get("powrot") else "")]
    if zg:
        linie.append(f"zgodnosc skanow z mapa: mediana {np.median(zg) * 100:.0f}%, najgorsza {min(zg) * 100:.0f}%")
    ax1.text(0.02, 0.98, "\n".join(linie), transform=ax1.transAxes, fontsize=8, va="top",
             bbox=dict(boxstyle="round", facecolor="white", alpha=0.85))
    fig.suptitle(f"{folder.name}", fontsize=11)
    fig.savefig(folder / "mapa.png", dpi=120)
    plt.close(fig)
    print("Zapisano:", folder / "mapa.png")
    from czysta_mapa import zbuduj_czysta_mape
    zbuduj_czysta_mape(folder, c)
    return c


def rysuj_podglad(planer, poza, sciezka):
    """Biezaca mapa w trakcie eksploracji (opcja --podglad): siatka, granice, robot."""
    m = planer.mapa
    s = planer.ostatni
    ys, xs = np.nonzero(m.obserwowane)
    y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
    L, obs = m.L[y0:y1, x0:x1], m.obserwowane[y0:y1, x0:x1]
    obraz = np.full(L.shape, 0.75)
    obraz[obs & (L <= -0.4)] = 1.0
    obraz[obs & (L >= 0.5)] = 0.0
    obraz[m.wirtualne[y0:y1, x0:x1]] = 0.35
    rgb = np.dstack([obraz] * 3)
    gr = s.get("cele")
    if gr is not None:
        for warunek, kolor in ((gr >= 0) & (gr < s["G"]), (0.1, 0.4, 1.0)), (gr >= s["G"], (1.0, 0.5, 0.0)):
            gy, gx = np.nonzero(warunek)
            gy, gx = gy + s["y0"] - y0, gx + s["x0"] - x0
            ok = (gy >= 0) & (gy < rgb.shape[0]) & (gx >= 0) & (gx < rgb.shape[1])
            rgb[gy[ok], gx[ok]] = kolor
    img = np.transpose(rgb, (1, 0, 2))[:, ::-1]
    ny, nx = L.shape
    k = m.k
    zakres = (-(m.p0 + (y0 + ny) * k), -(m.p0 + y0 * k), m.p0 + x0 * k, m.p0 + (x0 + nx) * k)
    fig, ax = plt.subplots(figsize=(8, 8), constrained_layout=True)
    ax.imshow(img, origin="lower", extent=zakres, interpolation="nearest")
    ax.plot(-poza[1], poza[0], "o", color="red", ms=8)
    ax.plot(-planer.start[1], planer.start[0], "s", color="tab:green", ms=6)
    ax.set_aspect("equal")
    ax.set_title("Podglad: czarne = przeszkoda, niebieskie = granice, pomaranczowe = do obejrzenia, czerwone = robot",
                 fontsize=9)
    fig.savefig(sciezka, dpi=90)
    plt.close(fig)


def main():
    if len(sys.argv) > 1:
        folder = Path(sys.argv[1])
    else:
        lista = sorted(FOLDER_DANYCH.glob("eksploracja_*"))
        if not lista:
            raise SystemExit(f"Brak eksploracji w {FOLDER_DANYCH}")
        folder = lista[-1]
    zbuduj_mapy(folder)


if __name__ == "__main__":
    main()
