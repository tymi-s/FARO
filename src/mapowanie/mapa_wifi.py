"""Mapa pokrycia Wi-Fi z pomiarow w wezlach (dane z pomiar_wifi.py): interpolacja i walidacja krzyzowa.

Metody (rozdzial 2.7 pracy):
  - IDW (Shepard 1968): wartosc w punkcie to srednia wazona pomiarow z wagami 1 / d^p. W punkcie pomiarowym
    zwraca dokladnie wartosc zmierzona, wiec szum pomiaru przenosi sie na mape.
  - proces gaussowski (GP, Ferris i in. 2006): RSSI = stala + f(x, y) + szum, f o kowariancji
    s_f^2 exp(-d^2 / (2 l^2)), szum o wariancji s_n^2. Parametry l, s_f, s_n wybiera sie z danych
    (najwieksza wiarygodnosc brzegowa na siatce wartosci), wiec mapa nie musi przechodzic przez wartosci
    zmierzone. Poza srednia GP daje odchylenie standardowe oszacowania (niepewnosc mapy).
Ocena: walidacja krzyzowa z pominieciem jednego punktu (leave-one-out): kazdy wezel po kolei usuwa sie
z danych, interpoluje w nim z pozostalych (GP z parametrami dobranymi od nowa) i porownuje z pomiarem.
Miary: RMSE i sredni blad bezwzgledny (MAE) [dB]. Punkt odniesienia: srednia z pozostalych wezlow
(metoda, ktora nie korzysta z polozenia). Interpolacja liczona jest w komorkach mapy (5 cm) wewnatrz
pomieszczenia (bez przeszkod).

Uzycie (z folderu src, na robocie albo na laptopie):
    uv run python mapowanie/mapa_wifi.py                       # najnowszy przejazd dane/wifi_*
    uv run python mapowanie/mapa_wifi.py dane/wifi_XXXX
    uv run python mapowanie/mapa_wifi.py dane/wifi_XXXX --parametr tx_srednia_mbit
Wynik w folderze przejazdu: mapa_wifi.png (IDW, GP i niepewnosc GP), interpolacja.json (walidacja krzyzowa,
parametry GP), mapa_wifi.npz (siatki wartosci).
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

import siatka as sk

FOLDER_DANYCH = Path(__file__).resolve().parent.parent / "dane"
PARAMETR = "rssi_srednia_dbm"
P_IDW = 2.0                     # wykladnik IDW na mapie (Shepard 1968)
P_IDW_POROWNANIE = (1.0, 2.0, 3.0)
KOMORKA_MAPY = 0.05             # [m] (komorka mapy zajetosci)
# siatka parametrow GP
GP_L = np.geomspace(0.2, 8.0, 28)          # [m] zasieg korelacji
GP_SF2 = np.geomspace(0.05, 20.0, 12)      # wariancja sygnalu / wariancja danych
GP_SN2 = np.geomspace(0.05, 30.0, 14)      # [dB^2] wariancja szumu pomiaru
OPISY = {"rssi_srednia_dbm": ("RSSI", "dBm"), "rssi_mediana_dbm": ("RSSI (mediana)", "dBm"),
         "tx_srednia_mbit": ("predkosc nadawania", "Mbit/s"), "rx_srednia_mbit": ("predkosc odbioru", "Mbit/s"),
         "jakosc_srednia": ("jakosc lacza", "-"), "rtt_sr_ms": ("czas odpowiedzi ping", "ms"),
         "utracone_proc": ("utracone pakiety", "%"), "iperf_odb_mbit": ("przepustowosc", "Mbit/s")}


# ---------------------------------------------------------------- interpolacja
def _odl(A, B):
    return np.sqrt(((A[:, None, :] - B[None, :, :]) ** 2).sum(-1))


def idw(X, y, Q, p=P_IDW):
    """IDW: wartosci w punktach Q (m x 2) z pomiarow y w punktach X (n x 2)."""
    d = _odl(Q, X)
    w = 1.0 / np.maximum(d, 1e-9) ** p
    w[d < 1e-9] = 1e12                      # punkt pomiarowy: dokladnie wartosc zmierzona
    return (w @ y) / w.sum(axis=1)


class GP:
    """Proces gaussowski ze stala srednia i jadrem kwadratowo-wykladniczym, parametry z wiarygodnosci brzegowej."""

    def __init__(self, X, y):
        self.X, self.y = np.asarray(X, float), np.asarray(y, float)
        self.m = float(self.y.mean())
        self.var = max(float(self.y.var()), 1e-6)
        self.l, self.sf2, self.sn2, self.lml = self._dobierz()
        K = self._K(self.X, self.X) + self.sn2 * np.eye(len(self.y))
        self.Lc = np.linalg.cholesky(K)
        self.alfa = np.linalg.solve(self.Lc.T, np.linalg.solve(self.Lc, self.y - self.m))

    def _K(self, A, B):
        return self.sf2 * np.exp(-_odl(A, B) ** 2 / (2 * self.l * self.l))

    def _dobierz(self):
        """Najwieksza wiarygodnosc brzegowa log p(y | l, s_f, s_n) na siatce GP_L x GP_SF2 x GP_SN2."""
        n = len(self.y)
        r = self.y - self.m
        D2 = _odl(self.X, self.X) ** 2
        sf2 = GP_SF2 * self.var
        S, N = np.meshgrid(sf2, GP_SN2, indexing="ij")
        S, N = S.ravel(), N.ravel()
        najl = (-np.inf, None, None, None)
        oko = np.eye(n)
        for zasieg in GP_L:
            R = np.exp(-D2 / (2 * zasieg * zasieg))
            K = S[:, None, None] * R[None] + N[:, None, None] * oko[None]
            try:
                Lc = np.linalg.cholesky(K)
            except np.linalg.LinAlgError:
                continue
            a = np.linalg.solve(K, np.broadcast_to(r, (len(S), n))[..., None])[..., 0]
            lml = -0.5 * (r[None] * a).sum(1) - np.log(np.diagonal(Lc, axis1=1, axis2=2)).sum(1) \
                - 0.5 * n * math.log(2 * math.pi)
            i = int(np.argmax(lml))
            if lml[i] > najl[0]:
                najl = (float(lml[i]), float(zasieg), float(S[i]), float(N[i]))
        return najl[1], najl[2], najl[3], najl[0]

    def przewiduj(self, Q, std=False):
        Ks = self._K(np.asarray(Q, float), self.X)
        mu = self.m + Ks @ self.alfa
        if not std:
            return mu
        v = np.linalg.solve(self.Lc, Ks.T)
        war = np.maximum(self.sf2 - (v * v).sum(0), 0.0)
        return mu, np.sqrt(war)


def walidacja(X, y):
    """Walidacja krzyzowa leave-one-out: bledy (przewidywanie - pomiar) [dB] dla kazdej metody."""
    X, y = np.asarray(X, float), np.asarray(y, float)
    n = len(y)
    bledy = {f"IDW p={p:g}": np.zeros(n) for p in P_IDW_POROWNANIE}
    bledy["GP"] = np.zeros(n)
    bledy["srednia (bez polozenia)"] = np.zeros(n)
    for i in range(n):
        m = np.arange(n) != i
        for p in P_IDW_POROWNANIE:
            bledy[f"IDW p={p:g}"][i] = idw(X[m], y[m], X[i:i + 1], p)[0] - y[i]
        bledy["GP"][i] = GP(X[m], y[m]).przewiduj(X[i:i + 1])[0] - y[i]
        bledy["srednia (bez polozenia)"][i] = y[m].mean() - y[i]
    return {k: {"rmse": round(float(np.sqrt((b ** 2).mean())), 3), "mae": round(float(np.abs(b).mean()), 3),
                "bledy": [round(float(v), 3) for v in b]} for k, b in bledy.items()}


# ---------------------------------------------------------------- dane
def wczytaj_pomiary(folder, parametr=PARAMETR):
    """Zmierzone wezly z pomiary.csv: lista slownikow z x, y i wartoscia parametru."""
    w = []
    with open(Path(folder) / "pomiary.csv", newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r.get("status") != "zmierzony" or r.get(parametr) in (None, ""):
                continue
            w.append({**r, "x": float(r["x"]), "y": float(r["y"]), "v": float(r[parametr]),
                      "odch": float(r["rssi_odch_db"]) if r.get("rssi_odch_db") not in (None, "") else None,
                      "n": int(float(r["probek"])) if r.get("probek") not in (None, "") else None})
    return w


def folder_eksploracji(folder):
    """Folder eksploracji, na ktorej mapie robiono pomiar (z info.json przejazdu)."""
    folder = Path(folder)
    wf = json.loads((folder / "info.json").read_text(encoding="utf-8"))["wifi"]
    for kand in (folder.parent / wf["eksploracja"], Path(wf.get("eksploracja_sciezka", "")),
                 FOLDER_DANYCH / wf["eksploracja"]):
        if (kand / "mapa_zajetosci.npz").exists():
            return kand
    raise SystemExit(f"Nie znaleziono folderu eksploracji {wf['eksploracja']} (mapa_zajetosci.npz) obok {folder}")


def obszar(mapa):
    """Komorki, w ktorych liczy sie mape pokrycia: wnetrze pomieszczenia bez przeszkod. Zwraca
    (maska, x srodkow kolumn, y srodkow wierszy, wycinek z siatka.dostepne)."""
    s = sk.dostepne(mapa)
    ny, nx = s["wol"].shape
    maska = s["pokoj"] & ~s["zaj"]
    cx = mapa.srodek(np.arange(nx) + s["x0"])
    cy = mapa.srodek(np.arange(ny) + s["y0"])
    return maska, cx, cy, s


# ---------------------------------------------------------------- rysunek
def rysuj(mapa, s, siatki, punkty, opis, sciezka, tytul=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    k = mapa.k
    ny, nx = s["wol"].shape
    xa, ya = mapa.p0 + s["x0"] * k, mapa.p0 + s["y0"] * k
    zakres = (-(ya + ny * k), -ya, xa, xa + nx * k)
    iy, ix = np.nonzero(s["pokoj"] | s["ok"])
    u_lim = (-(ya + (iy.max() + 1) * k) - 0.25, -(ya + iy.min() * k) + 0.25)
    v_lim = (xa + ix.min() * k - 0.25, xa + (ix.max() + 1) * k + 0.25)
    nazwa, jedn = opis
    wartosci = np.concatenate([siatki["idw"][np.isfinite(siatki["idw"])], siatki["gp"][np.isfinite(siatki["gp"])]])
    vmin, vmax = float(np.floor(wartosci.min())), float(np.ceil(wartosci.max()))
    sciany = np.zeros((ny, nx, 4))
    sciany[s["zaj"]] = (0.05, 0.05, 0.05, 1.0)
    tlo = np.ones((ny, nx, 4))
    tlo[..., :3] = 0.86
    szer = u_lim[1] - u_lim[0]
    wys = v_lim[1] - v_lim[0]
    fig, osie = plt.subplots(1, 3, figsize=(3 * max(4.0, 5.0 * szer / wys) + 1.5, 6.4), constrained_layout=True)
    panele = (("idw", f"IDW (p = {P_IDW:g})", "viridis", (vmin, vmax), f"{nazwa} [{jedn}]"),
              ("gp", "proces gaussowski: srednia", "viridis", (vmin, vmax), f"{nazwa} [{jedn}]"),
              ("gp_std", "proces gaussowski: niepewnosc (1 odch. std.)", "magma_r",
               (0.0, float(np.nanmax(siatki["gp_std"]))), f"odch. std. [{jedn if jedn != 'dBm' else 'dB'}]"))
    for ax, (klucz, nazwa_p, cmap, (a, b), etyk) in zip(osie, panele):
        ax.imshow(np.transpose(tlo, (1, 0, 2))[:, ::-1], origin="lower", extent=zakres, interpolation="nearest")
        Z = np.where(siatki["maska"], siatki[klucz], np.nan)
        im = ax.imshow(Z.T[:, ::-1], origin="lower", extent=zakres, interpolation="nearest", cmap=cmap, vmin=a,
                       vmax=b)
        ax.imshow(np.transpose(sciany, (1, 0, 2))[:, ::-1], origin="lower", extent=zakres, interpolation="nearest")
        if klucz != "gp_std":
            cs = ax.contour(-np.broadcast_to(siatki["cy"][:, None], Z.shape),
                            np.broadcast_to(siatki["cx"][None, :], Z.shape), Z, levels=np.arange(
                                math.floor(a / 5) * 5, b + 1e-9, 5), colors="white", linewidths=0.6, alpha=0.7)
            ax.clabel(cs, fontsize=6, fmt="%g")
        ax.scatter([-p["y"] for p in punkty], [p["x"] for p in punkty], s=14, c="white", edgecolors="black",
                   linewidths=0.6, zorder=5)
        if klucz == "idw":
            for p in punkty:
                ax.annotate(f"{p['v']:.0f}", (-p["y"], p["x"]), xytext=(3, 3), textcoords="offset points",
                            fontsize=6, color="black", zorder=6)
        ax.plot(0, 0, "^", color="tab:green", ms=7, zorder=6)
        fig.colorbar(im, ax=ax, shrink=0.75, label=etyk)
        ax.set_xlim(*u_lim)
        ax.set_ylim(*v_lim)
        ax.set_aspect("equal")
        ax.set_title(nazwa_p, fontsize=9)
        ax.set_xlabel("w prawo [m]")
    osie[0].set_ylabel("do przodu [m]")
    fig.suptitle(tytul, fontsize=10)
    fig.savefig(sciezka, dpi=130)
    plt.close(fig)
    return sciezka


# ---------------------------------------------------------------- calosc
def zbuduj(folder, parametr=PARAMETR):
    """Interpolacja, walidacja krzyzowa, rysunek i zapis dla przejazdu w folderze."""
    folder = Path(folder)
    punkty = wczytaj_pomiary(folder, parametr)
    if len(punkty) < 3:
        raise SystemExit(f"Za malo zmierzonych wezlow ({len(punkty)}) do interpolacji")
    mapa = sk.wczytaj_mape(folder_eksploracji(folder))
    X = np.array([[p["x"], p["y"]] for p in punkty])
    y = np.array([p["v"] for p in punkty])
    maska, cx, cy, s = obszar(mapa)
    QY, QX = np.meshgrid(cy, cx, indexing="ij")
    Q = np.column_stack([QX[maska], QY[maska]])
    gp = GP(X, y)
    mu, sd = gp.przewiduj(Q, std=True)
    siatki = {"maska": maska, "cx": cx, "cy": cy}
    for klucz, v in (("idw", idw(X, y, Q, P_IDW)), ("gp", mu), ("gp_std", sd)):
        Z = np.full(maska.shape, np.nan)
        Z[maska] = v
        siatki[klucz] = Z
    wal = walidacja(X, y)
    odch = [p["odch"] for p in punkty if p["odch"] is not None]
    nn = [p["n"] for p in punkty if p["n"]]
    bssid = sorted({p.get("bssid") for p in punkty if p.get("bssid")})
    wynik = {
        "przejazd": folder.name, "parametr": parametr, "wezlow": len(punkty),
        "zakres": [float(y.min()), float(y.max())], "srednia": round(float(y.mean()), 2),
        "odch_wartosci_w_wezlach": round(float(y.std(ddof=1)), 3),
        "szum_w_wezle": {"mediana_odch_serii": float(np.median(odch)) if odch else None,
                         "probek_w_serii": int(np.median(nn)) if nn else None},
        "bssid": bssid,
        "gp": {"l_m": round(gp.l, 3), "sf_db": round(math.sqrt(gp.sf2), 3), "sn_db": round(math.sqrt(gp.sn2), 3),
               "log_wiarygodnosc": round(gp.lml, 3)},
        "idw_p_na_mapie": P_IDW,
        "walidacja_loo": wal,
    }
    if len(bssid) > 1:
        print(f"UWAGA: pomiary z {len(bssid)} punktow dostepowych {bssid} - karta zmieniala punkt dostepowy")
    (folder / "interpolacja.json").write_text(json.dumps(wynik, indent=1, ensure_ascii=False), encoding="utf-8")
    np.savez_compressed(folder / "mapa_wifi.npz", idw=siatki["idw"], gp=siatki["gp"], gp_std=siatki["gp_std"],
                        maska=maska, x=cx, y=cy, komorka=mapa.k, parametr=parametr)
    opis = OPISY.get(parametr, (parametr, ""))
    jedn = "dB" if opis[1] == "dBm" else opis[1]
    linie = [f"{k} {v['rmse']:.2f}" for k, v in wal.items()]
    tytul = (f"{folder.name}: {opis[0]} z {len(punkty)} wezlow; GP: zasieg korelacji l = {gp.l:.2f} m, "
             f"szum s_n = {math.sqrt(gp.sn2):.2f} {jedn}\n"
             f"walidacja krzyzowa (pominiecie jednego wezla), RMSE [{jedn}]: " + ", ".join(linie))
    sciezka = rysuj(mapa, s, siatki, punkty, opis, folder / "mapa_wifi.png", tytul)
    print(f"Interpolacja {opis[0]} z {len(punkty)} wezlow. Walidacja krzyzowa (pominiecie jednego wezla):")
    for k, v in wal.items():
        print(f"  {k:26s} RMSE {v['rmse']:6.2f}  MAE {v['mae']:6.2f}")
    print(f"  GP: zasieg korelacji {gp.l:.2f} m, s_f {math.sqrt(gp.sf2):.2f}, szum s_n {math.sqrt(gp.sn2):.2f}")
    print("Zapisano:", sciezka, folder / "interpolacja.json", folder / "mapa_wifi.npz")
    return wynik


def main(argv=None):
    p = argparse.ArgumentParser(description="Mapa pokrycia Wi-Fi: interpolacja IDW i GP, walidacja krzyzowa.")
    p.add_argument("folder", nargs="?", type=Path, default=None, help="folder przejazdu dane/wifi_*")
    p.add_argument("--parametr", default=PARAMETR, help=f"kolumna z pomiary.csv (domyslnie {PARAMETR})")
    a = p.parse_args(argv)
    folder = a.folder
    if folder is None:
        lista = sorted(FOLDER_DANYCH.glob("wifi_*"))
        if not lista:
            raise SystemExit(f"Brak przejazdow wifi_* w {FOLDER_DANYCH}")
        folder = lista[-1]
    return zbuduj(folder, a.parametr)


if __name__ == "__main__":
    main()
