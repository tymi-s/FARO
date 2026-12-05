"""Pogladowa mapa z przejazdu robota (dane z mapowanie/jazda_do_sciany.py).

Uzycie (z folderu src):
    uv run python mapowanie/mapa_przejazdu.py                      # najnowszy przejazd z folderu dane/
    uv run python mapowanie/mapa_przejazdu.py dane/przejazd_XXXX    # wskazany przejazd
Wynik: mapa.png i mapa_wyniki.json w folderze przejazdu.

Polozenie robota liczone jest przez dopasowanie skanow (korelacyjne dopasowanie do mapy):
  - mapa z dotychczasowych obrotow lidaru jest rozmyta gaussem ("pole podobienstwa": im blizej
    wczesniej widzianego punktu, tym wieksza wartosc),
  - kazdy kolejny obrot przesuwamy (do przodu i w bok) i lekko obracamy tak, zeby jego punkty
    trafialy w miejsca o najwiekszej wartosci pola; kurs bierzemy z zyroskopu i szukamy tylko
    malej poprawki,
  - robot jedzie w trakcie obrotu glowicy, wiec kazdy punkt dostaje polozenie robota z chwili
    swojego pomiaru.
Metoda potrzebuje stalych elementow otoczenia (sciany, meble). W pustym, dlugim korytarzu
przesuniecie wzdluz niego bedzie niepewne.
"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")                      # rysowanie bez ekranu (tez na Raspberry Pi przez SSH)
import matplotlib.pyplot as plt  # noqa: E402

KOMORKA = 0.02          # [m] komorka siatki zajetosci na rysunku
MAX_ZASIEG = 8.0        # [m] dalsze punkty pomijamy (rzadkie i mniej dokladne)
FOLDER_DANYCH = Path(__file__).resolve().parent.parent / "dane"

# ---- dopasowanie skanow ----
DOP_KOMORKA = 0.02      # [m] komorka pola podobienstwa
DOP_SIGMA = 1.5         # [komorki] rozmycie punktow w polu podobienstwa
DOP_ZASIEG = 6.0        # [m] do dopasowania bierzemy punkty blizsze niz to
ZGRUBNE = (0.20, 0.06, 0.02)        # okno szukania: +-do przodu, +-w bok, krok [m]
DOKLADNE = (0.02, 0.02, 0.005)
KATY = np.radians([-0.6, -0.3, 0.0, 0.3, 0.6])   # sprawdzane poprawki kursu z zyroskopu
KARA = 0.02             # kara za odejscie od przewidywanego ruchu (przy niejednoznacznym dopasowaniu)
PROG_ZGODNOSCI = 0.5    # punkt "zgodny", gdy wartosc pola w jego miejscu przekracza ten prog


def _tabela(sciezka):
    with open(sciezka, newline="", encoding="utf-8") as f:
        wiersze = list(csv.reader(f))
    return wiersze[1:]


def wczytaj(folder):
    info = json.loads((folder / "info.json").read_text(encoding="utf-8"))
    punkty = np.array(_tabela(folder / "punkty.csv"), dtype=float).reshape(-1, 5)
    imu = np.array(_tabela(folder / "imu.csv"), dtype=float).reshape(-1, 3)
    return info, punkty, imu


def uklad_robota(kat, odl, ust):
    """Pomiary lidaru -> uklad robota: x do przodu, y w lewo [m]."""
    znak = 1.0 if ust["LIDAR_ZGODNIE_Z_ZEGAREM"] else -1.0
    phi = np.radians(znak * (ust["KAT_PRZODU"] - kat))
    return odl * np.cos(phi), odl * np.sin(phi)


def _obroty(nr):
    """Indeksy punktow pogrupowane wedlug obrotu lidaru (w kolejnosci czasu)."""
    kolejnosc = np.argsort(nr, kind="stable")
    granice = np.flatnonzero(np.diff(nr[kolejnosc])) + 1
    return np.split(kolejnosc, granice)


def przeszkody(t, nr, xr, yr, od=None, do=None, pol_szer=0.14, pol_dl=0.10):
    """Najblizsza przeszkoda przed, za, z lewej i z prawej robota (mediana z obrotow w podanym czasie)."""
    zbior = {k: [] for k in ("przod", "tyl", "lewo", "prawo")}
    for idx in _obroty(nr):
        tt = t[idx]
        if (od is not None and tt.max() < od) or (do is not None and tt.min() >= do):
            continue
        x, y = xr[idx], yr[idx]
        for klucz, wart in (("przod", x[(x > 0) & (np.abs(y) < pol_szer)]),
                            ("tyl", -x[(x < 0) & (np.abs(y) < pol_szer)]),
                            ("lewo", y[(y > 0) & (np.abs(x) < pol_dl)]),
                            ("prawo", -y[(y < 0) & (np.abs(x) < pol_dl)])):
            if len(wart):
                zbior[klucz].append(float(wart.min()))
    return {k: (float(np.median(v)) if v else None) for k, v in zbior.items()}


class PolePodobienstwa:
    """Pole podobienstwa z punktow dotychczasowych obrotow: exp(-d^2 / 2 sigma^2), gdzie d to odleglosc
    do najblizszego punktu mapy. Wartosc nie rosnie od liczby obrotow, ktore widzialy to samo miejsce,
    wiec szczyt przy scianie zostaje ostry (suma trafien nasycala sie i dawala szerokie plateau)."""

    def __init__(self, polowa_boku, komorka, sigma):
        self.k = komorka
        self.p0 = -polowa_boku
        self.n = int(math.ceil(2 * polowa_boku / komorka)) + 1
        self.pole = np.zeros((self.n, self.n), dtype=np.float32)
        r = int(math.ceil(3 * sigma))
        oy, ox = np.mgrid[-r:r + 1, -r:r + 1]
        self.przes = list(zip(ox.ravel(), oy.ravel(),
                              np.exp(-(ox ** 2 + oy ** 2) / (2 * sigma ** 2)).ravel().astype(np.float32)))

    def _indeksy(self, x, y):
        ix = np.rint((x - self.p0) / self.k).astype(np.int64)
        iy = np.rint((y - self.p0) / self.k).astype(np.int64)
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        return ix, iy, ok

    def dodaj(self, x, y):
        ix, iy, ok = self._indeksy(x, y)
        komorki = np.unique(iy[ok] * self.n + ix[ok])
        iy, ix = np.divmod(komorki, self.n)
        for ox, oy, w in self.przes:
            jx, jy = ix + ox, iy + oy
            m = (jx >= 0) & (jx < self.n) & (jy >= 0) & (jy < self.n)
            np.maximum.at(self.pole, (jy[m], jx[m]), w)

    def wartosc(self, x, y):
        ix, iy, ok = self._indeksy(x, y)
        v = np.zeros(np.shape(x), dtype=np.float32)
        v[ok] = self.pole[iy[ok], ix[ok]]
        return v


def dopasuj_skany(t, nr, xr, yr, kurs_imu, t_ruchu, t_stopu):
    """Polozenie robota (srodka lidaru) dla kazdego obrotu lidaru.

    Zwraca tablice: czas srodka obrotu, x, y, poprawka kursu [rad], zgodnosc z mapa (0..1 albo nan).
    """
    def kurs(tt):
        if len(kurs_imu) == 0:
            return np.zeros(np.shape(tt))
        return np.radians(np.interp(tt, kurs_imu[:, 0], kurs_imu[:, 2]))

    t_kon = float(t.max())
    czas_ruchu = max(0.0, (t_stopu if t_stopu is not None else t_kon) - (t_ruchu or 0.0))
    pole = PolePodobienstwa(0.6 * czas_ruchu + DOP_ZASIEG + 1.0, DOP_KOMORKA, DOP_SIGMA)

    wynik = []
    x = y = dth = v = 0.0
    t_poprz = None
    for idx in _obroty(nr):
        idx = idx[xr[idx] ** 2 + yr[idx] ** 2 <= DOP_ZASIEG ** 2]
        if len(idx) < 30:
            continue
        ti, px_l, py_l = t[idx], xr[idx], yr[idx]
        tm = float(np.median(ti))
        th_i = kurs(ti)
        th_m = float(kurs(np.array([tm]))[0])
        przed_ruchem = t_ruchu is None or tm < t_ruchu
        po_stopie = t_stopu is not None and tm > t_stopu + 0.4
        v_pred = 0.0 if (przed_ruchem or po_stopie) else v
        dt = 0.0 if t_poprz is None else tm - t_poprz

        def punkty(sx, sy, poprawka, v_pred=v_pred, ti=ti, th_i=th_i, tm=tm, px_l=px_l, py_l=py_l):
            """Punkty obrotu w ukladzie mapy, gdy w chwili tm robot jest w (sx, sy)."""
            th = th_i + poprawka
            c, s = np.cos(th), np.sin(th)
            droga = v_pred * (ti - tm)          # ruch robota w trakcie obrotu glowicy
            return sx + droga * c + c * px_l - s * py_l, sy + droga * s + s * px_l + c * py_l

        if przed_ruchem:
            bx, by, bdth, zgodnosc = 0.0, 0.0, 0.0, float("nan")     # robot stoi na starcie
        else:
            kier = th_m + dth
            pred_x, pred_y = x + v_pred * dt * math.cos(kier), y + v_pred * dt * math.sin(kier)

            def szukaj(sx, sy, okno, katy):
                zp, zb, krok = okno
                fw, bk = np.meshgrid(np.arange(-zp, zp + 1e-9, krok), np.arange(-zb, zb + 1e-9, krok))
                fw, bk = fw.ravel(), bk.ravel()
                c, s = math.cos(kier), math.sin(kier)
                ox, oy = c * fw - s * bk, s * fw + c * bk
                # odleglosc kandydatow od przewidywania, w ukladzie robota (do przodu / w bok)
                dx, dy = sx + ox - pred_x, sy + oy - pred_y
                kara = KARA * (((c * dx + s * dy) / 0.10) ** 2 + ((-s * dx + c * dy) / 0.05) ** 2)
                najlepszy = None
                for dk in katy:
                    wx, wy = punkty(sx, sy, dth + dk)
                    ocena = pole.wartosc(wx[None, :] + ox[:, None], wy[None, :] + oy[:, None]).mean(axis=1)
                    ocena = ocena - kara - KARA * (dk / math.radians(0.5)) ** 2
                    i = int(np.argmax(ocena))
                    if najlepszy is None or ocena[i] > najlepszy[0]:
                        najlepszy = (ocena[i], sx + ox[i], sy + oy[i], dth + dk)
                return najlepszy

            _, gx, gy, _ = szukaj(pred_x, pred_y, ZGRUBNE, [0.0])
            _, bx, by, bdth = szukaj(gx, gy, DOKLADNE, KATY)
            bdth = max(-math.radians(3), min(math.radians(3), bdth))
            wx, wy = punkty(bx, by, bdth)
            zgodnosc = float(np.mean(pole.wartosc(wx, wy) > PROG_ZGODNOSCI))
            if dt > 0 and not po_stopie:
                v_nowa = ((bx - x) * math.cos(kier) + (by - y) * math.sin(kier)) / dt
                v = 0.5 * v + 0.5 * min(max(v_nowa, 0.0), 0.8)
            if po_stopie:
                v = 0.0

        x, y, dth, t_poprz = bx, by, bdth, tm
        wynik.append((tm, x, y, dth, zgodnosc))
        pole.dodaj(*punkty(x, y, dth))
    w = np.array(wynik, dtype=float).reshape(-1, 5)
    return w[:, 0], w[:, 1], w[:, 2], w[:, 3], w[:, 4]


def siatka_zajetosci(u, v, ru, rv, nr, zakres):
    """Siatka: 0 = przeszkoda, 1 = wolne (przeszedl przez nie promien), 0.75 = nieznane."""
    umin, umax, vmin, vmax = zakres
    nu = int(math.ceil((umax - umin) / KOMORKA))
    nv = int(math.ceil((vmax - vmin) / KOMORKA))
    trafienia = np.zeros((nv, nu), dtype=np.int32)
    wolne = np.zeros((nv, nu), dtype=np.int32)

    def indeksy(pu, pv):
        iu = np.clip(((pu - umin) / KOMORKA).astype(int), 0, nu - 1)
        iv = np.clip(((pv - vmin) / KOMORKA).astype(int), 0, nv - 1)
        return iv, iu

    for idx in _obroty(nr):                                  # obrot po obrocie, zeby oszczedzac pamiec
        su, sv, eu, ev = ru[idx], rv[idx], u[idx], v[idx]
        dl = np.hypot(eu - su, ev - sv)
        k = int(math.ceil(dl.max() / KOMORKA)) + 1
        f = (np.arange(k) / k)[:, None]
        ok = f * dl < dl - 1.5 * KOMORKA                     # bez komorki, w ktorej promien sie konczy
        np.add.at(wolne, indeksy((su + f * (eu - su))[ok], (sv + f * (ev - sv))[ok]), 1)
        np.add.at(trafienia, indeksy(eu, ev), 1)

    obraz = np.full((nv, nu), 0.75)
    obraz[wolne > 0] = 1.0
    przeszkoda = (trafienia >= 2) | ((trafienia == 1) & (wolne <= 2))
    grube = przeszkoda.copy()                                # pogrubienie o 1 komorke dla czytelnosci
    grube[1:, :] |= przeszkoda[:-1, :]
    grube[:-1, :] |= przeszkoda[1:, :]
    grube[:, 1:] |= przeszkoda[:, :-1]
    grube[:, :-1] |= przeszkoda[:, 1:]
    obraz[grube] = 0.0
    return obraz


def _obrys_robota(x, y, kurs, ust):
    """Prostokat robota w ukladzie rysunku (u w prawo, v do przodu)."""
    przod = ust["PRZOD_OD_LIDARU"]
    tyl = przod - ust["DLUGOSC_ROBOTA"]
    pol = ust["SZEROKOSC_ROBOTA"] / 2
    rogi = np.array([[przod, pol], [przod, -pol], [tyl, -pol], [tyl, pol], [przod, pol]])
    c, s = math.cos(kurs), math.sin(kurs)
    xs = x + c * rogi[:, 0] - s * rogi[:, 1]
    ys = y + s * rogi[:, 0] + c * rogi[:, 1]
    return -ys, xs


def _zaokr(w, n=3):
    return None if w is None else round(w, n)


def chmura(folder):
    """Wczytuje przejazd, liczy polozenie robota (dopasowanie skanow) i punkty w ukladzie mapy.

    Uklad mapy: u w prawo, v do przodu, poczatek w srodku lidaru na starcie. Wynik jest wspolny
    dla mapy pogladowej (zbuduj_mape) i czystej mapy (czysta_mapa.py)."""
    folder = Path(folder)
    info, p, imu = wczytaj(folder)
    ust, wyn = info["ustawienia"], info["wyniki"]
    p = p[p[:, 3] <= MAX_ZASIEG]
    if len(p) == 0:
        raise ValueError("brak punktow lidaru w zapisie")
    t, nr, kat, odl = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
    xr, yr = uklad_robota(kat, odl, ust)
    t_ruchu, t_stopu = wyn.get("t_start_jazdy_s"), wyn.get("t_stop_s")
    tk, xk, yk, dthk, zgk = dopasuj_skany(t, nr, xr, yr, imu, t_ruchu, t_stopu)

    def kurs(tt):
        baza = np.radians(np.interp(tt, imu[:, 0], imu[:, 2])) if len(imu) else np.zeros(np.shape(tt))
        return baza + np.interp(tt, tk, dthk)

    rx, ry, rk = np.interp(t, tk, xk), np.interp(t, tk, yk), kurs(t)
    xw = rx + np.cos(rk) * xr - np.sin(rk) * yr
    yw = ry + np.sin(rk) * xr + np.cos(rk) * yr
    return {"folder": folder, "ust": ust, "wyn": wyn, "t": t, "nr": nr, "xr": xr, "yr": yr,
            "u": -yw, "v": xw, "ru": -ry, "rv": rx,
            "tk": tk, "xk": xk, "yk": yk, "kurs_k": kurs(tk), "dthk": dthk, "zgk": zgk}


def zbuduj_mape(folder, c=None):
    """Mapa pogladowa (chmura punktow + siatka zajetosci). c: wynik chmura(folder), jesli juz policzony."""
    c = chmura(folder) if c is None else c
    folder, ust, wyn = c["folder"], c["ust"], c["wyn"]
    t, nr, xr, yr = c["t"], c["nr"], c["xr"], c["yr"]
    u, v, ru, rv = c["u"], c["v"], c["ru"], c["rv"]
    tk, xk, yk, dthk, zgk = c["tk"], c["xk"], c["yk"], c["dthk"], c["zgk"]
    t_ruchu, t_stopu = wyn.get("t_start_jazdy_s"), wyn.get("t_stop_s")

    # ---- wyniki liczbowe ----
    droga = float(math.hypot(xk[-1] - xk[0], yk[-1] - yk[0]))
    start = przeszkody(t, nr, xr, yr, do=t_ruchu)
    koniec = przeszkody(t, nr, xr, yr, od=None if t_stopu is None else t_stopu + 0.3)
    przod_k = koniec["przod"]
    zg = zgk[np.isfinite(zgk)]
    kurs_k = float(np.degrees(c["kurs_k"][-1]))
    metryki = {
        "droga_m": round(droga, 3),
        "czas_jazdy_s": wyn.get("czas_jazdy_s"),
        "predkosc_srednia_mps": round(droga / wyn["czas_jazdy_s"], 3) if wyn.get("czas_jazdy_s") else None,
        "przod_robota_od_przeszkody_na_koncu_m": None if przod_k is None
        else round(przod_k - ust["PRZOD_OD_LIDARU"], 3),
        "kurs_koncowy_deg": round(kurs_k, 2),
        "poprawka_kursu_zyroskopu_deg": round(float(np.degrees(dthk[-1])), 2),
        "przeszkoda_przed_na_starcie_m": _zaokr(start["przod"]),
        "przeszkoda_za_na_starcie_m": _zaokr(start["tyl"]),
        "lewo_na_starcie_m": _zaokr(start["lewo"]),
        "prawo_na_starcie_m": _zaokr(start["prawo"]),
        "kontrola_drogi_z_przeszkody_przed_m": None if start["przod"] is None or przod_k is None
        else round(start["przod"] - przod_k, 3),
        "zgodnosc_skanow_mediana": None if len(zg) == 0 else round(float(np.median(zg)), 3),
        "liczba_punktow": int(len(t)),
        "liczba_obrotow_lidaru": int(len(tk)),
    }

    # ---- rysunek ----
    zapas = 0.25
    umin, umax = min(u.min(), ru.min()) - zapas, max(u.max(), ru.max()) + zapas
    vmin, vmax = min(v.min(), rv.min()) - zapas, max(v.max(), rv.max()) + zapas
    zakres = (umin, umax, vmin, vmax)
    obraz = siatka_zajetosci(u, v, ru, rv, nr, zakres)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 7.5), constrained_layout=True)
    sc = ax1.scatter(u, v, c=t, s=1.5, cmap="viridis", linewidths=0)
    fig.colorbar(sc, ax=ax1, label="czas pomiaru [s]", shrink=0.8)
    ax2.imshow(obraz, cmap="gray", vmin=0, vmax=1, origin="lower", extent=zakres, interpolation="nearest")
    kurs_k_rad = c["kurs_k"]
    for ax in (ax1, ax2):
        ax.plot(-yk, xk, "-", color="red", lw=2, label="tor robota (srodek lidaru)")
        for i, kolor, opis in ((0, "tab:blue", "start"), (-1, "tab:red", "koniec")):
            ou, ov = _obrys_robota(xk[i], yk[i], kurs_k_rad[i], ust)
            ax.plot(ou, ov, "-", color=kolor, lw=1.5, label=f"robot: {opis}")
        ax.set_aspect("equal")
        ax.set_xlim(umin, umax)
        ax.set_ylim(vmin, vmax)
        ax.set_xlabel("w prawo [m]")
        ax.set_ylabel("do przodu [m]")
        ax.grid(alpha=0.3)
    ax1.set_title("Chmura punktow z lidaru (kolor = czas pomiaru)")
    ax2.set_title("Siatka zajetosci: czarne = przeszkoda, biale = wolne, szare = nieznane")
    ax1.legend(loc="lower left", fontsize=8)

    linie = [f"droga (dopasowanie skanow): {droga:.2f} m"
             + (f" w {wyn['czas_jazdy_s']:.1f} s" if wyn.get("czas_jazdy_s") else "")]
    if metryki["kontrola_drogi_z_przeszkody_przed_m"] is not None:
        linie.append(f"kontrola: przeszkoda przed robotem {start['przod']:.2f} -> {przod_k:.2f} m "
                     f"(roznica {metryki['kontrola_drogi_z_przeszkody_przed_m']:.2f} m)")
    linie.append(f"kurs na koncu: {kurs_k:+.1f} st. (poprawka zyroskopu {metryki['poprawka_kursu_zyroskopu_deg']:+.1f} st.)")
    if metryki["przod_robota_od_przeszkody_na_koncu_m"] is not None:
        linie.append(f"przod robota - przeszkoda na koncu: ok. "
                     f"{metryki['przod_robota_od_przeszkody_na_koncu_m'] * 100:.0f} cm")
    if start["lewo"] is not None and start["prawo"] is not None:
        linie.append(f"na starcie: lewo {start['lewo']:.2f} m, prawo {start['prawo']:.2f} m")
    if metryki["zgodnosc_skanow_mediana"] is not None:
        linie.append(f"zgodnosc skanow z mapa: {metryki['zgodnosc_skanow_mediana'] * 100:.0f}% punktow")
    ax2.text(0.02, 0.02, "\n".join(linie), transform=ax2.transAxes, fontsize=8, va="bottom",
             bbox=dict(boxstyle="round", facecolor="white", alpha=0.85))
    fig.suptitle(f"{folder.name}: {wyn.get('powod', '')}", fontsize=11)
    png = folder / "mapa.png"
    fig.savefig(png, dpi=120)
    plt.close(fig)
    (folder / "mapa_wyniki.json").write_text(json.dumps(metryki, indent=2, ensure_ascii=False), encoding="utf-8")

    print("---- Mapa ----")
    for linia in linie:
        print(" ", linia)
    print(f"  ({metryki['liczba_punktow']} punktow z {metryki['liczba_obrotow_lidaru']} obrotow lidaru)")
    print("Zapisano:", png)
    return png


def main():
    if len(sys.argv) > 1:
        folder = Path(sys.argv[1])
    else:
        przejazdy = sorted(FOLDER_DANYCH.glob("przejazd_*"))
        if not przejazdy:
            raise SystemExit(f"Brak przejazdow w {FOLDER_DANYCH}")
        folder = przejazdy[-1]
    zbuduj_mape(folder)


if __name__ == "__main__":
    main()
