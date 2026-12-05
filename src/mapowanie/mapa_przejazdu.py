"""Pogladowa mapa z przejazdu robota (dane z mapowanie/jazda_do_sciany.py).

Uzycie (z folderu src):
    uv run python mapowanie/mapa_przejazdu.py                      # najnowszy przejazd z folderu dane/
    uv run python mapowanie/mapa_przejazdu.py dane/przejazd_XXXX    # wskazany przejazd
Wynik: mapa.png i mapa_wyniki.json w folderze przejazdu.

Jak liczone jest polozenie robota (wersja uproszczona, tylko dla jazdy prosto na sciane):
  - kurs: calka z zyroskopu (imu.csv),
  - przejechana droga: zmiana odleglosci do sciany przed robotem i do sciany za robotem, mierzonych
    lidarem w waskim pasie wzdluz osi robota; wygladzona i niemalejaca (robot jedzie tylko do przodu),
  - polozenie: droga odkladana wzdluz biezacego kursu.
Kazdy punkt lidaru dostaje polozenie robota z chwili swojego pomiaru (robot jedzie w trakcie obrotu
glowicy, wiec bez tego sciany bylyby rozmyte o kilka cm).
To nie jest pelny SLAM: przy skretach albo bez scian przed i za robotem polozenie bedzie bledne.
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

KAT_PASMA = 5.0         # [stopnie] polowa szerokosci katowej pasa do pomiaru odleglosci do scian
KOMORKA = 0.02          # [m] rozmiar komorki siatki zajetosci
MAX_ZASIEG = 8.0        # [m] dalsze punkty pomijamy (rzadkie i mniej dokladne)
FOLDER_DANYCH = Path(__file__).resolve().parent.parent / "dane"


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
    """Pomiary lidaru -> uklad robota (x do przodu, y w lewo) i kierunek wzgledem przodu [stopnie, -180..180]."""
    znak = 1.0 if ust["LIDAR_ZGODNIE_Z_ZEGAREM"] else -1.0
    phi_deg = (znak * (ust["KAT_PRZODU"] - kat) + 180.0) % 360.0 - 180.0
    phi = np.radians(phi_deg)
    return odl * np.cos(phi), odl * np.sin(phi), phi_deg


def odleglosci_do_scian(t, nr, xr, yr, phi_deg):
    """Dla kazdego obrotu lidaru: (czas, mediana odleglosci) do sciany przed (F), za (B), z lewej (L), z prawej (R)."""
    pasma = {
        "F": (np.abs(phi_deg) < KAT_PASMA, xr),
        "B": (np.abs(phi_deg) > 180.0 - KAT_PASMA, -xr),
        "L": (np.abs(phi_deg - 90.0) < KAT_PASMA, yr),
        "R": (np.abs(phi_deg + 90.0) < KAT_PASMA, -yr),
    }
    wynik = {k: [] for k in pasma}
    kolejnosc = np.argsort(nr, kind="stable")
    granice = np.flatnonzero(np.diff(nr[kolejnosc])) + 1
    for idx in np.split(kolejnosc, granice):
        for klucz, (maska, wart) in pasma.items():
            sel = idx[maska[idx]]
            if len(sel) >= 2:
                wynik[klucz].append((np.median(t[sel]), np.median(wart[sel])))
    return {k: np.array(v, dtype=float).reshape(-1, 2) for k, v in wynik.items()}


def _mediana_ruchoma(y, okno=5):
    if len(y) < okno:
        return y.copy()
    p = okno // 2
    yp = np.pad(y, p, mode="edge")
    return np.array([np.median(yp[i:i + okno]) for i in range(len(y))])


def _niemalejacy(y):
    """Regresja izotoniczna (algorytm PAVA): najblizszy w sensie MNK ciag niemalejacy."""
    bloki = []
    for v in y:
        bloki.append([float(v), 1])
        while len(bloki) > 1 and bloki[-2][0] / bloki[-2][1] > bloki[-1][0] / bloki[-1][1]:
            s, c = bloki.pop()
            bloki[-1][0] += s
            bloki[-1][1] += c
    return np.concatenate([np.full(c, s / c) for s, c in bloki]) if bloki else np.array([])


def _w_przedziale(a, od=None, do=None):
    m = np.ones(len(a), dtype=bool)
    if od is not None:
        m &= a[:, 0] >= od
    if do is not None:
        m &= a[:, 0] < do
    return a[m, 1]


def _mediana(w):
    return float(np.median(w)) if len(w) else None


def droga_robota(sciany, t_ruchu):
    """Probki (czas, przejechana droga [m]) z odleglosci do scian przed i za robotem + odleglosci bazowe."""
    bazy, probki = {}, []
    for klucz, znak in (("F", -1.0), ("B", 1.0)):     # przod: droga = F0 - F, tyl: droga = B - B0
        a = sciany[klucz]
        baza = _mediana(_w_przedziale(a, do=t_ruchu)) if t_ruchu is not None else _mediana(a[:, 1])
        if baza is None:
            continue
        bazy[klucz] = baza
        probki.append(np.column_stack([a[:, 0], znak * (a[:, 1] - baza)]))
    if not probki:
        return None, bazy
    pr = np.vstack(probki)
    pr = pr[np.argsort(pr[:, 0])]
    if t_ruchu is not None:
        pr[pr[:, 0] < t_ruchu, 1] = 0.0               # przed ruszeniem robot stoi
    pr[:, 1] = _niemalejacy(_mediana_ruchoma(pr[:, 1]))
    return pr, bazy


def trajektoria(probki, imu, t_od, t_do, krok=0.005):
    """Polozenie (x, y) i kurs robota na gestej siatce czasu."""
    tt = np.arange(t_od, t_do + krok, krok)
    s = np.interp(tt, probki[:, 0], probki[:, 1]) if probki is not None else np.zeros_like(tt)
    kurs = np.radians(np.interp(tt, imu[:, 0], imu[:, 2])) if len(imu) else np.zeros_like(tt)
    ds = np.diff(s, prepend=s[0])
    return tt, np.cumsum(ds * np.cos(kurs)), np.cumsum(ds * np.sin(kurs)), kurs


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

    kolejnosc = np.argsort(nr, kind="stable")
    granice = np.flatnonzero(np.diff(nr[kolejnosc])) + 1
    for idx in np.split(kolejnosc, granice):          # obrot po obrocie, zeby nie zuzyc pamieci
        su, sv, eu, ev = ru[idx], rv[idx], u[idx], v[idx]
        dl = np.hypot(eu - su, ev - sv)
        k = int(math.ceil(dl.max() / KOMORKA)) + 1
        f = (np.arange(k) / k)[:, None]
        ok = f * dl < dl - 1.5 * KOMORKA                # bez komorki, w ktorej promien sie konczy
        pu = (su + f * (eu - su))[ok]
        pv = (sv + f * (ev - sv))[ok]
        np.add.at(wolne, indeksy(pu, pv), 1)
        np.add.at(trafienia, indeksy(eu, ev), 1)

    obraz = np.full((nv, nu), 0.75)
    obraz[wolne > 0] = 1.0
    # przeszkoda: co najmniej 2 trafienia (pojedyncze moga byc szumem), albo 1 trafienie w miejscu,
    # przez ktore prawie nie przechodzily promienie
    przeszkoda = (trafienia >= 2) | ((trafienia == 1) & (wolne <= 2))
    # pogrubienie o 1 komorke, zeby sciany widziane pod ostrym katem nie wychodzily przerywane
    grube = przeszkoda.copy()
    grube[1:, :] |= przeszkoda[:-1, :]
    grube[:-1, :] |= przeszkoda[1:, :]
    grube[:, 1:] |= przeszkoda[:, :-1]
    grube[:, :-1] |= przeszkoda[:, 1:]
    obraz[grube] = 0.0
    return obraz


def _obrys_robota(x, y, kurs, ust):
    """Prostokat robota (uklad mapy: u w prawo, v do przodu)."""
    przod = ust["PRZOD_OD_LIDARU"]
    tyl = przod - ust["DLUGOSC_ROBOTA"]
    pol = ust["SZEROKOSC_ROBOTA"] / 2
    rogi = np.array([[przod, pol], [przod, -pol], [tyl, -pol], [tyl, pol], [przod, pol]])
    c, s = math.cos(kurs), math.sin(kurs)
    xs = x + c * rogi[:, 0] - s * rogi[:, 1]
    ys = y + s * rogi[:, 0] + c * rogi[:, 1]
    return -ys, xs


def zbuduj_mape(folder):
    folder = Path(folder)
    info, p, imu = wczytaj(folder)
    ust, wyn = info["ustawienia"], info["wyniki"]
    p = p[p[:, 3] <= MAX_ZASIEG]
    if len(p) == 0:
        raise ValueError("brak punktow lidaru w zapisie")
    t, nr, kat, odl = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
    xr, yr, phi_deg = uklad_robota(kat, odl, ust)

    t_ruchu = wyn.get("t_start_jazdy_s")
    t_stopu = wyn.get("t_stop_s")
    sciany = odleglosci_do_scian(t, nr, xr, yr, phi_deg)
    probki, bazy = droga_robota(sciany, t_ruchu)
    tt, px, py, pk = trajektoria(probki, imu, float(t.min()), float(t.max()))

    # punkty w ukladzie mapy (poczatek: srodek lidaru na starcie, v = do przodu, u = w prawo)
    rx, ry, rk = np.interp(t, tt, px), np.interp(t, tt, py), np.interp(t, tt, pk)
    xw = rx + np.cos(rk) * xr - np.sin(rk) * yr
    yw = ry + np.sin(rk) * xr + np.cos(rk) * yr
    u, v, ru, rv = -yw, xw, -ry, rx

    # ---- wyniki liczbowe ----
    droga = float(probki[-1, 1]) if probki is not None else 0.0
    F0, B0 = bazy.get("F"), bazy.get("B")
    po_stopie = None if t_stopu is None else t_stopu + 0.3
    Fk = _mediana(_w_przedziale(sciany["F"], od=po_stopie)) if po_stopie else None
    Bk = _mediana(_w_przedziale(sciany["B"], od=po_stopie)) if po_stopie else None
    if Fk is not None:
        przod_koniec, skad = Fk, "lidar, sciana przed robotem"
    elif F0 is not None and B0 is not None and Bk is not None:
        przod_koniec, skad = F0 + B0 - Bk, "ze sciany za robotem (przednia poza zasiegiem lidaru)"
    elif F0 is not None:
        przod_koniec, skad = F0 - droga, "z przejechanej drogi"
    else:
        przod_koniec, skad = None, "brak danych"
    reszty = []
    if probki is not None:
        for klucz, znak in (("F", -1.0), ("B", 1.0)):
            a = sciany[klucz]
            if klucz in bazy and len(a):
                reszty.append(znak * (a[:, 1] - bazy[klucz]) - np.interp(a[:, 0], probki[:, 0], probki[:, 1]))
    rms = float(np.sqrt(np.mean(np.concatenate(reszty) ** 2))) if reszty else None
    L0 = _mediana(_w_przedziale(sciany["L"], do=t_ruchu))
    R0 = _mediana(_w_przedziale(sciany["R"], do=t_ruchu))
    kurs_koniec = float(np.degrees(pk[-1]))
    metryki = {
        "droga_m": round(droga, 3),
        "czas_jazdy_s": wyn.get("czas_jazdy_s"),
        "predkosc_srednia_mps": round(droga / wyn["czas_jazdy_s"], 3) if wyn.get("czas_jazdy_s") else None,
        "przod_robota_od_sciany_na_koncu_m": None if przod_koniec is None
        else round(przod_koniec - ust["PRZOD_OD_LIDARU"], 3),
        "przod_robota_od_sciany_skad": skad,
        "kurs_koncowy_deg": round(kurs_koniec, 2),
        "odleglosc_przod_tyl_na_starcie_m": None if F0 is None or B0 is None else round(F0 + B0, 3),
        "odleglosc_lewo_prawo_na_starcie_m": None if L0 is None or R0 is None else round(L0 + R0, 3),
        "spojnosc_polozenia_rms_m": None if rms is None else round(rms, 4),
        "liczba_punktow": int(len(p)),
        "liczba_obrotow_lidaru": int(len(np.unique(nr))),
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
    tor_u, tor_v = -py, px
    for ax in (ax1, ax2):
        ax.plot(tor_u, tor_v, "-", color="red", lw=2, label="tor robota (srodek lidaru)")
        for idx, kolor, opis in ((0, "tab:blue", "start"), (-1, "tab:red", "koniec")):
            ou, ov = _obrys_robota(px[idx], py[idx], pk[idx], ust)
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

    linie = [f"droga: {droga:.2f} m" + (f" w {wyn['czas_jazdy_s']:.1f} s" if wyn.get("czas_jazdy_s") else ""),
             f"kurs na koncu: {kurs_koniec:+.1f} st."]
    if metryki["przod_robota_od_sciany_na_koncu_m"] is not None:
        linie.append(f"przod robota - sciana na koncu: ok. {metryki['przod_robota_od_sciany_na_koncu_m'] * 100:.0f} cm")
    if metryki["odleglosc_przod_tyl_na_starcie_m"] is not None:
        linie.append(f"sciana przed - sciana za (start): {metryki['odleglosc_przod_tyl_na_starcie_m']:.2f} m")
    if metryki["odleglosc_lewo_prawo_na_starcie_m"] is not None:
        linie.append(f"lewo - prawo (start): {metryki['odleglosc_lewo_prawo_na_starcie_m']:.2f} m")
    if rms is not None:
        linie.append(f"spojnosc polozenia (RMS): {rms * 100:.1f} cm")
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
