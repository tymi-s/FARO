"""Siatka punktow pomiarowych na mapie pomieszczenia (dyskretyzacja mapy z eksploracji).

Robot ma zmierzyc parametry sieci Wi-Fi w wezlach regularnej siatki rozlozonej na pomieszczeniu.
Ten modul wyznacza wezly na mapie zajetosci i rysuje widok z gory: mapa, siatka i wezly.

Uzycie (z folderu src):
    uv run python mapowanie/siatka.py                          # najnowsza eksploracja z dane/
    uv run python mapowanie/siatka.py dane/eksploracja_XXXX     # wskazana eksploracja
    uv run python mapowanie/siatka.py dane/przejazd_XXXX        # stary przejazd do sciany (mapa niepelna)
Wynik w tym samym folderze: siatka.json (wezly w ukladzie mapy) i siatka.png (widok z gory).

Gestosc siatki ustawiaja stale KROK_X i KROK_Y (odstep wezlow wzdluz osi x i y mapy); rowne wartosci
daja siatke kwadratowa. Przy uruchomieniu zmieniaja je --krok, --krok-x i --krok-y.

Jak powstaje siatka:
1. Miejsca dostepne: komorki mapy, w ktorych moze stac srodek lidaru robota, tak samo jak przy
   planowaniu eksploracji (planowanie.Planer.przestrzen: przeszkody i nieznane miejsca pogrubione
   o obrys robota z marginesem), i do ktorych da sie dojechac ze startu (Dijkstra po komorkach).
2. Kierunek scian: komorki przeszkod obracamy o kolejne katy z przedzialu -45..45 st. i liczymy
   histogramy ich wspolrzednych w obu osiach. Sciana rownolegla do osi trafia do jednego slupka,
   ukosna rozklada sie na wiele, wiec wybieramy kat z najwieksza suma kwadratow slupkow.
   Linie siatki biegna wtedy rownolegle do scian, nawet gdy robot stal na starcie ukosnie.
3. Polozenie calej siatki: sprawdzamy przesuniecia calej siatki o 0..KROK_SIATKI w obu osiach
   (co komorke mapy) i wybieramy to, przy ktorym najwiecej wezlow wypada w miejscach dostepnych,
   a przy remisie wezly sa najdalej od granicy tych miejsc (siatka wysrodkowana miedzy scianami).
4. Punkty siatki w miejscach niedostepnych (mebel, za blisko sciany, brak dojazdu) pomijamy:
   tam pomiaru nie bedzie. Wezly nie sa przesuwane, wiec wszystkie leza dokladnie na siatce.
5. Numeracja wezykiem: wiersz po wierszu (od dolu rysunku), na przemian w prawo i w lewo.

Wezel to miejsce, w ktorym ma stanac srodek lidaru, z kursem jak na starcie eksploracji (robot
jezdzi bez obracania sie). Uklad wspolrzednych jak w slam.py: x do przodu, y w lewo (na starcie),
poczatek w srodku lidaru na starcie.
"""
import argparse
import json
import math
import sys
from datetime import datetime
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

import planowanie as pl  # noqa: E402
import slam  # noqa: E402
from robot import OBRYS  # noqa: E402

KROK_X = 2.50           # [m] odstep wezlow wzdluz osi x mapy (do przodu robota na starcie)
KROK_Y = 1.00           # [m] odstep wezlow wzdluz osi y mapy (w lewo od robota na starcie)
KROK_SIATKI = (KROK_X, KROK_Y)   # gestosc siatki; rowne wartosci daja siatke kwadratowa
                        # W korytarzu z 15.12.2026 (siatka 0,5 m, 149 wezlow) wezly pominiete co drugi
                        # na szachownice (0,71 m, ta sama gestosc co siatka 0,7 m) dawaly sie odtworzyc
                        # procesem gaussowskim prawie tak samo dobrze jak z pelnej siatki (blad 5,9 wobec
                        # 5,7 dB), siatka 1,0 m - wyraznie gorzej (6,7 dB). Wiekszosc bledu (ok. 5,5 dB)
                        # to zmiany sygnalu na odcinkach krotszych niz 0,5 m. W dlugim korytarzu rzadsza
                        # siatka wzdluz jednej osi skraca przejazd kosztem rozdzielczosci w tej osi.
MARGINES = pl.MARGINES  # [m] odstep obrysu robota od przeszkod w wezle (jak przy planowaniu jazdy)
ZASIEG_PRZEJAZDU = 6.0  # [m] stare przejazdy: do mapy ida pomiary blizsze niz to (robot jechal tylko prosto)
FOLDER_DANYCH = Path(__file__).resolve().parent.parent / "dane"


# ---- mapa ----
def wczytaj_mape(folder):
    """Mapa zajetosci z eksploracji (mapa_zajetosci.npz) albo, dla starego przejazdu do sciany,
    zbudowana ze skanow przejazdu. Zwraca slam.Mapa."""
    folder = Path(folder)
    plik = folder / "mapa_zajetosci.npz"
    if plik.exists():
        z = np.load(plik)
        m = slam.Mapa(komorka=float(z["komorka"]))
        iy0 = int(round((float(z["y0"]) - m.p0) / m.k))
        ix0 = int(round((float(z["x0"]) - m.p0) / m.k))
        h, w = z["L"].shape
        m.L[:] = 0.0
        m.obserwowane[:] = False
        m.L[iy0:iy0 + h, ix0:ix0 + w] = z["L"]
        m.obserwowane[iy0:iy0 + h, ix0:ix0 + w] = z["obserwowane"]
        m.wirtualne[iy0:iy0 + h, ix0:ix0 + w] = z["wirtualne"]
        return m
    if (folder / "punkty.csv").exists():
        return mapa_z_przejazdu(folder)
    raise SystemExit(f"W {folder} nie ma mapy (mapa_zajetosci.npz) ani zapisu przejazdu (punkty.csv)")


def mapa_z_przejazdu(folder, zasieg=ZASIEG_PRZEJAZDU):
    """Mapa zajetosci ze starego przejazdu (jazda_do_sciany.py): kazdy obrot glowicy lidaru wstawiony
    w polozeniu z dopasowania skanow (mapa_przejazdu.chmura). Robot przejechal jeden prosty odcinek,
    wiec mapa jest niepelna (cienie za meblami), a zasieg wiekszy niz przy eksploracji."""
    from mapa_przejazdu import _obroty, chmura
    c = chmura(Path(folder))
    m = slam.Mapa(zasieg=zasieg)
    xw, yw = c["v"], -c["u"]                    # punkty w ukladzie mapy (x do przodu, y w lewo)
    rx, ry = c["rv"], -c["ru"]                  # polozenie lidaru w chwili pomiaru
    kurs = np.interp(c["t"], c["tk"], c["kurs_k"])
    for idx in _obroty(c["nr"]):
        if len(idx) < 50:
            continue
        x0, y0, th = float(rx[idx].mean()), float(ry[idx].mean()), float(kurs[idx].mean())
        dx, dy = xw[idx] - x0, yw[idx] - y0
        cs, sn = math.cos(th), math.sin(th)
        m.dodaj_skan((x0, y0, th), cs * dx + sn * dy, -sn * dx + cs * dy, obrys=OBRYS)
    return m


# ---- pomocnicze operacje na maskach ----
def _zalej(maska, ziarna):
    """Komorki maski polaczone (4-sasiedztwo) z komorkami ziaren."""
    z = ziarna & maska
    while True:
        n = z.copy()
        n[1:, :] |= z[:-1, :]
        n[:-1, :] |= z[1:, :]
        n[:, 1:] |= z[:, :-1]
        n[:, :-1] |= z[:, 1:]
        n &= maska
        if np.array_equal(n, z):
            return z
        z = n


def wnetrze(wol, start):
    """Wnetrze pomieszczenia: wolne komorki polaczone ze startem i wszystko, co one otaczaja (meble
    stojace na srodku, nogi stolow, cienie za nimi). Meble przy scianie lacza sie ze sciana, wiec
    do wnetrza nie naleza - jak sciana."""
    z = np.zeros_like(wol)
    z[start] = True
    pokoj = _zalej(wol, z)
    brzeg = np.zeros_like(wol)
    brzeg[0, :] = brzeg[-1, :] = brzeg[:, 0] = brzeg[:, -1] = True
    return ~_zalej(~pokoj, brzeg)


def odleglosc_od_brzegu(maska, maks):
    """Odleglosc komorek maski od jej brzegu w komorkach (1 = na brzegu, 0 poza maska), najwyzej maks."""
    d = np.zeros(maska.shape, dtype=np.int32)
    z = maska.copy()
    for i in range(1, maks + 1):
        d[z] = i
        z = ~pl.rozszerz(~z, -1, 1, -1, 1, True)
    return d


def dostepne(m, start=(0.0, 0.0), margines=MARGINES):
    """Maski na wycinku mapy (jak planowanie.Planer.przestrzen), miejsca dostepne dla robota ("ok":
    srodek lidaru moze tam stac i da sie tam dojechac ze startu), wnetrze pomieszczenia ("pokoj")
    i odleglosc od startu po komorkach ("D" [m], inf = nie da sie dojechac)."""
    s = pl.Planer(m, margines=margines, start=start).przestrzen((start[0], start[1], 0.0))
    przej = s["przej"]
    ny, nx = przej.shape
    sy, sx = (int(v) for v in m.komorka(*start))
    sy, sx = sy - s["y0"], sx - s["x0"]
    if not (0 <= sy < ny and 0 <= sx < nx and przej[sy, sx]):     # start za blisko przeszkody
        ys, xs = np.nonzero(przej)
        if len(ys) == 0:
            raise ValueError("na mapie nie ma miejsca, w ktorym robot sie miesci")
        j = int(np.argmin((ys - sy) ** 2 + (xs - sx) ** 2))
        sy, sx = int(ys[j]), int(xs[j])
    D, _, _ = pl.dijkstra(bytearray(przej.ravel().tobytes()), nx, [1.0] * (ny * nx),
                          [(0.0, sy * nx + sx, 0)], -1, m.k)
    s["D"] = np.array(D).reshape(ny, nx)
    s["ok"] = np.isfinite(s["D"])
    s["pokoj"] = wnetrze(s["wol"], (sy, sx))
    s["wirt"] = m.wirtualne[s["y0"]:s["y0"] + ny, s["x0"]:s["x0"] + nx]
    s["start_komorka"] = (sy, sx)
    return s


# ---- siatka ----
def kierunek_scian(x, y, komorka=slam.KOMORKA):
    """Kat [rad] z przedzialu [-45, 45) st.: w ukladzie obroconym o ten kat sciany sa rownolegle
    do osi (najwezsze histogramy wspolrzednych punktow przeszkod)."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    if len(x) < 10:
        return 0.0

    def ocena(a):
        c, s = math.cos(a), math.sin(a)
        w = 0.0
        for q in (c * x + s * y, -s * x + c * y):
            q = (q - q.min()) / komorka
            for przes in (0.0, 0.5):                    # dwa ulozenia slupkow: mniej przypadku
                h = np.bincount(np.floor(q + przes).astype(np.int64)).astype(float)
                w += float((h * h).sum())
        return w

    katy = np.radians(np.arange(-45.0, 45.0, 1.0))
    a0 = katy[int(np.argmax([ocena(a) for a in katy]))]
    drobne = a0 + np.radians(np.arange(-1.0, 1.0001, 0.1))
    a = float(drobne[int(np.argmax([ocena(a) for a in drobne]))])
    return (a + math.pi / 4) % (math.pi / 2) - math.pi / 4


def kroki(krok):
    """Krok siatki jako para (os x, os y). Przyjmuje jedna liczbe (siatka kwadratowa) albo pare."""
    if isinstance(krok, (int, float)):
        return float(krok), float(krok)
    ku, kv = krok
    return float(ku), float(kv)


def opis_kroku(krok):
    """Krok siatki w opisie: jedna wartosc dla siatki kwadratowej, inaczej 'x na y'."""
    ku, kv = kroki(krok)
    return f"{ku:.2f} m" if abs(ku - kv) < 1e-9 else f"{ku:.2f} m na {kv:.2f} m"


def zbuduj_siatke(m, krok=KROK_SIATKI, start=(0.0, 0.0), margines=MARGINES):
    """Wezly siatki o odstepach krok (jedna liczba albo para dla osi x i y) na mapie m.
    Zwraca slownik: krok, kat, wezly, pominiete i dane do rysunku."""
    ku, kv = kroki(krok)
    s = dostepne(m, start, margines)
    k = m.k
    ok, pokoj = s["ok"], s["pokoj"]
    ny, nx = ok.shape
    cx = m.srodek(np.arange(nx) + s["x0"])           # x srodkow kolumn wycinka
    cy = m.srodek(np.arange(ny) + s["y0"])           # y srodkow wierszy wycinka

    # kierunek scian z przeszkod przy wnetrzu (bez tego, co lidar widzial za drzwiami)
    iy, ix = np.nonzero(s["zaj"] & ~s["wirt"] & pl.rozszerz(pokoj, -2, 2, -2, 2, False))
    kat = kierunek_scian(cx[ix], cy[iy], k)
    c, sn = math.cos(kat), math.sin(kat)

    def do_siatki(x, y):
        return c * x + sn * y, -sn * x + c * y

    def do_mapy(u, v):
        return c * u - sn * v, sn * u + c * v

    if not ok.any():
        raise ValueError("brak miejsc dostepnych dla robota")
    iy_p, ix_p = np.nonzero(pokoj | ok)
    u_p, v_p = do_siatki(cx[ix_p], cy[iy_p])
    umin, umax, vmin, vmax = u_p.min(), u_p.max(), v_p.min(), v_p.max()
    zapas = odleglosc_od_brzegu(ok, max(1, int(round(min(ku, kv) / 2 / k))))

    def wezly_siatki(ou, ov):
        i = np.arange(math.floor((umin - ou) / ku), math.ceil((umax - ou) / ku) + 1)
        j = np.arange(math.floor((vmin - ov) / kv), math.ceil((vmax - ov) / kv) + 1)
        ii, jj = np.meshgrid(i, j, indexing="ij")
        X, Y = do_mapy(ou + ii * ku, ov + jj * kv)
        ry, rx = m.komorka(X, Y)
        ry, rx = ry - s["y0"], rx - s["x0"]
        w = (ry >= 0) & (ry < ny) & (rx >= 0) & (rx < nx)
        ry, rx = np.where(w, ry, 0), np.where(w, rx, 0)
        return ii, jj, X, Y, ry, rx, w, w & ok[ry, rx]

    # polozenie calej siatki: najwiecej wezlow w miejscach dostepnych, potem jak najdalej od ich brzegu
    n_u = min(26, max(1, int(round(ku / k))))
    n_v = min(26, max(1, int(round(kv / k))))
    najl = None
    for a in range(n_u):
        for b in range(n_v):
            ou, ov = a * ku / n_u, b * kv / n_v
            *_, ry, rx, _, dobre = wezly_siatki(ou, ov)
            ocena = (int(dobre.sum()), float(np.sqrt(zapas[ry[dobre], rx[dobre]]).sum()))
            if najl is None or ocena > najl[0]:
                najl = (ocena, ou, ov)
    _, ou, ov = najl
    ii, jj, X, Y, ry, rx, w, dobre = wezly_siatki(ou, ov)
    w_pokoju = w & pokoj[ry, rx]

    # wezly tylko w punktach siatki, w ktorych robot sie miesci; pozostale punkty w pokoju sa pominiete
    wezly = [{"i": int(ii[a, b]), "j": int(jj[a, b]), "x": float(X[a, b]), "y": float(Y[a, b]),
              "D": float(s["D"][ry[a, b], rx[a, b]])} for a, b in zip(*np.nonzero(dobre))]
    pominiete = [{"i": int(ii[a, b]), "j": int(jj[a, b]), "x": float(X[a, b]), "y": float(Y[a, b])}
                 for a, b in zip(*np.nonzero(w_pokoju & ~dobre))]

    # wiersz = staly x siatki (od dolu rysunku), kolumna rosnie w prawo na rysunku (czyli w strone -y)
    wszystkie = wezly + pominiete
    i0 = min((e["i"] for e in wszystkie), default=0)
    j1 = max((e["j"] for e in wszystkie), default=0)
    for e in wszystkie:
        e["wiersz"], e["kolumna"] = e.pop("i") - i0, j1 - e.pop("j")
    wiersze = {w: n for n, w in enumerate(sorted({e["wiersz"] for e in wezly}))}  # kolejne wiersze z wezlami
    wezly.sort(key=lambda e: (e["wiersz"], e["kolumna"] if wiersze[e["wiersz"]] % 2 == 0 else -e["kolumna"]))
    wynik_wezly = []
    for nr, e in enumerate(wezly, start=1):
        wynik_wezly.append({"id": nr, "wiersz": e["wiersz"], "kolumna": e["kolumna"],
                            "x": round(e["x"], 3), "y": round(e["y"], 3), "droga_od_startu_m": round(e["D"], 2)})
    return {"krok": (ku, kv), "kat": kat, "przesuniecie_siatki": (ou, ov), "margines": margines, "start": start,
            "wezly": wynik_wezly,
            "pominiete": [{"wiersz": e["wiersz"], "kolumna": e["kolumna"], "x": round(e["x"], 3),
                           "y": round(e["y"], 3)} for e in pominiete],
            "_rys": {"wycinek": s, "X": X, "Y": Y, "rysowany": w_pokoju | dobre}}


# ---- zapis i rysunek ----
def zapisz(folder, siatka):
    dane = {
        "zrodlo": Path(folder).name,
        "data": datetime.now().isoformat(timespec="seconds"),
        "krok_m": kroki(siatka["krok"])[0] if abs(kroki(siatka["krok"])[0] - kroki(siatka["krok"])[1]) < 1e-9
                  else list(kroki(siatka["krok"])),
        "krok_x_m": kroki(siatka["krok"])[0],
        "krok_y_m": kroki(siatka["krok"])[1],
        "kat_siatki_deg": round(math.degrees(siatka["kat"]), 2),
        "margines_m": siatka["margines"],
        "obrys_robota_m": {"x_tyl": OBRYS[0], "x_przod": OBRYS[1], "y_min": OBRYS[2], "y_max": OBRYS[3]},
        "uklad": "uklad mapy z eksploracji: x do przodu robota na starcie, y w lewo, poczatek w srodku "
                 "lidaru na starcie; (x, y) wezla = miejsce srodka lidaru, kurs jak na starcie",
        "liczba_wezlow": len(siatka["wezly"]),
        "pominietych": len(siatka["pominiete"]),
        "wezly": siatka["wezly"],
        "pominiete": siatka["pominiete"],
    }
    sciezka = Path(folder) / "siatka.json"
    sciezka.write_text(json.dumps(dane, indent=1, ensure_ascii=False), encoding="utf-8")
    return sciezka


def _obrys_startu(start):
    xt, xp, ymin, ymax = OBRYS
    rogi = np.array([[xp, ymax], [xp, ymin], [xt, ymin], [xt, ymax], [xp, ymax]])
    return -(start[1] + rogi[:, 1]), start[0] + rogi[:, 0]


def rysuj(m, siatka, sciezka, tytul=""):
    """Widok z gory (jak mapa_zajetosci.png: do przodu = do gory, w prawo = -y): mapa zajetosci, strefa,
    w ktorej srodek robota nie zmiesci sie przy przeszkodach, siatka i jej wezly z numerami."""
    r = siatka["_rys"]
    s = r["wycinek"]
    k = m.k
    ku, kv = kroki(siatka["krok"])
    kmin = min(ku, kv)
    ok, pokoj = s["ok"], s["pokoj"]
    ny, nx = ok.shape
    rgb = np.full((ny, nx, 3), 0.86)
    rgb[s["wol"]] = 1.0
    rgb[pokoj & s["wol"] & ~ok] = (1.0, 0.88, 0.72)
    rgb[s["zaj"]] = 0.12
    rgb[s["wirt"]] = 0.45
    img = np.transpose(rgb, (1, 0, 2))[:, ::-1]
    xa, ya = m.p0 + s["x0"] * k, m.p0 + s["y0"] * k
    zakres = (-(ya + ny * k), -ya, xa, xa + nx * k)

    iy, ix = np.nonzero(pokoj | ok)
    u_lim = (-(ya + (iy.max() + 1) * k) - 0.35, -(ya + iy.min() * k) + 0.35)
    v_lim = (xa + ix.min() * k - 0.35, xa + (ix.max() + 1) * k + 0.35)
    szer, wys = u_lim[1] - u_lim[0], v_lim[1] - v_lim[0]
    skala = min(1.5, 10.0 / max(szer, wys))              # [cal na metr]
    W, H = szer * skala, wys * skala                     # mapa w calach (rowna skala w obu osiach)
    L_, D_, G_, P_, O_ = 0.8, 0.65, 0.45, 0.3, 3.3       # marginesy: lewy, dolny, gorny, odstep, panel opisu
    fw, fh = L_ + W + P_ + O_, D_ + max(H, 3.8) + G_
    fig = plt.figure(figsize=(fw, fh))
    d = D_ + (max(H, 3.8) - H) / 2
    ax = fig.add_axes((L_ / fw, d / fh, W / fw, H / fh))
    ax_opis = fig.add_axes(((L_ + W + P_) / fw, D_ / fh, O_ / fw, max(H, 3.8) / fh))
    ax.imshow(img, origin="lower", extent=zakres, interpolation="nearest", zorder=0)

    X, Y, rys = r["X"], r["Y"], r["rysowany"]
    odcinki = []
    for di, dj in ((1, 0), (0, 1)):
        a = rys[:X.shape[0] - di, :X.shape[1] - dj] & rys[di:, dj:]
        for i, j in zip(*np.nonzero(a)):
            odcinki.append([(-Y[i, j], X[i, j]), (-Y[i + di, j + dj], X[i + di, j + dj])])
    ax.add_collection(LineCollection(odcinki, colors="#3b7dd8", linewidths=0.8, alpha=0.6, zorder=2))

    pkt_na_m = 72 * skala                                # ok. punktow rysunku na metr
    ms = min(7.5, max(3.0, 0.22 * kmin * pkt_na_m))
    wezly, pom = siatka["wezly"], siatka["pominiete"]
    if pom:
        ax.plot([-e["y"] for e in pom], [e["x"] for e in pom], "x", color="0.55", ms=ms * 0.7, mew=1.0,
                zorder=3)
    ax.plot([-e["y"] for e in wezly], [e["x"] for e in wezly], "o", color="#1f4e9c", ms=ms, zorder=4)
    if kmin * pkt_na_m >= 24:
        for e in wezly:
            ax.annotate(str(e["id"]), (-e["y"], e["x"]), xytext=(3, 3), textcoords="offset points",
                        fontsize=6.5, color="#10264d", zorder=5)

    ou, ov = _obrys_startu(siatka["start"])
    ax.plot(ou, ov, "-", color="tab:green", lw=1.6, zorder=5)
    ax.plot(-siatka["start"][1], siatka["start"][0], "^", color="tab:green", ms=6, zorder=5)

    legenda = [
        Line2D([], [], color="#3b7dd8", lw=1, alpha=0.7, label=f"siatka co {opis_kroku((ku, kv))}"),
        Line2D([], [], marker="o", ls="", color="#1f4e9c", label=f"węzeł – tu będzie pomiar ({len(wezly)})"),
        Line2D([], [], marker="x", ls="", color="0.55", mew=1.0,
               label=f"pominięty – robot się nie mieści ({len(pom)})"),
        Line2D([], [], color="tab:green", lw=1.6, label="robot na starcie"),
        Line2D([], [], marker="s", ls="", color=(1.0, 0.88, 0.72), ms=9,
               label="za blisko przeszkody dla środka robota"),
    ]
    ax_opis.axis("off")
    ax_opis.legend(handles=legenda, loc="upper left", fontsize=8, frameon=False)
    opis = [f"węzłów: {len(wezly)}, krok siatki {opis_kroku((ku, kv))}",
            f"obrót siatki względem mapy: {math.degrees(siatka['kat']):+.1f}°",
            f"odstęp robota od przeszkód: {siatka['margines']:.2f} m",
            "numeracja: wężykiem od dołu",
            "węzeł = miejsce środka lidaru"]
    ax_opis.text(0.03, 0.0, "\n".join(opis), transform=ax_opis.transAxes, fontsize=8, va="bottom", ha="left")
    ax.set_xlim(*u_lim)
    ax.set_ylim(*v_lim)
    ax.set_aspect("equal")
    ax.set_xlabel("w prawo [m]")
    ax.set_ylabel("do przodu [m]")
    if tytul is not None:
        ax.set_title(f"Siatka punktów pomiarowych{': ' + tytul if tytul else ''}", fontsize=10)
    fig.savefig(sciezka, dpi=130)
    plt.close(fig)
    return sciezka


def main(argv=None):
    p = argparse.ArgumentParser(description="Siatka punktow pomiarowych dla przejazdu eksploracji")
    p.add_argument("folder", nargs="?", help="folder eksploracji (domyslnie ostatni z dane/)")
    p.add_argument("--krok", type=float, help=f"odstep wezlow w obu osiach [m] (domyslnie {KROK_X} i {KROK_Y})")
    p.add_argument("--krok-x", type=float, help=f"odstep wezlow wzdluz osi x mapy [m] (domyslnie {KROK_X})")
    p.add_argument("--krok-y", type=float, help=f"odstep wezlow wzdluz osi y mapy [m] (domyslnie {KROK_Y})")
    a = p.parse_args(sys.argv[1:] if argv is None else argv)
    if a.folder:
        folder = Path(a.folder)
    else:
        lista = sorted(FOLDER_DANYCH.glob("eksploracja_*"))
        if not lista:
            raise SystemExit(f"Brak eksploracji w {FOLDER_DANYCH}")
        folder = lista[-1]
    dom = (a.krok, a.krok) if a.krok else KROK_SIATKI
    krok = (a.krok_x or dom[0], a.krok_y or dom[1])
    m = wczytaj_mape(folder)
    siatka = zbuduj_siatke(m, krok=krok)
    print(f"Siatka {opis_kroku(siatka['krok'])}, obrot {math.degrees(siatka['kat']):+.1f} st.: "
          f"{len(siatka['wezly'])} wezlow, {len(siatka['pominiete'])} pominietych")
    print("Zapisano:", zapisz(folder, siatka))
    print("Zapisano:", rysuj(m, siatka, Path(folder) / "siatka.png", Path(folder).name))
    return siatka


if __name__ == "__main__":
    main()
