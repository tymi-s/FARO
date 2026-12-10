"""Planowanie ruchu przy eksploracji pomieszczenia (tylko numpy i czysty Python).

Metoda granic (Yamauchi 1997): granica to wolna komorka mapy, ktora sasiaduje z nieznana. Robot jedzie
w miejsce, z ktorego zobaczy granice, skanuje na postoju i planuje od nowa. Drugi rodzaj celu to
przeszkody widziane dotad tylko z daleka albo prawie po stycznej (slam.Mapa.dobre): robot podjezdza
do miejsca, z ktorego zobaczy je z bliska i w miare prostopadle. Gdy celow nie ma (albo zadnego nie da
sie osiagnac), pomieszczenie jest zbadane.

Robot nie obraca sie (kola Mecanum jada w kazda strone), wiec obrys robota w mapie ma zawsze ten sam
ksztalt i przestrzen konfiguracji to po prostu przeszkody "pogrubione" o obrys robota z marginesem:
komorka jest przejezdna, gdy srodek lidaru moze w niej stac bez kolizji. Pole kosztu dojazdu do
granic liczy algorytm Dijkstry (Dijkstra 1959) od miejsc obserwacji granic do robota; robot wybiera
prosty odcinek w jednym z 8 (albo 4) kierunkow, na ktorego koncu koszt jest najmniejszy.

Uklad wspolrzednych jak w slam.py: x do przodu, y w lewo (na starcie), tablice [iy, ix].
"""
import heapq
import math

import numpy as np

from robot import OBRYS
from slam import PROG_WOLNE, PROG_ZAJETE

# ---- obrys robota wzgledem srodka lidaru [m] (x do przodu, y w lewo), wymiary ustawia sie w robot.py ----
X_TYL, X_PRZOD, _, POL_SZER = OBRYS

# ---- planowanie ----
MARGINES = 0.10         # [m] odstep od przeszkod przy planowaniu
MARGINES_TWARDY = 0.02  # [m] przy wyjezdzaniu z ciasnego miejsca robot moze byc blizej
R_OBSERWACJI = 0.60     # [m] robot oglada granice z miejsc odleglych od niej najwyzej o tyle (po wolnym)
MIN_GRANICA = 5         # [komorki] mniejsze granice pomijamy (szum, szczeliny)
ZAMKNIECIE = 2          # [komorki] przerwy w scianach do 2*ZAMKNIECIE komorek uznajemy za sciane
W_ODL = 0.5             # waga odleglosci miejsca obserwacji od granicy w koszcie
W_ROZMIAR = 0.5         # premia za duza granice: W_ROZMIAR * (S_MAX - min(rozmiar, S_MAX))
S_MAX = 2.0             # [m]
HISTEREZA = 0.3         # [m] premia dla granicy wybranej w poprzednim kroku (mniej zmian celu)
MAX_ODCINEK = 0.60      # [m] najdluzszy odcinek jazdy miedzy postojami
MIN_POPRAWA = 0.05      # [m] odcinek musi zmniejszyc koszt co najmniej o tyle
MIN_ODCINEK = 0.15      # [m] krotszych odcinkow nie robimy przy eksploracji (robot jest juz praktycznie na miejscu)
MAX_PROMIEN = 8.0       # [m] granice dalej od startu pomijamy (jedno pomieszczenie)
KOSZT_BLISKO = (1.6, 1.25)  # mnozniki kosztu w 1. i 2. pierscieniu komorek przy zablokowanych
# dogladanie przeszkod widzianych tylko z daleka albo pod ostrym katem (slam.Mapa.dobre)
R_OBEJRZENIA = 2.0      # [m] miejsce obejrzenia jest najwyzej tyle od przeszkody (mniej niz slam.R_DOBRY)
KAT_OBEJRZENIA = 50.0   # [st.] i najwyzej tyle od prostopadlej do powierzchni
MIN_OBEJRZENIE = 3      # [komorki] mniejsze fragmenty pomijamy
W_OBEJRZENIE = 1.0      # [m] dodatkowy koszt: najpierw granice, potem dogladanie

KIERUNKI_8 = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]   # (dx, dy) w komorkach
KIERUNKI_4 = [(1, 0), (0, 1), (-1, 0), (0, -1)]
NAZWY_KIERUNKOW = {(1, 0): "do przodu", (1, 1): "ukosnie w przod i w lewo", (0, 1): "w lewo",
                   (-1, 1): "ukosnie w tyl i w lewo", (-1, 0): "do tylu", (-1, -1): "ukosnie w tyl i w prawo",
                   (0, -1): "w prawo", (1, -1): "ukosnie w przod i w prawo"}


def okno_or(m, os, a, b, poza=True):
    """out[i] = czy m ma True gdziekolwiek w m[i+a .. i+b] wzdluz osi os (poza tablica: wartosc poza)."""
    n = m.shape[os]
    mm = np.moveaxis(m, os, 0)
    lo, hi = max(0, -a), max(0, b)
    p = np.pad(mm, [(lo, hi)] + [(0, 0)] * (m.ndim - 1), constant_values=poza)
    c = np.concatenate([np.zeros((1,) + p.shape[1:], dtype=np.int32), np.cumsum(p, axis=0, dtype=np.int32)])
    i = np.arange(n)
    wynik = (c[i + b + lo + 1] - c[i + a + lo]) > 0
    return np.moveaxis(wynik, 0, os)


def rozszerz(m, x_od, x_do, y_od, y_do, poza=True):
    """Komorka c dostaje True, gdy m ma True w prostokacie c + [x_od..x_do] x [y_od..y_do] (w komorkach)."""
    return okno_or(okno_or(m, 1, x_od, x_do, poza), 0, y_od, y_do, poza)


def okno_obrysu(k, margines, ostroznie=True):
    """Zakres przesuniec (w komorkach) prostokata obrysu robota z marginesem."""
    zaokr = (math.floor, math.ceil) if ostroznie else (round, round)
    return (int(zaokr[0]((X_TYL - margines) / k)), int(zaokr[1]((X_PRZOD + margines) / k)),
            int(zaokr[0]((-POL_SZER - margines) / k)), int(zaokr[1]((POL_SZER + margines) / k)))


def _przesun(m, dy, dx, wypelnienie):
    """out[i, j] = m[i + dy, j + dx] (poza tablica: wypelnienie)."""
    out = np.full_like(m, wypelnienie)
    ny, nx = m.shape
    ys, yd = slice(max(0, dy), ny + min(0, dy)), slice(max(0, -dy), ny + min(0, -dy))
    xs, xd = slice(max(0, dx), nx + min(0, dx)), slice(max(0, -dx), nx + min(0, -dx))
    out[yd, xd] = m[ys, xs]
    return out


def grupy8(maska):
    """Etykiety grup komorek True polaczonych 8-sasiedztwem (-1 poza maska) i liczba komorek w grupach."""
    ny, nx = maska.shape
    etyk = np.full(maska.shape, -1, dtype=np.int32)
    komorki = set(zip(*np.nonzero(maska)))
    rozmiary = []
    for start in sorted(komorki):
        if etyk[start] >= 0:
            continue
        nr = len(rozmiary)
        etyk[start] = nr
        stos, licz = [start], 0
        while stos:
            y, x = stos.pop()
            licz += 1
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    s = (y + dy, x + dx)
                    if s in komorki and etyk[s] < 0:
                        etyk[s] = nr
                        stos.append(s)
        rozmiary.append(licz)
    return etyk, rozmiary


def dijkstra(przejezdne, nx, koszt, ziarna, cel, krok=1.0):
    """Dijkstra od ziaren (koszt, indeks, etykieta) po komorkach przejezdnych (8-sasiedztwo, bez scinania
    rogow); krok = dlugosc boku komorki (koszty ziaren w tych samych jednostkach). Konczy, gdy dojdzie
    do komorki cel (wtedy wszystkie komorki tansze od celu maja wartosc ostateczna).
    Zwraca (odleglosci, etykiety, zamkniete) jako listy po indeksach plaskich."""
    inf = float("inf")
    n = len(przejezdne)
    D = [inf] * n
    E = [-1] * n
    zamk = bytearray(n)
    kopiec = []
    for c, i, e in ziarna:
        if przejezdne[i] and c < D[i]:
            D[i], E[i] = c, e
            kopiec.append((c, i))
    heapq.heapify(kopiec)
    proste = ((1, krok), (-1, krok), (nx, krok), (-nx, krok))
    r2 = math.sqrt(2.0) * krok
    ukosne = ((nx + 1, 1, nx), (nx - 1, -1, nx), (-nx + 1, 1, -nx), (-nx - 1, -1, -nx))
    pop, push = heapq.heappop, heapq.heappush
    while kopiec:
        d, i = pop(kopiec)
        if zamk[i]:
            continue
        zamk[i] = 1
        if i == cel:
            break
        e = E[i]
        for o, w in proste:
            j = i + o
            if przejezdne[j] and not zamk[j]:
                nd = d + w * koszt[j]
                if nd < D[j]:
                    D[j], E[j] = nd, e
                    push(kopiec, (nd, j))
        for o, a, b in ukosne:
            j = i + o
            if przejezdne[j] and przejezdne[i + a] and przejezdne[i + b] and not zamk[j]:
                nd = d + r2 * koszt[j]
                if nd < D[j]:
                    D[j], E[j] = nd, e
                    push(kopiec, (nd, j))
    return D, E, zamk


class Planer:
    """Wybor kolejnego odcinka jazdy. Pamieta granice, ktorych nie dalo sie zobaczyc (czarna lista),
    i granice wybrana w poprzednim kroku (histereza)."""

    def __init__(self, mapa, kierunki=8, max_odcinek=MAX_ODCINEK, margines=MARGINES, max_promien=MAX_PROMIEN,
                 start=(0.0, 0.0)):
        self.mapa = mapa
        self.kierunki = KIERUNKI_8 if kierunki == 8 else KIERUNKI_4
        self.max_odcinek = max_odcinek
        self.margines = margines
        self.max_promien = max_promien
        self.start = start
        self.czarna = np.zeros(mapa.L.shape, dtype=np.int16)    # licznik nieudanych obserwacji granicy
        self.poprzedni = None       # plaskie indeksy (cala mapa) komorek granicy-celu z poprzedniego kroku
        self.ostatni = {}           # dane ostatniego planu (do podgladu i dziennika)

    # ---------------------------------------------------------------------------------------------
    def _wycinek(self, poza, zapas=12):
        m = self.mapa
        ys, xs = np.nonzero(m.obserwowane | m.wirtualne)
        ry, rx = m.komorka(poza[0], poza[1])
        sy, sx = m.komorka(*self.start)
        y0 = max(0, min(int(ys.min()), int(ry), int(sy)) - zapas)
        y1 = min(m.n, max(int(ys.max()), int(ry), int(sy)) + zapas + 1)
        x0 = max(0, min(int(xs.min()), int(rx), int(sx)) - zapas)
        x1 = min(m.n, max(int(xs.max()), int(rx), int(sx)) + zapas + 1)
        return y0, y1, x0, x1

    def przestrzen(self, poza):
        """Maski na wycinku mapy: zajete, wolne, nieznane, przejezdne itd. Zapisuje je w self.ostatni."""
        m, k = self.mapa, self.mapa.k
        y0, y1, x0, x1 = self._wycinek(poza)
        L = m.L[y0:y1, x0:x1]
        obs = m.obserwowane[y0:y1, x0:x1]
        wirt = m.wirtualne[y0:y1, x0:x1]
        zaj = ((L >= PROG_ZAJETE) & obs) | wirt
        wol = (L <= PROG_WOLNE) & obs & ~wirt
        niezn = ~zaj & ~wol
        blisko = rozszerz(zaj, *okno_obrysu(k, self.margines)) | rozszerz(niezn, *okno_obrysu(k, 0.0, False))
        kolizja = rozszerz(zaj, *okno_obrysu(k, MARGINES_TWARDY, False))
        przej = wol & ~blisko
        przej[0, :] = przej[-1, :] = przej[:, 0] = przej[:, -1] = False
        ry, rx = m.komorka(poza[0], poza[1])
        s = {"y0": y0, "x0": x0, "zaj": zaj, "wol": wol, "niezn": niezn, "nieobs": ~obs & ~wirt, "blisko": blisko,
             "kolizja": kolizja, "przej": przej, "robot": (int(ry) - y0, int(rx) - x0)}
        self.ostatni = s
        return s

    def _granice(self, s):
        """Grupy komorek granicy (etykiety, rozmiary) po odrzuceniu malych, dalekich i z czarnej listy.
        Granica sasiaduje z komorka, ktorej lidar jeszcze nie widzial. Komorki widziane, ale niepewne
        (np. przy cienkich nogach) nie tworza granic: inaczej robot krazylby wokol nich."""
        m = self.mapa
        zaj, wol = s["zaj"], s["wol"]
        z = ZAMKNIECIE
        domkniete = ~rozszerz(~rozszerz(zaj, -z, z, -z, z, False), -z, z, -z, z, False)   # domkniecie scian
        otwarte = s["nieobs"] & ~domkniete
        sasiad = np.zeros_like(wol)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            sasiad |= _przesun(otwarte, dy, dx, False)
        gr = wol & sasiad
        ny, nx = gr.shape
        iy, ix = np.mgrid[0:ny, 0:nx]
        sx, sy = self.start
        gx, gy = m.srodek(ix + s["x0"]), m.srodek(iy + s["y0"])
        gr &= (gx - sx) ** 2 + (gy - sy) ** 2 <= self.max_promien ** 2
        gr &= self.czarna[s["y0"]:s["y0"] + ny, s["x0"]:s["x0"] + nx] == 0
        etyk, rozm = grupy8(gr)
        male = [i for i, r in enumerate(rozm) if r < MIN_GRANICA]
        if male:
            etyk[np.isin(etyk, male)] = -1
        return etyk, rozm

    def _do_obejrzenia(self, s):
        """Przeszkody, ktorych lidar nie widzial jeszcze z bliska i w miare prostopadle: etykiety grup,
        rozmiary i geometria grup (srodek, normalna, czy grupa jest wydluzona)."""
        m = self.mapa
        y0, x0 = s["y0"], s["x0"]
        ny, nx = s["zaj"].shape
        cel = s["zaj"] & ~m.wirtualne[y0:y0 + ny, x0:x0 + nx] & ~m.dobre[y0:y0 + ny, x0:x0 + nx]
        iy, ix = np.mgrid[0:ny, 0:nx]
        sx, sy = self.start
        cel &= (m.srodek(ix + x0) - sx) ** 2 + (m.srodek(iy + y0) - sy) ** 2 <= self.max_promien ** 2
        cel &= self.czarna[y0:y0 + ny, x0:x0 + nx] == 0
        etyk, rozm = grupy8(cel)
        geom = []
        for e, r in enumerate(rozm):
            ys, xs = np.nonzero(etyk == e)
            if r < MIN_OBEJRZENIE:
                etyk[ys, xs] = -1
                geom.append(None)
                continue
            cy, cx = ys.mean(), xs.mean()
            cxx, cyy, cxy = ((xs - cx) ** 2).mean(), ((ys - cy) ** 2).mean(), ((xs - cx) * (ys - cy)).mean()
            th = 0.5 * math.atan2(2 * cxy, cxx - cyy)
            wydl = math.hypot((cxx - cyy) / 2, cxy) / max((cxx + cyy) / 2, 1e-9) > 0.6 and r >= 4
            geom.append((cy, cx, -math.sin(th), math.cos(th), wydl))
        return etyk, rozm, geom

    def _ziarna_obejrzenia(self, s, etyk, geom, przesun):
        """Miejsca obejrzenia przeszkod: przejezdne komorki osiagalne po wolnych komorkach, najwyzej
        R_OBEJRZENIA od srodka grupy i (dla scian) najwyzej KAT_OBEJRZENIA od jej normalnej."""
        k = self.mapa.k
        wol, przej = s["wol"], s["przej"]
        lab = np.full(etyk.shape, -1, dtype=np.int32)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            sl = _przesun(etyk, dy, dx, -1)
            t = (lab < 0) & wol & (sl >= 0)
            lab[t] = sl[t]
        for _ in range(int(round(R_OBEJRZENIA / k))):
            nowe = (lab < 0) & wol
            if not nowe.any():
                break
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                sl = _przesun(lab, dy, dx, -1)
                t = nowe & (sl >= 0)
                lab[t] = sl[t]
                nowe &= ~t
        ys, xs = np.nonzero(przej & (lab >= 0))
        if len(ys) == 0:
            return []
        e = lab[ys, xs]
        g = np.array([gg[:4] + (1.0 if gg[4] else 0.0,) if gg else (0, 0, 0, 0, 0) for gg in geom], dtype=float)
        vy, vx = (ys - g[e, 0]) * k, (xs - g[e, 1]) * k
        d = np.hypot(vx, vy)
        cos_n = np.abs(vx * g[e, 3] + vy * g[e, 2]) / np.maximum(d, 1e-9)
        ok = (d <= R_OBEJRZENIA) & ((g[e, 4] == 0) | (cos_n >= math.cos(math.radians(KAT_OBEJRZENIA))))
        nx = etyk.shape[1]
        return [(W_OBEJRZENIE, int(i), int(et) + przesun) for i, et in zip((ys * nx + xs)[ok], e[ok])]

    def _ziarna(self, s, etyk, rozm):
        """Miejsca obserwacji granic: przejezdne komorki osiagalne od granicy po wolnych komorkach
        w najwyzej R_OBSERWACJI. Zwraca liste (koszt, indeks plaski, etykieta granicy)."""
        k = self.mapa.k
        wol, przej = s["wol"], s["przej"]
        lab = etyk.copy()
        odl = np.where(lab >= 0, 0, -1).astype(np.int32)
        for krok in range(1, int(round(R_OBSERWACJI / k)) + 1):
            nowe = (lab < 0) & wol
            if not nowe.any():
                break
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                sl = _przesun(lab, dy, dx, -1)
                t = nowe & (sl >= 0)
                lab[t] = sl[t]
                odl[t] = krok
                nowe &= ~t
        premia = np.zeros(len(rozm))
        if self.poprzedni is not None and len(self.poprzedni):
            ny, nx = etyk.shape
            py, px = np.divmod(self.poprzedni, self.mapa.n)
            py, px = py - s["y0"], px - s["x0"]
            ok = (py >= 0) & (py < ny) & (px >= 0) & (px < nx)
            stare = np.zeros(etyk.shape, dtype=bool)
            stare[py[ok], px[ok]] = True
            stare = rozszerz(stare, -2, 2, -2, 2, False)
            for e in np.unique(etyk[stare & (etyk >= 0)]):
                premia[e] = HISTEREZA
        z = przej & (lab >= 0)
        ys, xs = np.nonzero(z)
        e = lab[ys, xs]
        rozm_m = np.array(rozm, dtype=float)[e] * k
        koszt = W_ODL * odl[ys, xs] * k + W_ROZMIAR * (S_MAX - np.minimum(rozm_m, S_MAX)) - premia[e]
        koszt = np.maximum(koszt, 0.0)
        nx = etyk.shape[1]
        return list(zip(koszt.tolist(), (ys * nx + xs).tolist(), e.tolist()))

    def _koszt_komorek(self, s):
        """Mnoznik kosztu przejazdu przez komorke: wiekszy tuz przy przeszkodach (tor dalej od nich)."""
        bl = s["blisko"]
        p1 = rozszerz(bl, -1, 1, -1, 1, False)
        p2 = rozszerz(bl, -2, 2, -2, 2, False)
        koszt = np.ones(bl.shape)
        koszt[p2] = KOSZT_BLISKO[1]
        koszt[p1] = KOSZT_BLISKO[0]
        return koszt

    def _odcinek(self, s, D, zamk, r, min_dl=0.0):
        """Najlepszy prosty odcinek z komorki robota: (koszt na koncu, (dx, dy), liczba komorek).
        Koniec odcinka musi miec przejezdnych sasiadow (zapas na niedokladnosc jazdy); odcinki krotsze
        niz min_dl pomijamy."""
        przej = s["przej"]
        ny, nx = przej.shape
        wnetrze = przej & _przesun(przej, 1, 0, False) & _przesun(przej, -1, 0, False) \
            & _przesun(przej, 0, 1, False) & _przesun(przej, 0, -1, False)
        ry, rx = r
        najl = None
        for dx, dy in self.kierunki:
            krok_m = self.mapa.k * math.hypot(dx, dy)
            kmax = int(self.max_odcinek / krok_m + 1e-9)
            for krok in range(1, kmax + 1):
                y, x = ry + krok * dy, rx + krok * dx
                if not (0 <= y < ny and 0 <= x < nx) or not przej[y, x]:
                    break
                if dx and dy and not (przej[y - dy, x] and przej[y, x - dx]):
                    break
                i = y * nx + x
                if krok * krok_m + 1e-9 < min_dl or not wnetrze[y, x]:
                    continue
                if zamk[i] and (najl is None or D[i] < najl[0] - 1e-9):
                    najl = (D[i], (dx, dy), krok)
        return najl

    def _ucieczka(self, s, r):
        """Robot stoi za blisko przeszkody albo nieznanego: krotki odcinek do najblizszej przejezdnej
        komorki, jadac tylko przez komorki bez kolizji. Zwraca ((dx, dy), liczba komorek) albo None."""
        przej, kol, zaj = s["przej"], s["kolizja"], s["zaj"]
        ny, nx = przej.shape
        ry, rx = r
        najl = None
        for dx, dy in self.kierunki:
            for krok in range(1, int(1.0 / (self.mapa.k * math.hypot(dx, dy))) + 1):
                y, x = ry + krok * dy, rx + krok * dx
                if not (0 <= y < ny and 0 <= x < nx) or zaj[y, x] or (kol[y, x] and not kol[ry, rx]):
                    break
                if przej[y, x]:
                    dlug = min(krok + 1, int(1.0 / (self.mapa.k * math.hypot(dx, dy))))
                    yy, xx = ry + dlug * dy, rx + dlug * dx
                    if not (0 <= yy < ny and 0 <= xx < nx and przej[yy, xx]):
                        dlug = krok
                    if najl is None or krok * math.hypot(dx, dy) < najl[2]:
                        najl = ((dx, dy), dlug, krok * math.hypot(dx, dy))
                    break
        return None if najl is None else najl[:2]

    def _ruch(self, kier, krok, powod, **dodatki):
        dx, dy = kier
        dl = krok * self.mapa.k * math.hypot(dx, dy)
        d = {"typ": "ruch", "kierunek": math.atan2(dy, dx), "dlugosc": dl, "kier": kier, "komorek": krok,
             "opis": f"{NAZWY_KIERUNKOW[kier]} {dl:.2f} m", "powod": powod}
        d.update(dodatki)
        return d

    # ---------------------------------------------------------------------------------------------
    def plan(self, poza, tryb="granice"):
        """Kolejny ruch: slownik {typ: 'ruch', kierunek [rad, uklad mapy], dlugosc [m], ...}
        albo {typ: 'koniec', powod}. tryb: 'granice' (eksploracja) albo 'start' (powrot na start)."""
        s = self.przestrzen(poza)
        przej = s["przej"]
        ny, nx = przej.shape
        r = s["robot"]
        if not (0 < r[0] < ny - 1 and 0 < r[1] < nx - 1):
            return {"typ": "koniec", "powod": "robot poza mapa"}
        if not przej[r]:
            u = self._ucieczka(s, r)
            if u is None:
                return {"typ": "koniec", "powod": "robot zablokowany (brak bezpiecznego odcinka)"}
            return self._ruch(*u, "odjazd od przeszkody")
        koszt = self._koszt_komorek(s).ravel().tolist()
        przej_b = bytearray(przej.ravel().tobytes())
        ri = r[0] * nx + r[1]
        for _ in range(30):                 # kolejne proby po dopisaniu granic do czarnej listy
            if tryb == "granice":
                etyk, rozm = self._granice(s)
                etyk_o, rozm_o, geom = self._do_obejrzenia(s)
                G = len(rozm)
                cele = etyk.copy()
                cele[etyk_o >= 0] = etyk_o[etyk_o >= 0] + G
                s["cele"], s["rozmiary"], s["G"] = cele, rozm + rozm_o, G
                s["liczba_granic"] = len(np.unique(etyk[etyk >= 0]))
                s["liczba_obejrzen"] = len(np.unique(etyk_o[etyk_o >= 0]))
                ziarna = self._ziarna(s, etyk, rozm) + self._ziarna_obejrzenia(s, etyk_o, geom, G)
                if not ziarna:
                    if s["liczba_granic"] + s["liczba_obejrzen"] == 0:
                        return {"typ": "koniec", "powod": "mapa kompletna: brak granic i przeszkod do obejrzenia"}
                    return {"typ": "koniec", "powod": "mapa kompletna: pozostale fragmenty "
                            f"({s['liczba_granic']} granic, {s['liczba_obejrzen']} przeszkod) nie do obejrzenia "
                            "z miejsc, gdzie robot sie miesci"}
            else:
                sy, sx = self.mapa.komorka(*self.start)
                sy, sx = int(sy) - s["y0"], int(sx) - s["x0"]
                if math.hypot(poza[0] - self.start[0], poza[1] - self.start[1]) < 0.12:
                    return {"typ": "koniec", "powod": "robot na starcie"}
                ziarna = [(0.0, sy * nx + sx, 0)] if przej[sy, sx] else []
                if not ziarna:                              # start zablokowany: najblizsza przejezdna komorka
                    ys, xs = np.nonzero(przej)
                    j = int(np.argmin((ys - sy) ** 2 + (xs - sx) ** 2))
                    ziarna = [(0.0, int(ys[j]) * nx + int(xs[j]), 0)]
            D, E, zamk = dijkstra(przej_b, nx, koszt, ziarna, ri, self.mapa.k)
            s["D"], s["E"], s["zamk"] = D, E, zamk
            if not zamk[ri]:
                if tryb == "granice":
                    return {"typ": "koniec", "powod": "do pozostalych celow nie da sie dojechac"}
                return {"typ": "koniec", "powod": "nie da sie dojechac do startu"}
            najl = self._odcinek(s, D, zamk, r, MIN_ODCINEK if tryb == "granice" else 0.0)
            if najl is not None and najl[0] <= D[ri] - MIN_POPRAWA:
                kier, krok = najl[1], najl[2]
                if tryb == "granice":
                    e = E[ri]
                    cel = np.flatnonzero(s["cele"].ravel() == e)
                    cy, cx = np.divmod(cel, nx)
                    self.poprzedni = (cy + s["y0"]) * self.mapa.n + (cx + s["x0"])
                    return self._ruch(kier, krok, "do granicy" if e < s["G"] else "obejrzenie przeszkody",
                                      koszt=D[ri], cel=int(e), rozmiar_celu=s["rozmiary"][e] * self.mapa.k)
                return self._ruch(kier, krok, "powrot na start", koszt=D[ri])
            if tryb == "start":
                return {"typ": "koniec", "powod": "robot na starcie"}
            # robot jest w miejscu obserwacji granicy, a granica zostala: nie da sie jej zobaczyc
            self._na_czarna_liste(s, E[ri], poza)
        return {"typ": "koniec", "powod": "zbyt wiele granic, ktorych nie da sie zobaczyc"}

    def porzuc_cel(self):
        """Granica-cel z poprzedniego kroku trafia na czarna liste (np. robot krazy w miejscu)."""
        if self.poprzedni is not None and len(self.poprzedni):
            py, px = np.divmod(self.poprzedni, self.mapa.n)
            self.czarna[py, px] += 1
        self.poprzedni = None

    def _na_czarna_liste(self, s, e, poza):
        promien = (R_OBSERWACJI if e < s["G"] else R_OBEJRZENIA) + 0.4
        ys, xs = np.nonzero(s["cele"] == e)
        gx, gy = self.mapa.srodek(xs + s["x0"]), self.mapa.srodek(ys + s["y0"])
        blisko = (gx - poza[0]) ** 2 + (gy - poza[1]) ** 2 <= promien ** 2
        if not blisko.any():
            blisko[:] = True
        self.czarna[ys[blisko] + s["y0"], xs[blisko] + s["x0"]] += 1
        self.poprzedni = None


def ascii_mapa(planer, poza, promien=2.5, krok=0.10, ruch=None):
    """Mapa wokol robota w znakach (gora = przod robota na starcie, prawo = prawa strona): '#' przeszkoda,
    '.' wolne, ' ' nieznane, '+' granica, '?' przeszkoda do obejrzenia, 'R' robot, 'S' start, '*' koniec odcinka."""
    m = planer.mapa
    s = planer.ostatni
    zn = int(round(krok / m.k))
    wiersze = []
    gr = s.get("cele")
    cel = None
    if ruch is not None and ruch.get("typ") == "ruch":
        cel = (poza[0] + ruch["dlugosc"] * math.cos(ruch["kierunek"]),
               poza[1] + ruch["dlugosc"] * math.sin(ruch["kierunek"]))
    for xw in np.arange(poza[0] + promien, poza[0] - promien - 1e-9, -krok):
        w = []
        for yw in np.arange(poza[1] + promien, poza[1] - promien - 1e-9, -krok):
            iy, ix = m.komorka(xw, yw)
            iy, ix = int(iy), int(ix)
            znak = " "
            if 0 <= iy < m.n and 0 <= ix < m.n:
                blok_y, blok_x = slice(iy - zn // 2, iy + (zn + 1) // 2), slice(ix - zn // 2, ix + (zn + 1) // 2)
                L = m.L[blok_y, blok_x]
                obs = m.obserwowane[blok_y, blok_x]
                if m.wirtualne[blok_y, blok_x].any() or ((L >= PROG_ZAJETE) & obs).any():
                    znak = "#"
                elif ((L <= PROG_WOLNE) & obs).any():
                    znak = "."
                if gr is not None:
                    gy, gx = iy - s["y0"], ix - s["x0"]
                    if 0 <= gy < gr.shape[0] and 0 <= gx < gr.shape[1] and gr[gy, gx] >= 0:
                        znak = "+" if gr[gy, gx] < s["G"] else "?"
            w.append(znak)
        wiersze.append(w)

    def wstaw(x, y, znak):
        i = int(round((poza[0] + promien - x) / krok))
        j = int(round((poza[1] + promien - y) / krok))
        if 0 <= i < len(wiersze) and 0 <= j < len(wiersze[0]):
            wiersze[i][j] = znak

    wstaw(planer.start[0], planer.start[1], "S")
    if cel is not None:
        wstaw(*cel, "*")
    wstaw(poza[0], poza[1], "R")
    linie = ["".join(w).rstrip() for w in wiersze]
    while linie and not linie[0]:
        linie.pop(0)
    while linie and not linie[-1]:
        linie.pop()
    return "\n".join(linie)
