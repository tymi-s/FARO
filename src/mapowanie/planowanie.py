"""Planowanie ruchu przy eksploracji pomieszczenia (tylko numpy i czysty Python).

Metoda granic (Yamauchi 1997): granica to wolna komorka mapy, ktora sasiaduje z nieznana. Robot jedzie
w miejsce, z ktorego zobaczy nieznane za granica, skanuje na postoju i planuje od nowa. Miejsce obserwacji
musi miec widok: prosty promien przez wolne komorki do nieznanej komorki, wchodzacy w nia od strony
wolnego miejsca (_widok). Sama bliskosc nie wystarcza: granica bywa krawedzia cienia za rogiem, a promien
slizgajacy sie wzdluz cienia niczego nowego nie pokaze. Drugi rodzaj celu to przeszkody widziane dotad
tylko z daleka albo prawie po stycznej (slam.Mapa.dobre): robot podjezdza do miejsca, z ktorego zobaczy je
z bliska i w miare prostopadle. Gdy celow nie ma (albo zadnego nie da sie osiagnac), pomieszczenie jest
zbadane.

Domykanie pokrycia (tryb 'domykanie', po eksploracji): dokladnosc jest wazniejsza niz krotka trasa, wiec
robot dojezdza do kazdego miejsca, w ktorym sie miesci, a nie byl blizej niz PROMIEN_ODWIEDZIN, i oglada
z bliska (najwyzej R_DOKLADNIE) miejsca niepewne: nieznane za granicami (takze odrzuconymi w eksploracji)
i komorki widziane, ale niepewne, z dala od przeszkod. Kazde miejsce niepewne robot oglada najwyzej
MAX_PROB razy z najblizszego miejsca z widokiem; jesli nadal jest niepewne (szyba, lustro), zostaje
zapisane w dzienniku z powodem.

Robot nie obraca sie (kola Mecanum jada w kazda strone), wiec obrys robota w mapie ma zawsze ten sam
ksztalt i przestrzen konfiguracji to po prostu przeszkody "pogrubione" o obrys robota z marginesem:
komorka jest przejezdna, gdy srodek lidaru moze w niej stac bez kolizji. Pole kosztu dojazdu do
granic liczy algorytm Dijkstry (Dijkstra 1959) od miejsc obserwacji granic do robota; robot wybiera
prosty odcinek w jednym z 8 (albo 4) kierunkow, na ktorego koncu koszt jest najmniejszy.

Dojazd do jednego miejsca (tryb 'start': powrot na start, tryb 'punkt': wezel siatki pomiarowej Wi-Fi,
pomiar_wifi.py): koszt dojazdu liczy Dijkstra od komorki celu. Blisko celu (R_DOCIAGNIECIA), gdy prosty
odcinek do niego biegnie tylko przez komorki przejezdne, robot jedzie prosto w sam punkt, w dowolnym
kierunku, wiec staje w nim z dokladnoscia lokalizacji, a nie srodka komorki.

Uklad wspolrzednych jak w slam.py: x do przodu, y w lewo (na starcie), tablice [iy, ix].
"""
import heapq
import math

import numpy as np

from robot import OBRYS_BEZPIECZNY
from slam import PROG_WOLNE, PROG_ZAJETE

# ---- obrys bezpieczny robota wzgledem srodka lidaru [m] (x do przodu, y w lewo), ustawia sie go w robot.py ----
X_TYL, X_PRZOD, _, POL_SZER = OBRYS_BEZPIECZNY

# ---- planowanie ----
MARGINES = 0.08         # [m] odstep obrysu bezpiecznego (+-16 cm od lidaru) od przeszkod przy planowaniu
MARGINES_TWARDY = 0.02  # [m] przy wyjezdzaniu z ciasnego miejsca robot moze byc blizej
KOSZT_CIASNO = 4.0      # mnoznik kosztu komorek ciasnych (tylko margines twardy) przy wyjezdzaniu
R_OBSERWACJI = 1.00     # [m] robot oglada nieznane za granica z miejsc z widokiem odleglych najwyzej o tyle
KAT_WGLADU = 60.0       # [st.] promien widoku wchodzi w nieznane najwyzej tyle od kierunku "w nieznane"
PROMIENI_WGLADU = 17    # tyle promieni w wachlarzu +-KAT_WGLADU z kazdej nieznanej komorki za granica
KROK_PROMIENIA = 0.5    # [komorki] krok probkowania promienia
MAX_CELOW_WIDOKU = 160  # tyle najwyzej nieznanych komorek za granicami sprawdzamy (rownomiernie wybrane)
MIN_GRANICA = 5         # [komorki] mniejsze granice pomijamy (szum, szczeliny)
ZAMKNIECIE = 2          # [komorki] przerwy w scianach do 2*ZAMKNIECIE komorek uznajemy za sciane
W_ODL = 0.5             # waga odleglosci miejsca obserwacji od granicy w koszcie
W_ROZMIAR = 0.5         # premia za duza granice: W_ROZMIAR * (S_MAX - min(rozmiar, S_MAX))
S_MAX = 2.0             # [m]
HISTEREZA = 0.3         # [m] premia dla granicy wybranej w poprzednim kroku (mniej zmian celu)
MAX_ODCINEK = 0.60      # [m] najdluzszy odcinek jazdy miedzy postojami
MIN_POPRAWA = 0.05      # [m] odcinek musi zmniejszyc koszt co najmniej o tyle
MIN_ODCINEK = 0.15      # [m] krotszych odcinkow nie robimy przy eksploracji (robot jest juz praktycznie na miejscu)
MAX_PROMIEN = 8.0       # [m] cele dalej od startu pomijamy (jedno pomieszczenie); dotyczy granic, przeszkod
                        # do obejrzenia i plam domykania. Najwiecej: polowa mapy - ZASIEG_MAPY - ZAPAS_BRZEGU
ZAPAS_BRZEGU = 1.0      # [m]
KOSZT_BLISKO = (1.6, 1.25)  # mnozniki kosztu w 1. i 2. pierscieniu komorek przy zablokowanych
# dogladanie przeszkod widzianych tylko z daleka albo pod ostrym katem (slam.Mapa.dobre)
R_OBEJRZENIA = 2.0      # [m] miejsce obejrzenia jest najwyzej tyle od przeszkody (mniej niz slam.R_DOBRY)
KAT_OBEJRZENIA = 50.0   # [st.] i najwyzej tyle od prostopadlej do powierzchni
MIN_OBEJRZENIE = 3      # [komorki] mniejsze fragmenty pomijamy
W_OBEJRZENIE = 1.0      # [m] dodatkowy koszt: najpierw granice, potem dogladanie
MAX_ODRZUCEN = 40       # tyle celow najwyzej odrzucamy w jednym planowaniu
# ---- domykanie pokrycia (po eksploracji) ----
PROMIEN_ODWIEDZIN = 0.50  # [m] miejsce jest odwiedzone, gdy tor robota przeszedl nie dalej niz tyle
MIN_PLAMA = 0.25          # [m2] mniejszych nieodwiedzonych plam nie objezdzamy (szczeliny przy scianach)
R_DOKLADNIE = 1.00        # [m] miejsce niepewne robot oglada z miejsca z widokiem najwyzej tak daleko...
W_DOKLADNIE = 2.0         # ...i podjezdza jak najblizej (koszt W_DOKLADNIE * odleglosc)
MAX_PROB = 1              # tyle razy robot oglada miejsce niepewne z najlepszego miejsca, potem je odpuszcza
# ---- dojazd do jednego miejsca (powrot na start, wezel siatki pomiarowej) ----
TOLERANCJA_STARTU = 0.12  # [m] robot jest na starcie, gdy stoi blizej niz tyle
TOLERANCJA_PUNKTU = 0.05  # [m] robot jest w punkcie (wezle siatki), gdy stoi blizej niz tyle
R_DOCIAGNIECIA = 0.30     # [m] blizej punktu robot jedzie prosto w punkt, jesli droga jest przejezdna
OPIS_TYPU = {"granica": "do granicy", "przeszkoda": "obejrzenie przeszkody", "plama": "nieodwiedzone miejsce",
             "niepewne": "miejsce niepewne z bliska", "przeszkoda_d": "przeszkoda z bliska"}
POWOD_SPRAWDZENIA = {
    "plama": "nie da sie wjechac dalej prostym odcinkiem",
    "niepewne": "obejrzane z najblizszego miejsca z widokiem i nadal niepewne (np. szyba, lustro, ciemna powierzchnia)",
    "przeszkoda_d": "obejrzana z najlepszego miejsca i nadal widziana tylko z daleka albo pod katem",
}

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


def _kompaktuj(etyk, rozm, *dodatkowe):
    """Etykiety obecne w etyk (>= 0) przenumerowane na 0..n-1; rozmiary (i inne listy po etykietach) po kolei."""
    obecne = np.unique(etyk[etyk >= 0])
    nowe = np.full(len(rozm) + 1, -1, dtype=np.int32)       # ostatni element: etykieta -1 zostaje -1
    nowe[obecne] = np.arange(len(obecne), dtype=np.int32)
    return (nowe[etyk], [rozm[i] for i in obecne]) + tuple([d[i] for i in obecne] for d in dodatkowe)


def zalej(maska, start):
    """Komorki maski polaczone ze startem (komorka (iy, ix) albo maska komorek) 4-sasiedztwem. Dla
    przejezdnych komorek to te same polaczenia, co w dijkstra (po skosie tylko, gdy obie komorki obok
    sa przejezdne)."""
    if isinstance(start, np.ndarray):
        z = start & maska
    else:
        z = np.zeros_like(maska)
        if maska[start]:
            z[start] = True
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


def tarcza(maska, r):
    """Maska powiekszona o kolo o promieniu r komorek (kazdy wiersz kola to jedno okno_or wzdluz x)."""
    wynik = np.zeros_like(maska)
    for dy in range(-r, r + 1):
        w = int(math.floor(math.sqrt(r * r - dy * dy) + 1e-9))
        wynik |= _przesun(okno_or(maska, 1, -w, w, False), dy, 0, False)
    return wynik


def maska_toru(mapa, y0, x0, ksztalt, postoje, promien):
    """Komorki wycinka mapy (poczatek y0, x0, rozmiar ksztalt) nie dalej niz promien [m] od toru robota,
    czyli od odcinkow prostych miedzy kolejnymi postojami (x, y) [m, uklad mapy]."""
    ny, nx = ksztalt
    tor = np.zeros((ny, nx), dtype=bool)
    punkty = [np.asarray(postoje[:1], dtype=float).reshape(-1, 2)]
    for (xa, ya), (xb, yb) in zip(postoje[:-1], postoje[1:]):
        n = int(math.ceil(math.hypot(xb - xa, yb - ya) / (mapa.k / 2))) + 1
        f = np.linspace(0.0, 1.0, n)
        punkty.append(np.column_stack([xa + f * (xb - xa), ya + f * (yb - ya)]))
    p = np.vstack(punkty)
    iy, ix = mapa.komorka(p[:, 0], p[:, 1])
    iy, ix = iy - y0, ix - x0
    w = (iy >= 0) & (iy < ny) & (ix >= 0) & (ix < nx)
    tor[iy[w], ix[w]] = True
    return tarcza(tor, int(round(promien / mapa.k)))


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
    granice wybrana w poprzednim kroku (histereza), tor robota (do domykania pokrycia) i dziennik
    odrzuconych celow z powodami."""

    def __init__(self, mapa, kierunki=8, max_odcinek=MAX_ODCINEK, margines=MARGINES, max_promien=MAX_PROMIEN,
                 start=(0.0, 0.0)):
        self.mapa = mapa
        self.kierunki = KIERUNKI_8 if kierunki == 8 else KIERUNKI_4
        self.max_odcinek = max_odcinek
        self.margines = margines
        # robot przy granicy promienia widzi jeszcze ZASIEG_MAPY dalej: to musi sie zmiescic w mapie
        granica = -mapa.p0 - mapa.zasieg - ZAPAS_BRZEGU
        if max_promien > granica:
            print(f"max_promien {max_promien:.1f} m nie miesci sie w mapie (+-{-mapa.p0:.0f} m, "
                  f"zasieg {mapa.zasieg:.1f} m) - uzywam {granica:.1f} m.")
            max_promien = granica
        self.max_promien = max_promien
        self.start = start
        self.czarna = np.zeros(mapa.L.shape, dtype=np.int16)    # licznik nieudanych obserwacji granicy
        self.proby = np.zeros(mapa.L.shape, dtype=np.int16)     # domykanie: ile razy cel sprawdzono bez skutku
        self.poprzedni = None       # plaskie indeksy (cala mapa) komorek granicy-celu z poprzedniego kroku
        self.cel_opis = None        # opis celu z poprzedniego kroku (do dziennika)
        self.ostatni = {}           # dane ostatniego planu (do podgladu i dziennika)
        self.trasa = []             # postoje robota (x, y) [m] w kolejnosci (domykanie pokrycia)
        self.dziennik = []          # odrzucone cele: faza, typ, polozenie, rozmiar, powod
        self.pozostale = []         # cele domykania, ktorych nie dalo sie obejrzec (na koniec)
        self.nr_planu = 0
        self.tryb = None
        self._poza = None
        self.wyjezdza = False       # ostatni ruch byl wyjazdem z ciasnego miejsca (kontynuuj go)
        self.zakazane = set()       # kierunki odjazdu, ktore zabezpieczenie odrzucilo przy tym postoju
        self._zakaz_poza = None     # polozenie, dla ktorego zapisano zakazane kierunki
        self.cel_punktu = None      # tryb 'punkt': (x, y) [m] miejsca, do ktorego robot ma dojechac
        self.tolerancja_punktu = TOLERANCJA_PUNKTU

    def odwiedz(self, poza):
        """Robot stanal w poza = (x, y, ...): postoj trafia do toru (odcinki miedzy postojami = przejechane)."""
        self.trasa.append((float(poza[0]), float(poza[1])))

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

    def _granice(self, s, domykanie=False):
        """Grupy komorek granicy (etykiety, rozmiary) po odrzuceniu malych, dalekich i z czarnej listy.
        Granica sasiaduje z komorka, ktorej lidar jeszcze nie widzial. Komorki widziane, ale niepewne
        (np. przy cienkich nogach) nie tworza granic: inaczej robot krazylby wokol nich. Przy domykaniu
        pokrycia granice tworza tez niepewne komorki z dala od przeszkod (cos widziane raz, np. przy
        przejsciu czlowieka), a zamiast czarnej listy liczy sie licznik prob domykania.
        Komorki, w ktore patrzy robot (nieznane za granica), trafiaja do s["otwarte"]."""
        m = self.mapa
        zaj, wol = s["zaj"], s["wol"]
        z = ZAMKNIECIE
        domkniete = ~rozszerz(~rozszerz(zaj, -z, z, -z, z, False), -z, z, -z, z, False)   # domkniecie scian
        otwarte = s["nieobs"] & ~domkniete
        if domykanie:
            otwarte |= s["niezn"] & ~s["nieobs"] & ~rozszerz(zaj, -1, 1, -1, 1, False)
        s["otwarte"] = otwarte
        sasiad = np.zeros_like(wol)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            sasiad |= _przesun(otwarte, dy, dx, False)
        gr = wol & sasiad
        ny, nx = gr.shape
        iy, ix = np.mgrid[0:ny, 0:nx]
        sx, sy = self.start
        gx, gy = m.srodek(ix + s["x0"]), m.srodek(iy + s["y0"])
        gr &= (gx - sx) ** 2 + (gy - sy) ** 2 <= self.max_promien ** 2
        if domykanie:
            gr &= self.proby[s["y0"]:s["y0"] + ny, s["x0"]:s["x0"] + nx] < MAX_PROB
        else:
            gr &= self.czarna[s["y0"]:s["y0"] + ny, s["x0"]:s["x0"] + nx] == 0
        etyk, rozm = grupy8(gr)
        male = [i for i, r in enumerate(rozm) if r < MIN_GRANICA]
        if male:
            etyk[np.isin(etyk, male)] = -1
        return etyk, rozm

    def _do_obejrzenia(self, s, domykanie=False):
        """Przeszkody, ktorych lidar nie widzial jeszcze z bliska i w miare prostopadle: etykiety grup,
        rozmiary i geometria grup (srodek, normalna, czy grupa jest wydluzona)."""
        m = self.mapa
        y0, x0 = s["y0"], s["x0"]
        ny, nx = s["zaj"].shape
        cel = s["zaj"] & ~m.wirtualne[y0:y0 + ny, x0:x0 + nx] & ~m.dobre[y0:y0 + ny, x0:x0 + nx]
        iy, ix = np.mgrid[0:ny, 0:nx]
        sx, sy = self.start
        cel &= (m.srodek(ix + x0) - sx) ** 2 + (m.srodek(iy + y0) - sy) ** 2 <= self.max_promien ** 2
        cel &= self.czarna[y0:y0 + ny, x0:x0 + nx] == 0    # w domykaniu tez: eksploracja juz je ogladala
        if domykanie:
            cel &= self.proby[y0:y0 + ny, x0:x0 + nx] < MAX_PROB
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

    def _za_granica(self, s, etyk):
        """Nieznane komorki tuz za granicami (4-sasiedztwo z komorka granicy): (iy, ix, etykieta granicy,
        kierunek "w nieznane" jako wektor (wy, wx) od sasiednich wolnych komorek)."""
        wol, otwarte = s["wol"], s["otwarte"]
        ny, nx = wol.shape
        lab = np.full(etyk.shape, -1, dtype=np.int32)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            sl = _przesun(etyk, dy, dx, -1)
            t = otwarte & (lab < 0) & (sl >= 0)
            lab[t] = sl[t]
        ty, tx = np.nonzero(lab >= 0)
        wy, wx = np.zeros(len(ty)), np.zeros(len(ty))
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            sy, sx = ty + dy, tx + dx
            ok = (sy >= 0) & (sy < ny) & (sx >= 0) & (sx < nx)
            w = np.zeros(len(ty), dtype=bool)
            w[ok] = wol[sy[ok], sx[ok]]
            d = math.hypot(dy, dx)
            wy -= w * dy / d                    # od wolnego sasiada (ty+dy, tx+dx) do komorki
            wx -= w * dx / d
        return ty, tx, lab[ty, tx], wy, wx

    def _zasloniete(self, s, iy, ix, ty, tx):
        """Probki promieni (iy, ix: tablice [..., krok]) wychodzacych z komorek (ty, tx): czy promien do tej
        probki jest juz zasloniety. Zaslania kazda komorka niewolna (przeszkoda, nieznana, niepewna) poza
        komorka poczatkowa i przejscie po skosie miedzy dwiema niewolnymi komorkami stykajacymi sie rogami."""
        wol = s["wol"]
        ny, nx = wol.shape
        wewn = (iy >= 0) & (iy < ny) & (ix >= 0) & (ix < nx)
        iy, ix = np.clip(iy, 0, ny - 1), np.clip(ix, 0, nx - 1)
        ksz = (-1,) + (1,) * (iy.ndim - 1)
        wlasna = (iy == ty.reshape(ksz)) & (ix == tx.reshape(ksz))
        zasl = ~(wol[iy, ix] & wewn) & ~wlasna
        skos = (iy[..., 1:] != iy[..., :-1]) & (ix[..., 1:] != ix[..., :-1])
        zasl[..., 1:] |= skos & ~wol[iy[..., :-1], ix[..., 1:]] & ~wol[iy[..., 1:], ix[..., :-1]]
        return np.logical_or.accumulate(zasl, axis=-1) | ~wewn, wlasna, iy, ix

    def _widok(self, s, etyk, zasieg, komp=None):
        """Miejsca obserwacji granic: przejezdne komorki (i z maski komp, jesli podana), z ktorych prosty
        promien przez wolne komorki, najwyzej `zasieg` [m], dochodzi do nieznanej komorki za granica i wchodzi
        w nia najwyzej KAT_WGLADU od kierunku "w nieznane". Promien slizgajacy sie wzdluz krawedzi cienia
        za rogiem tego warunku nie spelnia, wiec stanie obok takiej granicy nie liczy sie jako jej obejrzenie.
        Zwraca (indeksy plaskie, etykiety, odleglosci [m]): dla kazdej pary komorka-granica najmniejsza odleglosc."""
        k = self.mapa.k
        przej = s["przej"]
        ny, nx = przej.shape
        ty, tx, te, wy, wx = self._za_granica(s, etyk)
        pusto = (np.zeros(0, dtype=np.int64), np.zeros(0, dtype=np.int64), np.zeros(0))
        if len(ty) == 0:
            return pusto
        if len(ty) > MAX_CELOW_WIDOKU:
            wyb = np.unique(np.linspace(0, len(ty) - 1, MAX_CELOW_WIDOKU).round().astype(int))
            ty, tx, te, wy, wx = ty[wyb], tx[wyb], te[wyb], wy[wyb], wx[wyb]
        kat0 = np.arctan2(-wy, -wx)             # promien wychodzi z nieznanej komorki na strone wolna
        kat = kat0[:, None] + np.radians(np.linspace(-KAT_WGLADU, KAT_WGLADU, PROMIENI_WGLADU))[None, :]
        f = (np.arange(1, int(zasieg / k / KROK_PROMIENIA) + 1) * KROK_PROMIENIA).astype(np.float32)
        iy = np.floor(ty[:, None, None] + 0.5 + np.sin(kat)[:, :, None] * f).astype(np.int32)
        ix = np.floor(tx[:, None, None] + 0.5 + np.cos(kat)[:, :, None] * f).astype(np.int32)
        zasl, wlasna, iy, ix = self._zasloniete(s, iy, ix, ty, tx)
        widac = ~zasl & ~wlasna & przej[iy, ix]
        if komp is not None:
            widac &= komp[iy, ix]
        c, _, j = np.nonzero(widac)
        if len(c) == 0:
            return pusto
        idx = iy[widac].astype(np.int64) * nx + ix[widac]
        e = te[c].astype(np.int64)
        d = f[j].astype(float) * k
        klucz = idx * (int(e.max()) + 1) + e
        kol = np.lexsort((d, klucz))
        klucz, idx, e, d = klucz[kol], idx[kol], e[kol], d[kol]
        pierwsze = np.ones(len(klucz), dtype=bool)
        pierwsze[1:] = klucz[1:] != klucz[:-1]
        return idx[pierwsze], e[pierwsze], d[pierwsze]

    def _widoczne_z(self, s, etyk, e, punkt, zasieg):
        """Komorki granicy e, za ktorymi nieznane robot widzi z komorki punkt = (iy, ix) (warunki jak w _widok).
        Zwraca maske w kolejnosci np.nonzero(etyk == e)."""
        ty, tx, te, wy, wx = self._za_granica(s, etyk)
        gy, gx = np.nonzero(etyk == e)
        wynik = np.zeros(len(gy), dtype=bool)
        m = te == e
        ty, tx, wy, wx = ty[m], tx[m], wy[m], wx[m]
        if len(ty) == 0:
            return wynik
        py, px = punkt
        vy, vx = py - ty.astype(float), px - tx.astype(float)        # od nieznanej komorki do robota
        d = np.hypot(vy, vx)
        nw = np.hypot(wy, wx)
        cos_k = -(vy * wy + vx * wx) / np.maximum(d * nw, 1e-9)
        ok = (d * self.mapa.k <= zasieg) & ((nw < 1e-6) | (cos_k >= math.cos(math.radians(KAT_WGLADU))))
        f = np.arange(1, int(np.ceil(d.max() / KROK_PROMIENIA)) + 1) * KROK_PROMIENIA
        t = np.minimum(f[None, :] / np.maximum(d[:, None], 1e-9), 1.0)
        iy = np.floor(ty[:, None] + 0.5 + vy[:, None] * t).astype(np.int32)
        ix = np.floor(tx[:, None] + 0.5 + vx[:, None] * t).astype(np.int32)
        zasl, _, _, _ = self._zasloniete(s, iy, ix, ty, tx)
        ok &= ~zasl[:, -1]
        if not ok.any():
            return wynik
        widziane = np.zeros(etyk.shape, dtype=bool)
        widziane[ty[ok], tx[ok]] = True
        obok = np.zeros_like(widziane)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            obok |= _przesun(widziane, dy, dx, False)
        return obok[gy, gx]

    def _ziarna(self, s, etyk, rozm):
        """Miejsca obserwacji granic z widokiem (_widok, najwyzej R_OBSERWACJI). Koszt: W_ODL * odleglosc
        + kara za mala granice - histereza. Zwraca liste (koszt, indeks plaski, etykieta granicy)."""
        k = self.mapa.k
        idx, e, d = self._widok(s, etyk, R_OBSERWACJI)
        premia = np.zeros(len(rozm))
        if self.poprzedni is not None and len(self.poprzedni):
            ny, nx = etyk.shape
            py, px = np.divmod(self.poprzedni, self.mapa.n)
            py, px = py - s["y0"], px - s["x0"]
            ok = (py >= 0) & (py < ny) & (px >= 0) & (px < nx)
            stare = np.zeros(etyk.shape, dtype=bool)
            stare[py[ok], px[ok]] = True
            stare = rozszerz(stare, -2, 2, -2, 2, False)
            for et in np.unique(etyk[stare & (etyk >= 0)]):
                premia[et] = HISTEREZA
        if len(idx) == 0:
            return []
        rozm_m = np.array(rozm, dtype=float)[e] * k
        koszt = W_ODL * d + W_ROZMIAR * (S_MAX - np.minimum(rozm_m, S_MAX)) - premia[e]
        koszt = np.maximum(koszt, 0.0)
        return list(zip(koszt.tolist(), idx.tolist(), e.tolist()))

    # ---------------------------------------------------------------- domykanie pokrycia
    def _cele_domykania(self, s, poza):
        """Cele domykania pokrycia i ich miejsca obserwacji. Cele: (1) plamy miejsc dostepnych dla robota,
        a nieodwiedzonych (dalej niz PROMIEN_ODWIEDZIN od toru, co najmniej MIN_PLAMA); robot jedzie w nie
        same; (2) miejsca niepewne: nieznane albo niepewne komorki za granicami, ogladane z miejsca z widokiem
        najwyzej R_DOKLADNIE, jak najblizej; (3) przeszkody widziane dotad tylko z daleka albo pod katem.
        Wszystkie miejsca obserwacji leza w obszarze, do ktorego robot moze dojechac. Zapisuje w s etykiety
        celow ("cele"), typy, rozmiary i liczby; zwraca liste ziaren (koszt, indeks plaski, etykieta)."""
        k = self.mapa.k
        y0, x0 = s["y0"], s["x0"]
        przej = s["przej"]
        ny, nx = przej.shape
        proby = self.proby[y0:y0 + ny, x0:x0 + nx]
        komp = zalej(przej, s["robot"])                 # obszar robota i obszar startu (z niego robot moze
        st = self._komorka_startu(s)                    # wyjechac, gdy mapa zamknela go w ciasnym miejscu)
        if st is not None:
            komp |= zalej(przej, st)
        odw = maska_toru(self.mapa, y0, x0, (ny, nx), self.trasa + [(poza[0], poza[1])], PROMIEN_ODWIEDZIN)
        s["odwiedzone"] = odw
        iy, ix = np.mgrid[0:ny, 0:nx]
        sx, sy = self.start
        w_promieniu = (self.mapa.srodek(ix + x0) - sx) ** 2 + (self.mapa.srodek(iy + y0) - sy) ** 2 \
            <= self.max_promien ** 2
        # plamy tylko w promieniu: inaczej w otwartym korytarzu kazda odwiedzona plama odslania nastepna
        # i domykanie jedzie coraz dalej (15.12.2026: eksploracja do 7,2 m, domykanie do 12,4 m od startu)
        et_a, rz_a = grupy8(komp & ~odw & (proby < MAX_PROB) & w_promieniu)
        rz_a = list(rz_a)
        et_a[np.isin(et_a, [i for i, r in enumerate(rz_a) if r * k * k < MIN_PLAMA])] = -1
        et_a, rz_a = _kompaktuj(et_a, rz_a)
        et_b, rz_b = _kompaktuj(*self._granice(s, domykanie=True))
        et_d, rz_d, geom = self._do_obejrzenia(s, domykanie=True)
        et_d, rz_d, geom = _kompaktuj(et_d, rz_d, geom)
        na, nb, nd = len(rz_a), len(rz_b), len(rz_d)
        cele = et_a.copy()
        cele[et_b >= 0] = et_b[et_b >= 0] + na
        cele[et_d >= 0] = et_d[et_d >= 0] + na + nb
        s.update(cele=cele, rozmiary=rz_a + rz_b + rz_d, typy=["plama"] * na + ["niepewne"] * nb + ["przeszkoda_d"] * nd,
                 G=na + nb, liczba_plam=na, liczba_granic=nb, liczba_obejrzen=nd)
        ys, xs = np.nonzero(et_a >= 0)
        ziarna = list(zip([0.0] * len(ys), (ys * nx + xs).tolist(), et_a[ys, xs].tolist()))
        idx, e, d = self._widok(s, et_b, R_DOKLADNIE, komp)
        ziarna += list(zip((W_DOKLADNIE * d).tolist(), idx.tolist(), (e + na).tolist()))
        komp_p = komp.ravel()
        ziarna += [z for z in self._ziarna_obejrzenia(s, et_d, geom, na + nb) if komp_p[z[1]]]
        return ziarna

    def _koniec_domykania(self, s):
        self.pozostale = [self._opis_celu(s, e) for e in range(len(s["typy"]))]
        if not self.pozostale:
            return "pokrycie domkniete: robot byl wszedzie, gdzie sie miesci, i obejrzal miejsca niepewne"
        return (f"pokrycie domkniete: {s['liczba_granic']} miejsc niepewnych i {s['liczba_obejrzen']} przeszkod "
                "nie da sie obejrzec z miejsc, gdzie robot sie miesci")

    def _sprawdzone(self, s, e):
        """Domykanie: robot stoi w najlepszym miejscu dla celu e (albo blizej podjechac sie nie da), a cel
        zostal. Cel trafia do dziennika i nie bedzie juz wybierany (licznik prob)."""
        ys, xs = np.nonzero(s["cele"] == e)
        self.proby[ys + s["y0"], xs + s["x0"]] += 1
        self._do_dziennika("domykanie", self._opis_celu(s, e), POWOD_SPRAWDZENIA[s["typy"][e]])
        self.poprzedni = None

    def _opis_celu(self, s, e, maska=None):
        """Typ, srodek (x, y) [m, uklad mapy] i rozmiar celu e (plama: pole [m2], pozostale: dlugosc [m])."""
        ys, xs = np.nonzero(s["cele"] == e)
        if maska is not None:
            ys, xs = ys[maska], xs[maska]
        typ = s["typy"][e]
        k = self.mapa.k
        rozmiar = len(ys) * k * k if typ == "plama" else len(ys) * k
        if len(ys) == 0:
            return {"typ": typ, "x": None, "y": None, "rozmiar": 0.0}
        return {"typ": typ, "x": round(float(self.mapa.srodek(xs + s["x0"]).mean()), 2),
                "y": round(float(self.mapa.srodek(ys + s["y0"]).mean()), 2), "rozmiar": round(rozmiar, 2)}

    def _do_dziennika(self, faza, opis, powod):
        if len(self.dziennik) < 300:
            self.dziennik.append({"faza": faza, "plan": self.nr_planu, **opis, "powod": powod})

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
        Koniec odcinka powinien miec przejezdnych sasiadow (zapas na niedokladnosc jazdy), a odcinek miec
        co najmniej min_dl. Gdy zaden taki odcinek nie zmniejsza kosztu co najmniej o MIN_POPRAWA (robot
        w waskim przejsciu, np. miedzy nogami stolu), wystarczy koniec przejezdny, a potem odcinek krotszy
        (ustawienie sie w przejsciu); zapas od przeszkod (margines) zostaje zawsze. Kazdy odcinek zmniejsza
        koszt, wiec robot nie krazy."""
        przej = s["przej"]
        ny, nx = przej.shape
        wnetrze = przej & _przesun(przej, 1, 0, False) & _przesun(przej, -1, 0, False) \
            & _przesun(przej, 0, 1, False) & _przesun(przej, 0, -1, False)
        ry, rx = r
        najl = [None, None, None]       # wnetrze i >= min_dl, przejezdny i >= min_dl, przejezdny krotszy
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
                if not zamk[i]:
                    continue
                if krok * krok_m + 1e-9 < min_dl:
                    klasa = 2
                else:
                    klasa = 0 if wnetrze[y, x] else 1
                if najl[klasa] is None or D[i] < najl[klasa][0] - 1e-9:
                    najl[klasa] = (D[i], (dx, dy), krok)
        prog = D[ry * nx + rx] - MIN_POPRAWA
        for kand in najl:
            if kand is not None and kand[0] <= prog:
                return kand
        return najl[0]

    def _ucieczka(self, s, r):
        """Robot stoi za blisko przeszkody albo nieznanego: krotki odcinek do najblizszej przejezdnej
        komorki, jadac tylko przez komorki bez kolizji. Zwraca ((dx, dy), liczba komorek) albo None."""
        przej, kol, zaj = s["przej"], s["kolizja"], s["zaj"]
        ny, nx = przej.shape
        ry, rx = r
        najl = None
        for dx, dy in self.kierunki:
            if (dx, dy) in self.zakazane:           # zabezpieczenie juz odrzucilo ten kierunek na tym postoju
                continue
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

    def _wyjazd(self, s, r, ziarna):
        """Robot stoi w miejscu przejezdnym, ale odcietym od wszystkich celow (np. miedzy nogami stolu, gdy
        po kolejnych skanach nogi na mapie urosly). Trasa do obszaru z celami po komorkach wolnych, bez kolizji
        (MARGINES_TWARDY) i z dala od nieznanego; komorki ciasne (poza zwyklym marginesem) sa KOSZT_CIASNO razy
        drozsze, wiec robot przeciska sie tylko tam, gdzie musi. Zwraca ((dx, dy), liczba komorek) albo None."""
        przej, kol, wol = s["przej"], s["kolizja"], s["wol"]
        ny, nx = przej.shape
        ziarno = np.zeros(ny * nx, dtype=bool)
        ziarno[[i for _, i, _ in ziarna]] = True
        cel = zalej(przej, ziarno.reshape(ny, nx))
        przy_niezn = rozszerz(s["niezn"], *okno_obrysu(self.mapa.k, 0.0, False))
        wolno = (wol & ~kol & ~przy_niezn) | przej
        wolno[r] = True
        if not cel.any():
            return None
        koszt = np.where(przej, 1.0, KOSZT_CIASNO).ravel().tolist()
        ys, xs = np.nonzero(cel)
        D, _, zamk = dijkstra(bytearray(wolno.ravel().tobytes()), nx, koszt,
                              [(0.0, int(i), 0) for i in ys * nx + xs], r[0] * nx + r[1], self.mapa.k)
        if not zamk[r[0] * nx + r[1]]:
            return None
        najl = self._odcinek({"przej": wolno}, D, zamk, r, 0.0)
        if najl is None or najl[0] > D[r[0] * nx + r[1]] - MIN_POPRAWA:
            return None
        return najl[1], najl[2]

    def _odjazd(self, s, r, ziarna):
        """Robot stoi tam, gdzie wedlug mapy sie nie miesci (za blisko przeszkody albo nieznanego): krotki
        odcinek do najblizszego miejsca, gdzie sie miesci (_ucieczka). Gdy robot jest w trakcie wyjazdu
        z ciasnego miejsca (albo odjazd sie nie udaje), dalszy wyjazd w strone celow (_wyjazd)."""
        kolejnosc = ("wyjazd", "ucieczka") if self.wyjezdza else ("ucieczka", "wyjazd")
        for sposob in kolejnosc:
            if sposob == "wyjazd" and ziarna:
                u = self._wyjazd(s, r, ziarna)
                if u is not None:
                    return self._ruch(*u, "wyjazd z ciasnego miejsca")
            elif sposob == "ucieczka":
                u = self._ucieczka(s, r)
                if u is not None:
                    return self._ruch(*u, "odjazd od przeszkody")
        return {"typ": "koniec", "powod": "robot zablokowany (brak bezpiecznego odcinka)"}

    def _komorka_startu(self, s, punkt=None):
        """Komorka startu (albo punktu) na wycinku; gdy jest za blisko przeszkody, najblizsza przejezdna
        komorka; None, gdy przejezdnych komorek nie ma."""
        przej = s["przej"]
        ny, nx = przej.shape
        sy, sx = self.mapa.komorka(*(self.start if punkt is None else punkt))
        sy, sx = int(sy) - s["y0"], int(sx) - s["x0"]
        if 0 <= sy < ny and 0 <= sx < nx and przej[sy, sx]:
            return sy, sx
        ys, xs = np.nonzero(przej)
        if len(ys) == 0:
            return None
        j = int(np.argmin((ys - sy) ** 2 + (xs - sx) ** 2))
        return int(ys[j]), int(xs[j])

    def _prosto_do(self, s, poza, cel):
        """Tryb 'punkt': odcinek prosto z polozenia robota w sam punkt cel (dowolny kierunek), gdy punkt jest
        blizej niz R_DOCIAGNIECIA, a odcinek biegnie tylko przez komorki przejezdne; inaczej None."""
        vx, vy = cel[0] - poza[0], cel[1] - poza[1]
        dl = math.hypot(vx, vy)
        if dl > R_DOCIAGNIECIA or dl < 1e-6:
            return None
        przej = s["przej"]
        ny, nx = przej.shape
        f = np.linspace(0.0, 1.0, int(math.ceil(dl / (self.mapa.k / 4))) + 1)
        iy, ix = self.mapa.komorka(poza[0] + f * vx, poza[1] + f * vy)
        iy, ix = iy - s["y0"], ix - s["x0"]
        if not ((iy >= 0) & (iy < ny) & (ix >= 0) & (ix < nx)).all() or not przej[iy, ix].all():
            return None
        kierunek = math.atan2(vy, vx)
        kier = min(self.kierunki, key=lambda d: abs((math.atan2(d[1], d[0]) - kierunek + math.pi) % (2 * math.pi)
                                                    - math.pi))
        self.wyjezdza = False
        return {"typ": "ruch", "kierunek": kierunek, "dlugosc": dl, "kier": kier, "komorek": 0,
                "opis": f"prosto do punktu {dl:.2f} m ({math.degrees(kierunek):+.0f} st.)", "powod": "dojazd do punktu"}

    def _ruch(self, kier, krok, powod, **dodatki):
        """Odcinek z polozenia robota do srodka komorki odleglej o krok komorek w kierunku kier. Kierunek
        rozni sie od jednego z 8 najwyzej o tyle, ile robot stoi poza srodkiem swojej komorki: odchylka
        z poprzedniego odcinka sie nie sumuje (wazne w waskich przejsciach)."""
        dx, dy = kier
        dl = krok * self.mapa.k * math.hypot(dx, dy)
        kierunek = math.atan2(dy, dx)
        s, poza = self.ostatni, self._poza
        if poza is not None and "robot" in s:
            ry, rx = s["robot"]
            vx = float(self.mapa.srodek(rx + krok * dx + s["x0"])) - poza[0]
            vy = float(self.mapa.srodek(ry + krok * dy + s["y0"])) - poza[1]
            if math.hypot(vx, vy) > 1e-6:
                dl, kierunek = math.hypot(vx, vy), math.atan2(vy, vx)
        self.wyjezdza = powod == "wyjazd z ciasnego miejsca"
        d = {"typ": "ruch", "kierunek": kierunek, "dlugosc": dl, "kier": kier, "komorek": krok,
             "opis": f"{NAZWY_KIERUNKOW[kier]} {dl:.2f} m", "powod": powod}
        d.update(dodatki)
        return d

    # ---------------------------------------------------------------------------------------------
    def zakaz_kierunku(self, kier):
        """Zabezpieczenie odrzucilo odjazd w kierunku `kier` (jeden z self.kierunki). Do czasu ruszenia
        sie robota planer nie wybierze go ponownie przy odjezdzie od przeszkody."""
        self.zakazane.add(tuple(kier))

    def plan(self, poza, tryb="granice"):
        """Kolejny ruch: slownik {typ: 'ruch', kierunek [rad, uklad mapy], dlugosc [m], ...}
        albo {typ: 'koniec', powod}. tryb: 'granice' (eksploracja), 'domykanie' (dojazd do nieodwiedzonych
        miejsc i ogladanie z bliska miejsc niepewnych), 'start' (powrot na start) albo 'punkt' (dojazd
        do punktu self.cel_punktu, np. wezla siatki pomiarowej)."""
        if tryb == "punkt" and self.cel_punktu is None:
            raise ValueError("tryb 'punkt' wymaga ustawienia planer.cel_punktu = (x, y)")
        self.nr_planu += 1
        self.tryb = tryb
        if self._zakaz_poza is None or math.hypot(poza[0] - self._zakaz_poza[0],
                                                  poza[1] - self._zakaz_poza[1]) > 0.02:
            self.zakazane = set()                   # robot sie przesunal: stare zakazy nie obowiazuja
            self._zakaz_poza = (poza[0], poza[1])
        self._poza = poza
        s = self.przestrzen(poza)
        przej = s["przej"]
        ny, nx = przej.shape
        r = s["robot"]
        if not (0 < r[0] < ny - 1 and 0 < r[1] < nx - 1):
            return {"typ": "koniec", "powod": "robot poza mapa"}
        if not przej[r] and tryb == "granice" and not self.wyjezdza:
            return self._odjazd(s, r, None)
        koszt = self._koszt_komorek(s).ravel().tolist()
        przej_b = bytearray(przej.ravel().tobytes())
        ri = r[0] * nx + r[1]
        for _ in range(MAX_ODRZUCEN):       # kolejne proby po odrzuceniu celow, ktorych nie da sie zobaczyc
            if tryb == "granice":
                etyk, rozm = self._granice(s)
                etyk_o, rozm_o, geom = self._do_obejrzenia(s)
                G = len(rozm)
                cele = etyk.copy()
                cele[etyk_o >= 0] = etyk_o[etyk_o >= 0] + G
                s.update(cele=cele, rozmiary=rozm + rozm_o, G=G, etyk_granic=etyk,
                         typy=["granica"] * G + ["przeszkoda"] * len(rozm_o))
                s["liczba_granic"] = len(np.unique(etyk[etyk >= 0]))
                s["liczba_obejrzen"] = len(np.unique(etyk_o[etyk_o >= 0]))
                ziarna = self._ziarna(s, etyk, rozm) + self._ziarna_obejrzenia(s, etyk_o, geom, G)
                if not ziarna:
                    if s["liczba_granic"] + s["liczba_obejrzen"] == 0:
                        return {"typ": "koniec", "powod": "mapa kompletna: brak granic i przeszkod do obejrzenia"}
                    return {"typ": "koniec", "powod": "mapa kompletna: pozostale fragmenty "
                            f"({s['liczba_granic']} granic, {s['liczba_obejrzen']} przeszkod) nie do obejrzenia "
                            "z miejsc, gdzie robot sie miesci"}
            elif tryb == "domykanie":
                ziarna = self._cele_domykania(s, poza)
                if not ziarna:
                    return {"typ": "koniec", "powod": self._koniec_domykania(s)}
            else:                                           # 'start' albo 'punkt': dojazd do jednego miejsca
                cel = self.start if tryb == "start" else self.cel_punktu
                tol = TOLERANCJA_STARTU if tryb == "start" else self.tolerancja_punktu
                if math.hypot(poza[0] - cel[0], poza[1] - cel[1]) < tol:
                    return {"typ": "koniec", "powod": "robot na starcie" if tryb == "start" else "robot w punkcie"}
                if tryb == "punkt" and przej[r]:
                    prosto = self._prosto_do(s, poza, cel)
                    if prosto is not None:
                        return prosto
                kom = self._komorka_startu(s, cel)          # cel zablokowany: najblizsza przejezdna komorka
                if kom is None:
                    return {"typ": "koniec", "powod": "na mapie nie ma miejsca, w ktorym robot sie miesci"}
                ziarna = [(0.0, kom[0] * nx + kom[1], 0)]
            if not przej[r]:            # robot za blisko przeszkody: wyjazd w strone celow albo odjazd
                return self._odjazd(s, r, ziarna)
            D, E, zamk = dijkstra(przej_b, nx, koszt, ziarna, ri, self.mapa.k)
            s["D"], s["E"], s["zamk"] = D, E, zamk
            if not zamk[ri]:
                u = self._wyjazd(s, r, ziarna)
                if u is not None:
                    return self._ruch(*u, "wyjazd z ciasnego miejsca")
                if tryb == "start":
                    return {"typ": "koniec", "powod": "nie da sie dojechac do startu"}
                if tryb == "punkt":
                    return {"typ": "koniec", "powod": "nie da sie dojechac do punktu"}
                return {"typ": "koniec", "powod": "do pozostalych celow nie da sie dojechac"}
            najl = self._odcinek(s, D, zamk, r, 0.0 if tryb in ("start", "punkt") else MIN_ODCINEK)
            if najl is not None and najl[0] <= D[ri] - MIN_POPRAWA:
                kier, krok = najl[1], najl[2]
                if tryb == "start":
                    return self._ruch(kier, krok, "powrot na start", koszt=D[ri])
                if tryb == "punkt":
                    return self._ruch(kier, krok, "dojazd do punktu", koszt=D[ri])
                e = E[ri]
                cel = np.flatnonzero(s["cele"].ravel() == e)
                cy, cx = np.divmod(cel, nx)
                self.poprzedni = (cy + s["y0"]) * self.mapa.n + (cx + s["x0"])
                self.cel_opis = self._opis_celu(s, e)
                powod = OPIS_TYPU[s["typy"][e]]
                if tryb == "domykanie":
                    powod = "domykanie: " + powod
                return self._ruch(kier, krok, powod, koszt=D[ri], cel=int(e), cel_opis=self.cel_opis,
                                  rozmiar_celu=s["rozmiary"][e] * self.mapa.k)
            if tryb == "start":
                d = math.hypot(poza[0] - self.start[0], poza[1] - self.start[1])
                if d < TOLERANCJA_STARTU:
                    return {"typ": "koniec", "powod": "robot na starcie"}
                if D[ri] < 0.05:        # start za blisko przeszkody: robot w najblizszym miejscu, gdzie sie miesci
                    return {"typ": "koniec", "powod": f"robot przy starcie ({d:.2f} m od startu, blizej sie nie da)"}
                return {"typ": "koniec", "powod": f"powrot przerwany: brak odcinka w strone startu ({d:.2f} m od startu)"}
            if tryb == "punkt":
                d = math.hypot(poza[0] - self.cel_punktu[0], poza[1] - self.cel_punktu[1])
                if D[ri] < 0.05:        # punkt za blisko przeszkody: robot w najblizszym miejscu, gdzie sie miesci
                    return {"typ": "koniec", "powod": f"robot przy punkcie ({d:.2f} m od punktu, blizej sie nie da)"}
                return {"typ": "koniec", "powod": f"dojazd przerwany: brak odcinka w strone punktu ({d:.2f} m od punktu)"}
            if tryb == "granice":
                self._na_czarna_liste(s, E[ri], poza)
            else:
                self._sprawdzone(s, E[ri])
        if tryb == "granice":
            return {"typ": "koniec", "powod": "zbyt wiele granic, ktorych nie da sie zobaczyc"}
        return {"typ": "koniec", "powod": "zbyt wiele miejsc, ktorych nie da sie sprawdzic"}

    def porzuc_cel(self, powod="porzucony"):
        """Cel z poprzedniego kroku jest porzucany (np. robot krazy w miejscu): w eksploracji trafia na czarna
        liste, w domykaniu dostaje wyczerpany licznik prob. Powod trafia do dziennika."""
        if self.poprzedni is not None and len(self.poprzedni):
            py, px = np.divmod(self.poprzedni, self.mapa.n)
            if self.tryb == "domykanie":
                self.proby[py, px] = np.maximum(self.proby[py, px], MAX_PROB)
            else:
                self.czarna[py, px] += 1
            if self.cel_opis is not None:
                self._do_dziennika("domykanie" if self.tryb == "domykanie" else "eksploracja", self.cel_opis, powod)
        self.poprzedni = None
        self.cel_opis = None

    def _na_czarna_liste(self, s, e, poza):
        """Eksploracja: robot stoi w miejscu obserwacji celu e (albo blizej podjechac sie nie da), a cel zostal.
        Na czarna liste trafiaja komorki granicy, za ktorymi robot stad widzi nieznane (a mimo skanu nic tam
        nie zobaczyl); gdy takich nie ma, komorki celu blizej niz zasieg obserwacji + 0,4 m."""
        ys, xs = np.nonzero(s["cele"] == e)
        wyb = None
        if e < s["G"]:
            widac = self._widoczne_z(s, s["etyk_granic"], e, s["robot"], R_OBSERWACJI)
            if widac.any():
                wyb = widac
                powod = ("robot stal w miejscu z widokiem na nieznane za granica, a skan go nie pokazal "
                         "(np. szyba, lustro, ciemna powierzchnia)")
        if wyb is None:
            promien = (R_OBSERWACJI if e < s["G"] else R_OBEJRZENIA) + 0.4
            gx, gy = self.mapa.srodek(xs + s["x0"]), self.mapa.srodek(ys + s["y0"])
            wyb = (gx - poza[0]) ** 2 + (gy - poza[1]) ** 2 <= promien ** 2
            if not wyb.any():
                wyb[:] = True
            powod = ("nie da sie podjechac blizej prostym odcinkiem" if e < s["G"]
                     else "nadal widziana tylko z daleka albo pod katem")
        self.czarna[ys[wyb] + s["y0"], xs[wyb] + s["x0"]] += 1
        self._do_dziennika("eksploracja", self._opis_celu(s, e, wyb), powod)
        self.poprzedni = None


ZNAKI = {"granica": "+", "niepewne": "+", "przeszkoda": "?", "przeszkoda_d": "?", "plama": "o"}


def ascii_mapa(planer, poza, promien=2.5, krok=0.10, ruch=None):
    """Mapa wokol robota w znakach (gora = przod robota na starcie, prawo = prawa strona): '#' przeszkoda,
    '.' wolne, ' ' nieznane, '+' granica (miejsce niepewne), '?' przeszkoda do obejrzenia, 'o' miejsce
    nieodwiedzone (domykanie), 'R' robot, 'S' start, '*' koniec odcinka."""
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
                        typy = s.get("typy")
                        znak = ZNAKI.get(typy[gr[gy, gx]], "+") if typy else ("+" if gr[gy, gx] < s["G"] else "?")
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
