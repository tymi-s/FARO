"""SLAM dla eksploracji: siatka zajetosci (do planowania ruchu) i dopasowanie skanow do mapy
(polozenie robota). Tylko numpy, wiec dziala tak samo na Raspberry Pi i na laptopie.

Uklad mapy: x do przodu, y w lewo (wzgledem robota na starcie), poczatek w srodku glowicy lidaru
na starcie, kat theta przeciwnie do ruchu wskazowek zegara (tak jak zyroskop).
Skany pochodza z postojow (robot stoi), wiec nie trzeba ich poprawiac o ruch w trakcie obrotu glowicy.

Siatka zajetosci (Elfes 1989; Thrun, Burgard, Fox, "Probabilistic Robotics", rozdz. 9):
  kazda komorka przechowuje log-szanse zajetosci L. Trafienie promienia dodaje L_TRAF, przejscie
  promienia przez komorke dodaje L_PUSTE. Kazda komorka jest liczona najwyzej raz na postoj, wiec
  wynik nie zalezy od tego, ile obrotow glowicy zebralismy na postoju.
Dopasowanie skanow (korelacyjne, Olson 2009):
  punkty dotychczasowej mapy tworza "pole podobienstwa" exp(-d^2 / 2 sigma^2), gdzie d to odleglosc
  od najblizszego punktu mapy. Nowy skan przesuwamy i obracamy w oknie wokol przewidywanego polozenia
  i wybieramy polozenie, w ktorym jego punkty trafiaja w najwyzsze wartosci pola (najpierw zgrubnie
  na szerokim polu, potem dokladnie na waskim).
"""
import math

import numpy as np

# ---- siatka zajetosci ----
KOMORKA = 0.05          # [m]
POLOWA = 20.0           # [m] mapa obejmuje +-POLOWA od startu w obu osiach (40 x 40 m). Korytarz z 15.12.2026
                        # siegal 13,4 m od startu, blisko brzegu dawnej mapy 30 x 30 m.
L_TRAF = 0.9            # log-szanse: trafienie promienia
L_PUSTE = -0.4          # log-szanse: promien przeszedl przez komorke
L_MIN, L_MAX = -3.0, 3.5
PROG_ZAJETE = 0.5       # L >= tyle: przeszkoda
PROG_WOLNE = -0.4       # L <= tyle: wolne; pomiedzy: nieznane
ZASIEG_MAPY = 3.0       # [m] do siatki trafiaja tylko pomiary blizsze niz to (wolne miejsce i przeszkody).
                        # Dalsze sa mniej dokladne; robot musi podjechac blizej, wiec kazda sciana i przeszkoda
                        # jest zmierzona z odleglosci najwyzej ZASIEG_MAPY.
ZASIEG_MIN = 0.15       # [m] minimalny zasieg lidaru A1M8 (karta katalogowa)
R_DOBRY = 2.5           # [m] dobra obserwacja przeszkody: z odleglosci najwyzej tyle...
MAX_PADANIE = 65.0      # [st.] ... i pod katem padania najwyzej tyle (0 = promien prostopadly do powierzchni)
START_WOLNY = 0.25      # [m] kolo wokol startu uznane za wolne (tam stoi robot)

# ---- dopasowanie skanow ----
DOP_KOMORKA = 0.02      # [m] komorka pola podobienstwa
SIGMA_OSTRE = 0.02      # [m] pole do dokladnego dopasowania
SIGMA_SZEROKIE = 0.05   # [m] pole do zgrubnego dopasowania
DOP_ZASIEG = 6.0        # [m] do dopasowania i do pola bierzemy punkty blizsze niz to
DOP_WOKSEL = 0.03       # [m] przerzedzenie punktow skanu przed dopasowaniem
DOP_MAX_PKT = 600       # tyle punktow skanu najwyzej bierze udzial w dopasowaniu
# okna szukania: (+- wzdluz kierunku ruchu [m], +- w poprzek [m], krok [m], +- kat [st.], krok kata [st.])
ZGRUBNE = (0.30, 0.30, 0.04, 3.0, 1.0)
DOKLADNE = (0.04, 0.04, 0.01, 1.0, 0.25)
SZEROKIE = (0.60, 0.60, 0.04, 6.0, 1.0)     # druga proba, gdy pierwsze okno nie wystarczy
KARA = 0.02             # waga kary za odejscie od przewidywanego polozenia (rozstrzyga niejednoznacznosc)
PROG_PUNKTU = 0.3       # punkt zgodny z mapa: wartosc waskiego pola > tyle (ok. 3 cm od punktu mapy)
DOBRA_ZGODNOSC = 0.75   # od tylu dopasowanie przyjmujemy od razu
MIN_ZGODNOSC = 0.55     # mniejsza zgodnosc (takze po szerszym szukaniu) = dopasowanie odrzucone


def do_ukladu_mapy(poza, px, py):
    """Punkty z ukladu robota (x do przodu, y w lewo) do ukladu mapy dla polozenia poza = (x, y, theta)."""
    x, y, th = poza
    c, s = math.cos(th), math.sin(th)
    return x + c * px - s * py, y + s * px + c * py


def przerzedz(px, py, woksel, maks=None, ziarno=0):
    """Jeden punkt na komorke woksel x woksel; najwyzej maks punktow (losowo, powtarzalnie)."""
    if len(px) == 0:
        return px, py
    k = np.floor(np.column_stack([px, py]) / woksel).astype(np.int64)
    _, idx = np.unique(k, axis=0, return_index=True)
    idx = np.sort(idx)
    if maks is not None and len(idx) > maks:
        idx = np.sort(np.random.default_rng(ziarno).choice(idx, maks, replace=False))
    return px[idx], py[idx]


def katy_padania(px, py, woksel=0.02, okno=2):
    """Dla punktow skanu (uklad robota): cosinus kata miedzy promieniem a normalna powierzchni oraz flaga
    'kropka' (punkt bez wyraznego kierunku powierzchni, np. noga krzesla albo pojedynczy punkt).
    Kierunek powierzchni: glowna os rozkladu punktow skanu w oknie +-okno wokseli (+-5 cm)."""
    ix = np.floor(px / woksel).astype(np.int64)
    iy = np.floor(py / woksel).astype(np.int64)
    ix -= ix.min() - okno - 1
    iy -= iy.min() - okno - 1
    ny, nx = int(iy.max()) + okno + 2, int(ix.max()) + okno + 2
    kanaly = np.zeros((6, ny, nx))
    for i, v in enumerate((np.ones_like(px), px, py, px * px, py * py, px * py)):
        np.add.at(kanaly[i], (iy, ix), v)
    c = np.cumsum(np.cumsum(kanaly, axis=1), axis=2)
    c = np.pad(c, ((0, 0), (1, 0), (1, 0)))
    y0, y1, x0, x1 = iy - okno, iy + okno + 1, ix - okno, ix + okno + 1
    sumy = c[:, y1, x1] - c[:, y0, x1] - c[:, y1, x0] + c[:, y0, x0]
    n, sx, sy, sxx, syy, sxy = sumy
    mx, my = sx / n, sy / n
    cxx, cyy, cxy = sxx / n - mx * mx, syy / n - my * my, sxy / n - mx * my
    th = 0.5 * np.arctan2(2 * cxy, cxx - cyy)              # kierunek powierzchni
    pol = np.sqrt(((cxx - cyy) / 2) ** 2 + cxy ** 2)
    sr = (cxx + cyy) / 2
    liniowosc = np.where(sr > 1e-12, pol / np.maximum(sr, 1e-12), 0.0)    # 1 = idealna linia
    r = np.hypot(px, py)
    cos_pad = np.abs((px / r) * -np.sin(th) + (py / r) * np.cos(th))
    kropka = (n < 4) | (liniowosc < 0.6)
    return cos_pad, kropka


class PolePodobienstwa:
    """Pole exp(-d^2 / 2 sigma^2) na siatce DOP_KOMORKA; d = odleglosc od najblizszego punktu mapy.
    Wartosc w komorce to maksimum po punktach (nie suma), wiec szczyt przy scianie zostaje ostry
    niezaleznie od liczby skanow, ktore ja widzialy."""

    def __init__(self, sigma, komorka=DOP_KOMORKA, polowa=POLOWA):
        self.k = komorka
        self.p0 = -polowa
        self.n = int(round(2 * polowa / komorka)) + 1
        self.pole = np.zeros((self.n, self.n), dtype=np.float32)
        r = int(math.ceil(3 * sigma / komorka))
        oy, ox = np.mgrid[-r:r + 1, -r:r + 1]
        w = np.exp(-((ox * komorka) ** 2 + (oy * komorka) ** 2) / (2 * sigma ** 2))
        m = w > 0.01
        self.r = r
        self.jadro = [(int(dy), int(dx), np.float32(v)) for dy, dx, v in zip(oy[m], ox[m], w[m])]

    def indeksy(self, x, y):
        ix = np.rint((x - self.p0) / self.k).astype(np.int32)
        iy = np.rint((y - self.p0) / self.k).astype(np.int32)
        return ix, iy

    def dodaj(self, x, y):
        ix, iy = self.indeksy(x, y)
        ok = (ix >= self.r) & (ix < self.n - self.r) & (iy >= self.r) & (iy < self.n - self.r)
        komorki = np.unique(iy[ok].astype(np.int64) * self.n + ix[ok])
        iy, ix = np.divmod(komorki, self.n)
        for dy, dx, w in self.jadro:                 # komorki unikalne, wiec przypisanie jest bezpieczne
            jy, jx = iy + dy, ix + dx
            self.pole[jy, jx] = np.maximum(self.pole[jy, jx], w)
        self.pole[0, :] = self.pole[-1, :] = 0.0     # brzeg = 0: odczyty spoza mapy daja 0
        self.pole[:, 0] = self.pole[:, -1] = 0.0

    def wartosc(self, x, y):
        ix, iy = self.indeksy(x, y)
        np.clip(ix, 0, self.n - 1, out=ix)
        np.clip(iy, 0, self.n - 1, out=iy)
        return self.pole[iy, ix]


class Mapa:
    """Siatka zajetosci + pola podobienstwa + lista postojow (klatek kluczowych)."""

    def __init__(self, komorka=KOMORKA, polowa=POLOWA, zasieg=ZASIEG_MAPY):
        self.k = komorka
        self.zasieg = zasieg
        self.p0 = -polowa
        self.n = int(round(2 * polowa / komorka))
        self.L = np.zeros((self.n, self.n), dtype=np.float32)       # [iy, ix]
        self.obserwowane = np.zeros((self.n, self.n), dtype=bool)   # komorka dostala choc jeden pomiar
        self.dobre = np.zeros((self.n, self.n), dtype=bool)         # przeszkoda obejrzana z bliska, prostopadle
        self.wirtualne = np.zeros((self.n, self.n), dtype=bool)     # przeszkody niewidoczne dla lidaru
        self.ostre = PolePodobienstwa(SIGMA_OSTRE, polowa=polowa)
        self.szerokie = PolePodobienstwa(SIGMA_SZEROKIE, polowa=polowa)
        self.klatki = []
        iy, ix = np.mgrid[0:self.n, 0:self.n]
        # kolo wokol startu: robot tam stoi, wiec nie ma tam przeszkody
        start = (self.srodek(ix) ** 2 + self.srodek(iy) ** 2) <= START_WOLNY ** 2
        self.L[start] = PROG_WOLNE - 0.1
        self.obserwowane[start] = True

    # ---- przeliczanie wspolrzednych ----
    def komorka(self, x, y):
        """(iy, ix) komorki zawierajacej punkt (dziala tez dla tablic)."""
        ix = np.floor((np.asarray(x) - self.p0) / self.k).astype(np.int64)
        iy = np.floor((np.asarray(y) - self.p0) / self.k).astype(np.int64)
        return iy, ix

    def srodek(self, i):
        return self.p0 + (np.asarray(i) + 0.5) * self.k

    def w_mapie(self, iy, ix):
        return (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)

    # ---- stan komorek ----
    def zajete(self):
        return (self.L >= PROG_ZAJETE) | self.wirtualne

    def wolne(self):
        return (self.L <= PROG_WOLNE) & ~self.wirtualne

    def znane(self):
        return self.obserwowane

    # ---- aktualizacja ----
    def _promienie(self, x0, y0, wx, wy, r):
        """Komorki, przez ktore przechodza promienie od lidaru (x0, y0) do punktow (wx, wy).
        Zwraca (wolne, widziane): wolne koncza sie 1,5 komorki przed trafieniem (dyskretyzacja),
        widziane siegaja az do trafienia (komorka tuz przed sciana tez byla widziana)."""
        pusto = np.zeros(0, dtype=np.int64)
        dl_wid = np.minimum(r, self.zasieg)
        dl_wol = np.where(r <= self.zasieg, r - 1.5 * self.k, self.zasieg)
        ok = dl_wid > 0
        if not ok.any():
            return pusto, pusto
        # wiele obrotow glowicy na postoju daje prawie te same promienie: jeden promien na 2 cm konca
        _, jeden = np.unique(np.floor(np.column_stack([wx[ok], wy[ok]]) / 0.02).astype(np.int64), axis=0,
                             return_index=True)
        ok = np.flatnonzero(ok)[jeden]
        dl_wid, dl_wol = dl_wid[ok], dl_wol[ok]
        kx, ky = (wx[ok] - x0) / r[ok], (wy[ok] - y0) / r[ok]
        krok = self.k / 2
        f = np.arange(int(math.ceil(dl_wid.max() / krok)) + 1) * krok
        m_wid = f[None, :] < dl_wid[:, None]
        m_wol = f[None, :] < dl_wol[:, None]
        sx = x0 + kx[:, None] * f[None, :]
        sy = y0 + ky[:, None] * f[None, :]

        def komorki(m):
            iy, ix = self.komorka(sx[m], sy[m])
            w = self.w_mapie(iy, ix)
            return np.unique(iy[w] * self.n + ix[w])

        return komorki(m_wol), komorki(m_wid)

    def dodaj_skan(self, poza, px, py, obrys=None):
        """Wstawia skan z postoju (punkty w ukladzie robota) do siatki zajetosci i pol podobienstwa.
        obrys: prostokat robota (x_tyl, x_przod, y_min, y_max) wzgledem lidaru; te komorki sa wolne."""
        x0, y0, _ = poza
        r = np.hypot(px, py)
        dobre = (r >= ZASIEG_MIN) & (r <= max(self.zasieg, DOP_ZASIEG))
        px, py, r = px[dobre], py[dobre], r[dobre]
        wx, wy = do_ukladu_mapy(poza, px, py)

        traf = r <= self.zasieg
        iy, ix = self.komorka(wx[traf], wy[traf])
        w = self.w_mapie(iy, ix)
        trafione = np.unique(iy[w] * self.n + ix[w])
        # komorki przy trafieniach nie dostaja "pustych" (promienie przechodzace obok cienkich nog)
        ty, tx = np.divmod(trafione, self.n)
        ochrona = [trafione]
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dy or dx:
                    jy, jx = ty + dy, tx + dx
                    ok = self.w_mapie(jy, jx)
                    ochrona.append(jy[ok] * self.n + jx[ok])
        wolne, widziane = self._promienie(x0, y0, wx, wy, r)
        puste = np.setdiff1d(wolne, np.concatenate(ochrona), assume_unique=False)

        Lp = self.L.reshape(-1)                      # widok, zmiany trafiaja do self.L
        Lp[puste] = np.maximum(Lp[puste] + L_PUSTE, L_MIN)
        Lp[trafione] = np.minimum(Lp[trafione] + L_TRAF, L_MAX)
        Op = self.obserwowane.reshape(-1)
        Op[widziane] = True
        Op[trafione] = True
        if obrys is not None:
            self.oznacz_wolne(poza, obrys)

        # przeszkody obejrzane z bliska i niezbyt pod katem (inaczej planer wysle robota, zeby obejrzal je lepiej)
        bl = r <= R_DOBRY
        if bl.any():
            cos_pad, kropka = katy_padania(px[bl], py[bl])
            dobry = kropka | (cos_pad >= math.cos(math.radians(MAX_PADANIE)))
            iy, ix = self.komorka(wx[bl][dobry], wy[bl][dobry])
            w = self.w_mapie(iy, ix)
            self.dobre[iy[w], ix[w]] = True

        dop = r <= DOP_ZASIEG
        self.ostre.dodaj(wx[dop], wy[dop])
        self.szerokie.dodaj(wx[dop], wy[dop])

    def oznacz_wolne(self, poza, obrys):
        """Komorki pod robotem sa wolne (robot tam stoi)."""
        xt, xp, ymin, ymax = obrys
        gx, gy = np.meshgrid(np.arange(xt, xp + 1e-9, self.k / 2), np.arange(ymin, ymax + 1e-9, self.k / 2))
        wx, wy = do_ukladu_mapy(poza, gx.ravel(), gy.ravel())
        iy, ix = self.komorka(wx, wy)
        ok = self.w_mapie(iy, ix)
        iy, ix = iy[ok], ix[ok]
        self.L[iy, ix] = np.minimum(self.L[iy, ix], PROG_WOLNE - 0.1)
        self.obserwowane[iy, ix] = True
        self.wirtualne[iy, ix] = False

    def dodaj_wirtualna(self, x1, y1, x2, y2, szer=0.0):
        """Odcinek przeszkody niewidocznej dla lidaru (np. niski prog), od (x1, y1) do (x2, y2)."""
        n = int(math.ceil(math.hypot(x2 - x1, y2 - y1) / (self.k / 2))) + 1
        f = np.linspace(0.0, 1.0, n)
        iy, ix = self.komorka(x1 + f * (x2 - x1), y1 + f * (y2 - y1))
        ok = self.w_mapie(iy, ix)
        self.wirtualne[iy[ok], ix[ok]] = True

    # ---- dopasowanie ----
    def dopasuj(self, px, py, przewid, kierunek=None, s_wzdl=0.05, s_pop=0.05, okno=ZGRUBNE, srodek=None, ziarno=0):
        """Dopasowanie skanu (punkty w ukladzie robota) do mapy.

        przewid:      przewidywane polozenie (x, y, theta); kara za odejscie od niego rozstrzyga
                      niejednoznaczne przypadki (np. dlugi korytarz),
        kierunek:     kierunek ruchu w ukladzie mapy [rad]; okno szukania i kara sa wzdluz niego i w poprzek,
        s_wzdl/s_pop: tolerancja przewidywania wzdluz ruchu i w poprzek [m],
        okno:         okno zgrubnego szukania (patrz ZGRUBNE), srodek: jego srodek (x, y), domyslnie przewid.
        Zwraca slownik: poza, ocena, zgodnosc (ulamek punktow w znanych miejscach mapy, ktore leza
        przy punktach mapy), niejednoznacznosc (stosunek drugiego maksimum do najlepszego), punktow."""
        r = np.hypot(px, py)
        ok = (r >= ZASIEG_MIN) & (r <= DOP_ZASIEG)
        qx, qy = przerzedz(px[ok], py[ok], DOP_WOKSEL, DOP_MAX_PKT, ziarno)
        if len(qx) < 20:
            return {"poza": przewid, "ocena": 0.0, "zgodnosc": 0.0, "niejednoznacznosc": 1.0, "punktow": len(qx)}
        x0, y0, th0 = przewid
        ex, ey = (1.0, 0.0) if kierunek is None else (math.cos(kierunek), math.sin(kierunek))
        s_kat = math.radians(2.0)

        def szukaj(pole, sx, sy, sth, zakres, ilu_pkt=None):
            za, zb, kxy, zk, kk = zakres
            a, b = np.meshgrid(np.arange(-za, za + 1e-9, kxy), np.arange(-zb, zb + 1e-9, kxy))
            ox, oy = (a * ex - b * ey).ravel(), (a * ey + b * ex).ravel()
            dx, dy = sx + ox - x0, sy + oy - y0
            kara_xy = ((dx * ex + dy * ey) / s_wzdl) ** 2 + ((-dx * ey + dy * ex) / s_pop) ** 2
            ax, ay = (qx, qy) if ilu_pkt is None or len(qx) <= ilu_pkt else (qx[::2], qy[::2])
            najl = None
            wyniki = []
            for dk in np.radians(np.arange(-zk, zk + 1e-9, kk)):
                th = sth + dk
                c, s = math.cos(th), math.sin(th)
                wx = c * ax - s * ay
                wy = s * ax + c * ay
                v = pole.wartosc(wx[None, :] + (sx + ox)[:, None], wy[None, :] + (sy + oy)[:, None])
                ocena = v.mean(axis=1) - KARA * (kara_xy + ((th - th0) / s_kat) ** 2)
                i = int(np.argmax(ocena))
                wyniki.append(ocena)
                if najl is None or ocena[i] > najl[0]:
                    najl = (float(ocena[i]), sx + ox[i], sy + oy[i], th)
            # drugie maksimum: najlepszy kandydat dalej niz 10 cm od najlepszego
            daleko = np.hypot(sx + ox - najl[1], sy + oy - najl[2]) > 0.10
            drugi = max((float(o[daleko].max()) for o in wyniki), default=-np.inf) if daleko.any() else -np.inf
            return najl, drugi

        cx, cy = (x0, y0) if srodek is None else srodek
        (zgr, gx, gy, gth), drugi = szukaj(self.szerokie, cx, cy, th0, okno, ilu_pkt=300)
        (ocena, bx, by, bth), _ = szukaj(self.ostre, gx, gy, gth, DOKLADNE)
        poza = (float(bx), float(by), float(bth))
        return {"poza": poza, "ocena": float(ocena), "zgodnosc": self.zgodnosc(poza, qx, qy),
                "niejednoznacznosc": float(drugi / zgr) if zgr > 0 and np.isfinite(drugi) else 0.0,
                "punktow": int(len(qx))}

    def dopasuj_po_ruchu(self, px, py, start, kierunek, droga, th_pred, ziarno=0):
        """Dopasowanie po przejechaniu odcinka: okno obejmuje caly odcinek od miejsca startu (robot mogl
        utknac i nie ruszyc sie wcale) do troche za przewidywanym koncem; w razie slabej zgodnosci druga
        proba w szerokim oknie wokol przewidywanego konca. Zwraca lepsze z dopasowan."""
        ex, ey = math.cos(kierunek), math.sin(kierunek)
        przewid = (start[0] + droga * ex, start[1] + droga * ey, th_pred)
        a0, a1 = -0.12, droga + 0.25
        srodek = (start[0] + 0.5 * (a0 + a1) * ex, start[1] + 0.5 * (a0 + a1) * ey)
        okno = (0.5 * (a1 - a0), 0.20) + ZGRUBNE[2:]
        tol = dict(s_wzdl=0.25 * droga + 0.05, s_pop=0.08 + 0.1 * droga)
        dop = self.dopasuj(px, py, przewid, kierunek, okno=okno, srodek=srodek, ziarno=ziarno, **tol)
        dop["przewid"] = przewid
        if dop["zgodnosc"] < DOBRA_ZGODNOSC:
            d2 = self.dopasuj(px, py, przewid, kierunek, okno=SZEROKIE, ziarno=ziarno, **tol)
            d2["przewid"] = przewid
            if d2["zgodnosc"] > dop["zgodnosc"]:
                dop = d2
        return dop

    def zgodnosc(self, poza, qx, qy):
        """Ulamek punktow skanu lezacych w znanej czesci mapy, ktore sa blizej niz ok. 3 cm od punktu mapy.
        Punkty w nieznanej czesci mapy (nowy fragment pomieszczenia) nie obnizaja zgodnosci."""
        wx, wy = do_ukladu_mapy(poza, qx, qy)
        iy, ix = self.komorka(wx, wy)
        ok = self.w_mapie(iy, ix)
        znane = np.zeros(len(wx), dtype=bool)
        znane[ok] = self.obserwowane[iy[ok], ix[ok]]
        if znane.sum() < 10:
            return 0.0
        return float(np.mean(self.ostre.wartosc(wx[znane], wy[znane]) > PROG_PUNKTU))
