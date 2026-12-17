"""Prototyp: proste scian, narozniki i wymiary z chmury punktow (podstawa klikanego mierzenia).

Wejscie: chmura punktow p (N x 2) w metrach, po przerzedzeniu do 1 cm i usunieciu szumu
(tak jak w czysta_mapa.py). Wyjscie: kierunek pokoju, proste scian z odcinkami widocznymi w chmurze,
narozniki (potwierdzone i szacowane) oraz odleglosci miedzy rownoleglymi scianami.
"""
import math
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial import cKDTree

# --- parametry (prototyp; wartosci jak w czysta_mapa.py tam, gdzie sie da) ---
TOL = 0.025             # [m] punkt nalezy do prostej, gdy lezy blizej
MIN_PKT = 14            # punktow na prostej (1 punkt = ok. 1 cm sciany)
MIN_DL = 0.30           # [m] laczna dlugosc widocznych odcinkow prostej
PRZERWA = 0.15          # [m] przerwa dzielaca prosta na osobne widoczne odcinki
SZER_KATA = 1.5         # [stopnie] o ile prosta moze odbiegac od kierunku pokoju (dryf zyroskopu)
TOL_USUN = 0.045        # [m] z puli usuwamy punkty w tym pasie wokol prostej (chmura sciany ma kilka cm grubosci)
MIN_ODC = 0.15          # [m] najdluzszy widoczny odcinek prostej, zeby w ogole ja rozwazac
DLUGA = 0.30            # [m] od tylu prosta jest 'dluga' sciana; krotsza (schodek) musi sie konczyc narozniami na obu koncach
SKLEJ = 0.07            # [m] narozniki blizsze niz tyle uznajemy za jeden
KROK_KATA = 0.25        # [stopnie]
KROK_RHO = 0.02         # [m]
R_POTW = 0.12           # [m] narozniki potwierdzone: oba odcinki konczą sie najwyzej tyle od przeciecia
R_SZAC = 1.00           # [m] narozniki szacowane (zasloniete meblem): do tylu od przeciecia
MIN_KAT = 60.0          # [stopnie] proste bardziej rownolegle nie tworza naroznika


@dataclass
class Linia:
    c: np.ndarray                 # punkt na prostej (srodek chmury sciany)
    k: np.ndarray                 # kierunek jednostkowy
    n: np.ndarray                 # normalna jednostkowa
    rodzina: int                  # 0 albo 1 (dwa wzajemnie prostopadle kierunki pokoju)
    odcinki: list = field(default_factory=list)   # [(s0, s1, liczba punktow)] wzdluz k, widoczne w chmurze
    punkty: np.ndarray = None
    rms: float = 0.0

    @property
    def dlugosc(self):
        return sum(s1 - s0 for s0, s1, _ in self.odcinki)

    def punkt(self, s):
        return self.c + s * self.k

    def s_od(self, x):
        return float((x - self.c) @ self.k)

    def odl_od(self, x):
        return float((x - self.c) @ self.n)


def kierunek_pokoju(p, r=0.07, min_sasiadow=8):
    """Kierunek normalnych scian modulo 90 stopni [rad] i sila tego kierunku (0..1)."""
    drzewo = cKDTree(p)
    sasiedzi = drzewo.query_ball_point(p, r)
    z, wsum = 0j, 0.0
    for idx in sasiedzi:
        if len(idx) < min_sasiadow:
            continue
        q = p[idx] - p[idx].mean(axis=0)
        w, v = np.linalg.eigh(q.T @ q / len(idx))
        lin = 1.0 - w[0] / max(w[1], 1e-12)
        if lin < 0.9:
            continue
        phi = math.atan2(v[1, 0], v[0, 0])
        z += lin * np.exp(4j * phi)
        wsum += lin
    if wsum == 0:
        return 0.0, 0.0
    return float(np.angle(z) / 4.0), float(abs(z) / wsum)


def _hough(p, nu, szer=SZER_KATA, krok_kata=KROK_KATA):
    katy = nu + np.radians(np.arange(-szer, szer + 1e-9, krok_kata))
    rho = p[:, :1] * np.cos(katy)[None, :] + p[:, 1:2] * np.sin(katy)[None, :]
    r0 = rho.min()
    ir = np.floor((rho - r0) / KROK_RHO).astype(np.int64)
    nr = int(ir.max()) + 1
    licz = np.bincount((np.arange(len(katy))[None, :] * nr + ir).ravel(), minlength=len(katy) * nr)
    # wygladzenie: komorka + dwie sasiednie w rho (prosta miedzy komorkami)
    licz2 = licz.reshape(len(katy), nr)
    gl = licz2 + np.roll(licz2, 1, axis=1) + np.roll(licz2, -1, axis=1)
    it, irho = divmod(int(np.argmax(gl)), nr)
    return float(gl[it, irho]), float(katy[it]), float(r0 + (irho + 0.5) * KROK_RHO)


def _tls(q):
    c = q.mean(axis=0)
    _, _, vt = np.linalg.svd(q - c, full_matrices=False)
    k, n = vt[0], vt[1]
    if k[0] < 0 or (abs(k[0]) < 1e-9 and k[1] < 0):
        k, n = -k, -n
    return c, k, n, float(np.sqrt(np.mean(((q - c) @ n) ** 2)))


MIN_ODC_DL = 0.12       # [m] widoczny odcinek prostej krotszy niz to to przypadkowe punkty (np. przekrzyzowana sciana)
MIN_ODC_PKT = 10


def _odcinki(linia, przerwa=PRZERWA):
    """Widoczne odcinki prostej (ciagle fragmenty chmury); przy okazji odrzuca z linia.punkty garstki
    punktow lezace przypadkiem w pasie prostej, np. tam, gdzie przecina ja inna sciana."""
    s_all = (linia.punkty - linia.c) @ linia.k
    kol = np.argsort(s_all)
    s = s_all[kol]
    ciecia = np.flatnonzero(np.diff(s) > przerwa) + 1
    wynik, zostaw = [], []
    for idx in np.split(np.arange(len(s)), ciecia):
        if len(idx) >= MIN_ODC_PKT and s[idx[-1]] - s[idx[0]] >= MIN_ODC_DL:
            wynik.append((float(s[idx[0]]), float(s[idx[-1]]), int(len(idx))))
            zostaw.append(kol[idx])
    if zostaw:
        linia.punkty = linia.punkty[np.concatenate(zostaw)]
    return wynik


def znajdz_linie(p, nu0, max_linii=60):
    """Sekwencyjna transformata Hougha ograniczona do dwoch prostopadlych kierunkow pokoju (+-SZER_KATA)."""
    reszta = p.copy()
    linie = []
    for _ in range(max_linii):
        if len(reszta) < MIN_PKT:
            break
        najlepsza = None
        for rodz in (0, 1):
            h, th, rho = _hough(reszta, nu0 + rodz * math.pi / 2)
            if najlepsza is None or h > najlepsza[0]:
                najlepsza = (h, th, rho, rodz)
        h, th, rho, rodz = najlepsza
        n0 = np.array([math.cos(th), math.sin(th)])
        przy = np.abs(reszta @ n0 - rho) < TOL
        if przy.sum() < MIN_PKT:
            break
        c, k, n, rms = _tls(reszta[przy])
        przy = np.abs((reszta - c) @ n) < TOL            # po dopasowaniu MNK jeszcze raz
        if przy.sum() < MIN_PKT:
            break
        c, k, n, rms = _tls(reszta[przy])
        lin = Linia(c=c, k=k, n=n, rodzina=rodz, punkty=reszta[przy], rms=rms)
        lin.odcinki = _odcinki(lin)
        reszta = reszta[np.abs((reszta - c) @ n) >= TOL_USUN]
        if lin.odcinki and lin.dlugosc >= MIN_DL and max(s1 - s0 for s0, s1, _ in lin.odcinki) >= MIN_ODC:
            linie.append(lin)
    return linie, reszta


def scal_wspolliniowe(linie, kat_max=2.0, odl_max=0.035, przerwa_max=2.0):
    """Proste tej samej sciany rozdzielone przerwa (drzwi, okno, szafa) lacza sie w jedna."""
    zmiana = True
    while zmiana:
        zmiana = False
        for i in range(len(linie)):
            for j in range(i + 1, len(linie)):
                a, b = linie[i], linie[j]
                if a.rodzina != b.rodzina:
                    continue
                kat = math.degrees(math.acos(min(1.0, abs(float(a.k @ b.k)))))
                if kat > kat_max:
                    continue
                if abs(b.odl_od(b.c)) < 1e9 and abs(float((b.c - a.c) @ a.n)) > odl_max:
                    continue
                sa = [a.s_od(b.punkt(s)) for s in (b.odcinki[0][0], b.odcinki[-1][1])]
                # przerwa miedzy odcinkami po rzucie na a
                a0, a1 = a.odcinki[0][0], a.odcinki[-1][1]
                przerwa = max(min(sa) - a1, a0 - max(sa))
                if przerwa > przerwa_max:
                    continue
                q = np.vstack([a.punkty, b.punkty])
                c, k, n, rms = _tls(q)
                nowa = Linia(c=c, k=k, n=n, rodzina=a.rodzina, punkty=q, rms=rms)
                nowa.odcinki = _odcinki(nowa)
                linie[i] = nowa
                del linie[j]
                zmiana = True
                break
            if zmiana:
                break
    return linie


def _odl_do_odcinkow(linia, s):
    """Odleglosc [m] wzdluz prostej od parametru s do najblizszego widocznego odcinka (0, gdy w srodku)."""
    best = 1e9
    for s0, s1, _ in linia.odcinki:
        if s0 <= s <= s1:
            return 0.0
        best = min(best, abs(s - s0), abs(s - s1))
    return best


def _poza_odcinkiem(linia, s, zapas):
    """True, gdy s lezy w glebi widocznego odcinka (dalej niz zapas od jego konca): prosta biegnie przez s."""
    for s0, s1, _ in linia.odcinki:
        if s0 + zapas < s < s1 - zapas:
            return False
    return True


def przeciecie(a, b):
    det = a.k[0] * (-b.k[1]) - a.k[1] * (-b.k[0])
    d = b.c - a.c
    t = (d[0] * (-b.k[1]) - d[1] * (-b.k[0])) / det
    return a.c + t * a.k


def narozniki(linie, p, wolne=None, r_potw=R_POTW, r_szac=R_SZAC):
    """Narozniki jako przeciecia dwoch prostych, z dowodem w chmurze: w odleglosci najwyzej r_potw od przeciecia
    leza punkty obu scian (blizej niz r_potw od naroznika jest najblizszy punkt kazdej z prostych).
    `wolne(x)` -> True, gdy punkt lezy w obserwowanej wolnej przestrzeni (tam naroznika nie ma)."""
    drzewa = [cKDTree(l.punkty) for l in linie]
    wynik = []
    for i in range(len(linie)):
        for j in range(i + 1, len(linie)):
            a, b = linie[i], linie[j]
            kat = math.degrees(math.acos(min(1.0, abs(float(a.k @ b.k)))))
            if kat < MIN_KAT:
                continue
            x = przeciecie(a, b)
            da, db = float(drzewa[i].query(x)[0]), float(drzewa[j].query(x)[0])
            if max(da, db) > r_potw:
                continue
            sa, sb = a.s_od(x), b.s_od(x)
            # krzyzowanie sie dwoch scian w glebi obu odcinkow to nie naroznik
            if not _poza_odcinkiem(a, sa, 0.08) and not _poza_odcinkiem(b, sb, 0.08):
                continue
            if wolne is not None and wolne(x):
                continue
            wynik.append({"i": i, "j": j, "x": x, "kat": kat, "typ": "potwierdzony", "da": da, "db": db})
    return wynik


def odleglosc_rownoleglych(a, b):
    """Odleglosc miedzy prawie rownoleglymi prostymi mierzona w srodku wspolnego zakresu; None, gdy nie zachodza."""
    kat = math.degrees(math.acos(min(1.0, abs(float(a.k @ b.k)))))
    if kat > 8.0:
        return None
    k = a.k
    sa = sorted(float((a.punkt(s) - a.c) @ k) for s in (a.odcinki[0][0], a.odcinki[-1][1]))
    sb = sorted(float((b.punkt(s) - a.c) @ k) for s in (b.odcinki[0][0], b.odcinki[-1][1]))
    lo, hi = max(sa[0], sb[0]), min(sa[1], sb[1])
    if hi - lo < 0.2:
        return None
    s_mid = 0.5 * (lo + hi)
    pa = a.c + s_mid * k
    return abs(float((pa - b.c) @ b.n)), pa


def scal_wspolliniowe(linie, kat_max=1.5, odl_max=0.04, przerwa_max=2.5):
    """Proste tej samej sciany (ta sama rodzina, ta sama odleglosc od siebie przy koncach odcinkow), rozdzielone
    przerwa (drzwi, okno, szafa), lacza sie w jedna prosta dopasowana MNK do wszystkich punktow."""
    zmiana = True
    while zmiana:
        zmiana = False
        for i in range(len(linie)):
            for j in range(i + 1, len(linie)):
                a, b = linie[i], linie[j]
                if a.rodzina != b.rodzina:
                    continue
                if math.degrees(math.acos(min(1.0, abs(float(a.k @ b.k))))) > kat_max:
                    continue
                konce_b = [b.punkt(b.odcinki[0][0]), b.punkt(b.odcinki[-1][1])]
                konce_a = [a.punkt(a.odcinki[0][0]), a.punkt(a.odcinki[-1][1])]
                if max(abs(a.odl_od(x)) for x in konce_b) > odl_max and max(abs(b.odl_od(x)) for x in konce_a) > odl_max:
                    continue
                sb = [a.s_od(x) for x in konce_b]
                a0, a1 = a.odcinki[0][0], a.odcinki[-1][1]
                if max(min(sb) - a1, a0 - max(sb)) > przerwa_max:
                    continue
                q = np.vstack([a.punkty, b.punkty])
                c, k, n, rms = _tls(q)
                nowa = Linia(c=c, k=k, n=n, rodzina=a.rodzina, punkty=q, rms=rms)
                nowa.odcinki = _odcinki(nowa)
                linie[i] = nowa
                del linie[j]
                zmiana = True
                break
            if zmiana:
                break
    return linie


def sklej_narozniki(nar, linie, odl=SKLEJ):
    """Narozniki bliskie sobie (te same dwie sciany widziane jako kilka prostych) -> jeden: srednia polozen."""
    grupy = []
    for nz in sorted(nar, key=lambda z: -min(linie[z["i"]].dlugosc, linie[z["j"]].dlugosc)):
        for g in grupy:
            if float(np.hypot(*(g[0]["x"] - nz["x"]))) < odl:
                g.append(nz)
                break
        else:
            grupy.append([nz])
    wynik = []
    for g in grupy:
        x = np.mean([z["x"] for z in g], axis=0)
        glowny = g[0]
        wynik.append({**glowny, "x": x, "ile": len(g)})
    return wynik


def narozniki_ze_schodkami(linie, p, wolne=None):
    """Narozniki z regula zamkniecia: krotka prosta (najdluzszy odcinek < DLUGA) zostaje tylko wtedy, gdy ma
    narozniki z innymi (nie krotkimi) prostymi przy obu koncach widocznego odcinka. Odrzuca krawedzie mebli
    i resztki ghost-linii, zachowuje schodki sciany (futryny, wneki)."""
    wszystkie = narozniki(linie, p, wolne=wolne)
    def dluga(l):
        return max(s1 - s0 for s0, s1, _ in l.odcinki) >= DLUGA
    zostaja = []
    for idx, l in enumerate(linie):
        if dluga(l):
            zostaja.append(idx)
            continue
        s0 = min(o[0] for o in l.odcinki)
        s1 = max(o[1] for o in l.odcinki)
        konce = [False, False]
        for z in wszystkie:
            if idx not in (z["i"], z["j"]):
                continue
            inny = z["j"] if z["i"] == idx else z["i"]
            if not dluga(linie[inny]):
                continue
            s = l.s_od(z["x"])
            if abs(s - s0) <= 0.12:
                konce[0] = True
            if abs(s - s1) <= 0.12:
                konce[1] = True
        if all(konce):
            zostaja.append(idx)
    zostaja = set(zostaja)
    return [z for z in wszystkie if z["i"] in zostaja and z["j"] in zostaja], zostaja
