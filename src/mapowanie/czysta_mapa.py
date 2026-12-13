"""Czysta mapa pomieszczenia z przejazdu: sciany jako odcinki z dlugosciami, katy w naroznikach,
nozki mebli i inne obiekty. Punkty bierze z mapa_przejazdu.chmura() (po dopasowaniu skanow).

Uzycie (z folderu src):
    uv run python mapowanie/czysta_mapa.py                      # najnowszy przejazd z folderu dane/
    uv run python mapowanie/czysta_mapa.py dane/przejazd_XXXX    # wskazany przejazd
Wynik: mapa_czysta.png i mapa_czysta.json w folderze przejazdu.

Jak to dziala:
  1. Punkty sa przerzedzane do jednego na 1 cm (wiele obrotow widzi to samo miejsce), a pojedyncze
     punkty bez sasiadow sa odrzucane jako szum.
  2. Sciany: transformata Hougha wskazuje prosta, przy ktorej lezy najwiecej punktow; punkty blizej niz
     2,5 cm od niej dzielone sa na ciagle odcinki (przerwa > 15 cm dzieli), a kazdy odcinek dostaje prosta
     dopasowana metoda najmniejszych kwadratow. Powtarzane, az zostana tylko krotkie fragmenty.
  3. Narozniki: dwa odcinki, ktorych przedluzenia przecinaja sie najwyzej 20 cm od ich koncow. Kat to kat
     miedzy odcinkami w punkcie przeciecia; konce odcinkow sa dociagane do naroznika (w samym narozniku
     lidar ma malo punktow, a dlugosc sciany mierzy sie od naroznika).
  4. Nozki: pozostale punkty grupowane wedlug sasiedztwa (komorki 2 cm). Grupa mniejsza niz 12 cm to
     nozka, wieksza to inny obiekt.
Dlugosci dotycza widocznych fragmentow scian; tam, gdzie lidar nie zagladal, sciana moze byc dluzsza.
"""
import json
import math
import sys
from itertools import combinations
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from mapa_przejazdu import FOLDER_DANYCH, _obrys_robota, chmura  # noqa: E402

SIATKA = 0.01           # [m] przerzedzenie punktow
SZUM_KOMORKA = 0.02     # [m] komorka do liczenia sasiadow
SZUM_MIN = 3            # punkt zostaje, gdy w otoczeniu 3x3 komorek sa co najmniej 3 punkty
KROK_KATA = 0.5         # [stopnie] transformata Hougha
KROK_RHO = 0.02         # [m]
TOL_SCIANY = 0.025      # [m] maks. odleglosc punktu od prostej sciany
PRZERWA = 0.15          # [m] przerwa dzielaca sciane na osobne odcinki
MIN_DL_SCIANY = 0.30    # [m]
MIN_PKT_SCIANY = 25
MAX_SCIAN = 60
LACZ_KAT = 3.0          # [stopnie] laczenie odcinkow tej samej sciany
LACZ_ODL = 0.03         # [m]
NAROZNIK_ODL = 0.20     # [m] przeciecie przedluzen najwyzej tyle od konca kazdego odcinka
NAROZNIK_MIN_KAT = 20.0  # [stopnie] prawie rownolegle odcinki nie tworza naroznika
SCIANA_MIN = 0.50       # [m] krotsze proste odcinki to krawedzie mebli, futryny itp. (bez opisu)
PRZY_SCIANIE = 0.08     # [m] krotszy rownolegly odcinek tak blisko dluzszego = cos przy scianie
NOZKA_MAX = 0.12        # [m] grupa punktow mniejsza niz tyle = nozka
NOZKA_MIN_PKT = 6
NOZKA_ODSTEP = 0.08     # [m] nozka stoi osobno: blizej niz tyle najwyzej garsc obcych punktow
NOZKA_OD_SCIANY = 0.10  # [m] i nie przy scianie (tam to zwykle resztki punktow sciany)
OBIEKT_MIN_PKT = 15
MIN_DL_LACZNIKA = 0.10  # [m] krotki odcinek, ktory moze byc czescia schodkowego naroznika
MIN_PKT_LACZNIKA = 12   # punktow na takim odcinku (mniej niz przy scianach)
MAX_KROTKICH = 60       # ile krotkich odcinkow szukamy w reszcie punktow
TOL_LACZNIKA = 0.035    # [m] szerokosc pasa punktow dla krotkich odcinkow (szersza niz TOL_SCIANY: kilka obrotow)
LACZNIK_ODL = 0.20      # [m] koniec odcinka lezy najwyzej tyle od konca sciany / nastepnego odcinka lancucha
MAX_OGNIW = 4           # najwyzej tyle krotkich odcinkow w lancuchu laczacym dwie sciany


def przerzedz(u, v):
    p = np.column_stack([u, v])
    _, idx = np.unique(np.rint(p / SIATKA).astype(np.int64), axis=0, return_index=True)
    return p[np.sort(idx)]


def usun_szum(p):
    k = np.floor(p / SZUM_KOMORKA).astype(np.int64)
    k -= k.min(axis=0) - 1
    licz = np.zeros(tuple(k.max(axis=0) + 2), dtype=np.int32)
    np.add.at(licz, (k[:, 0], k[:, 1]), 1)
    sasiedzi = sum(np.roll(np.roll(licz, dx, 0), dy, 1) for dx in (-1, 0, 1) for dy in (-1, 0, 1))
    return p[sasiedzi[k[:, 0], k[:, 1]] >= SZUM_MIN]


def hough(p, katy):
    """Prosta x*cos(th) + y*sin(th) = rho, przy ktorej lezy najwiecej punktow."""
    rho = p[:, :1] * np.cos(katy)[None, :] + p[:, 1:2] * np.sin(katy)[None, :]
    r0 = rho.min()
    ir = np.floor((rho - r0) / KROK_RHO).astype(np.int64)
    nr = int(ir.max()) + 1
    licz = np.bincount((np.arange(len(katy))[None, :] * nr + ir).ravel(), minlength=len(katy) * nr)
    it, irho = divmod(int(np.argmax(licz)), nr)
    return katy[it], r0 + (irho + 0.5) * KROK_RHO


def odcinek(q):
    """Prosta MNK (skladowa glowna) przez punkty q i odcinek miedzy skrajnymi punktami (1 i 99 percentyl)."""
    c = q.mean(axis=0)
    _, _, vt = np.linalg.svd(q - c, full_matrices=False)
    k, n = vt[0], vt[1]
    s = (q - c) @ k
    p1, p2 = c + k * np.percentile(s, 1), c + k * np.percentile(s, 99)
    return {"p1": p1, "p2": p2, "c": c, "k": k, "n": n, "q": q,
            "rms": float(np.sqrt(np.mean(((q - c) @ n) ** 2)))}


def znajdz_sciany(p):
    katy = np.radians(np.arange(0.0, 180.0, KROK_KATA))
    reszta, sciany, krotkie = p.copy(), [], []
    for _ in range(MAX_SCIAN):
        if len(reszta) < MIN_PKT_SCIANY:
            break
        th, rho = hough(reszta, katy)
        n = np.array([math.cos(th), math.sin(th)])
        przy = np.abs(reszta @ n - rho) < TOL_SCIANY
        if przy.sum() < MIN_PKT_SCIANY:
            break
        q = reszta[przy]
        s = q @ np.array([-n[1], n[0]])
        kol = np.argsort(s)
        q, s = q[kol], s[kol]
        for fr in np.split(np.arange(len(s)), np.flatnonzero(np.diff(s) > PRZERWA) + 1):
            if len(fr) >= MIN_PKT_SCIANY and s[fr[-1]] - s[fr[0]] >= MIN_DL_SCIANY:
                sciany.append(odcinek(q[fr]))
            else:
                krotkie.append(q[fr])          # np. nozki lezace przypadkiem na tej prostej
        reszta = reszta[~przy]
    return sciany, np.vstack([reszta] + krotkie) if krotkie else reszta


def znajdz_krotkie(reszta):
    """Krotkie odcinki (MIN_DL_LACZNIKA..MIN_DL_SCIANY, od MIN_PKT_LACZNIKA punktow) z reszty punktow.
    Zwraca (odcinki, punkty, ktorych nie przypisano do odcinka)."""
    katy = np.radians(np.arange(0.0, 180.0, KROK_KATA))
    odcinki, zostalo = [], []
    for _ in range(MAX_KROTKICH):
        if len(reszta) < MIN_PKT_LACZNIKA:
            break
        th, rho = hough(reszta, katy)
        n = np.array([math.cos(th), math.sin(th)])
        przy = np.abs(reszta @ n - rho) < TOL_LACZNIKA
        if przy.sum() < MIN_PKT_LACZNIKA:
            break
        q = reszta[przy]
        s = q @ np.array([-n[1], n[0]])
        kol = np.argsort(s)
        q, s = q[kol], s[kol]
        for fr in np.split(np.arange(len(s)), np.flatnonzero(np.diff(s) > PRZERWA) + 1):
            dl = s[fr[-1]] - s[fr[0]]
            if len(fr) >= MIN_PKT_LACZNIKA and MIN_DL_LACZNIKA <= dl < MIN_DL_SCIANY:
                odcinki.append(odcinek(q[fr]))
            else:
                zostalo.append(q[fr])
        reszta = reszta[~przy]
    zostalo.append(reszta)
    return odcinki, np.vstack(zostalo)


def _blisko(a, b):
    return float(np.hypot(*(a - b))) <= LACZNIK_ODL


def _lancuch(punkt, sciany, i_start, wolne, uzyte, start):
    """Sciezka z punktu `punkt` (koniec sciany i_start) przez nieuzyte krotkie odcinki do konca innej sciany.
    Zwraca liste indeksow odcinkow w `wolne` albo None. Sciany, ktore juz sie stykaja w `start`, nie sa
    laczone (to zwykly naroznik, a nie schodek)."""
    if len(uzyte) >= MAX_OGNIW:
        return None
    for j, k in enumerate(wolne):
        if j in uzyte:
            continue
        for a, b in (("p1", "p2"), ("p2", "p1")):
            if not _blisko(punkt, k[a]):
                continue
            koniec = k[b]
            for m, sc in enumerate(sciany):
                if m == i_start or not (_blisko(koniec, sc["p1"]) or _blisko(koniec, sc["p2"])):
                    continue
                if not (_blisko(start, sciany[m]["p1"]) or _blisko(start, sciany[m]["p2"])):
                    return [j]
            dalej = _lancuch(koniec, sciany, i_start, wolne, uzyte | {j}, start)
            if dalej is not None:
                return [j] + dalej
    return None


def _przyblizony_lacznik(start, odcinki, sciany, i_start):
    """Jeden przyblizony odcinek zamiast lancucha krotkich: od konca sciany `start` do najblizszego konca
    sciany na drugim koncu lancucha. Nie odwzorowuje kazdego uskoku, tylko zamyka naroznik."""
    daleki = max((k[kon] for k in odcinki for kon in ("p1", "p2")),
                 key=lambda x: float(np.hypot(*(x - start))))
    kandydaci = [sc[kon] for m, sc in enumerate(sciany) if m != i_start for kon in ("p1", "p2")]
    koniec = min(kandydaci, key=lambda x: float(np.hypot(*(x - daleki))))
    d = koniec - start
    dl = float(np.hypot(*d))
    k = d / dl if dl > 1e-9 else np.array([1.0, 0.0])
    q = np.vstack([o["q"] for o in odcinki])
    return {"p1": start.copy(), "p2": koniec.copy(), "c": (start + koniec) / 2, "k": k,
            "n": np.array([-k[1], k[0]]), "q": q, "rms": 0.0, "lacznik": True, "przyblizony": True}


def polacz_schodki(sciany, krotkie):
    """Krotkie odcinki tworzace lancuch miedzy dwoma scianami (schodkowy naroznik, uskok sciany) zastepowane
    jednym przyblizonym odcinkiem. Zwraca (sciany, krotkie odcinki, ktore nie weszly w sklad zadnej sciany)."""
    wolne = list(krotkie)
    for i in range(len(sciany)):
        for kon in ("p1", "p2"):
            start = sciany[i][kon]
            sciezka = _lancuch(start, sciany, i, wolne, frozenset(), start)
            if sciezka:
                odcinki = [wolne[j] for j in sciezka]
                sciany.append(_przyblizony_lacznik(start, odcinki, sciany, i))
                wolne = [k for j, k in enumerate(wolne) if j not in set(sciezka)]
    return sciany, wolne


def _kat_kierunkow(a, b):
    return math.degrees(math.acos(min(1.0, abs(float(a["k"] @ b["k"])))))


def polacz(sciany):
    """Laczy odcinki lezace na tej samej prostej (prawie rownolegle, blisko, zachodzace albo z mala przerwa)."""
    zmiana = True
    while zmiana:
        zmiana = False
        for i, j in combinations(range(len(sciany)), 2):
            a, b = sciany[i], sciany[j]
            if _kat_kierunkow(a, b) > LACZ_KAT or abs(float((b["c"] - a["c"]) @ a["n"])) > LACZ_ODL:
                continue
            sa = sorted(float((x - a["c"]) @ a["k"]) for x in (a["p1"], a["p2"]))
            sb = sorted(float((x - a["c"]) @ a["k"]) for x in (b["p1"], b["p2"]))
            if max(sb[0] - sa[1], sa[0] - sb[1]) > PRZERWA:
                continue
            sciany[i] = odcinek(np.vstack([a["q"], b["q"]]))
            del sciany[j]
            zmiana = True
            break
    return sciany


def _przeciecie(a, b):
    det = a["k"][0] * (-b["k"][1]) - a["k"][1] * (-b["k"][0])
    d = b["c"] - a["c"]
    t = (d[0] * (-b["k"][1]) - d[1] * (-b["k"][0])) / det
    return a["c"] + t * a["k"]


def _dlugosc(s):
    return float(np.hypot(*(s["p2"] - s["p1"])))


def _odl_od_odcinka(pt, s):
    d = s["p2"] - s["p1"]
    t = min(1.0, max(0.0, float((pt - s["p1"]) @ d) / float(d @ d)))
    return float(np.hypot(*(s["p1"] + t * d - pt)))


def rodzaje(sciany):
    """'sciana' (>= SCIANA_MIN), 'krotki' (krawedz mebla itp.) albo 'przy scianie' (rownolegly odcinek tuz
    przy dluzszej scianie, np. kaloryfer, listwa albo ten sam mur widziany z drobnym bledem kursu)."""
    for s in sciany:
        s["rodzaj"] = "sciana" if _dlugosc(s) >= SCIANA_MIN or s.get("lacznik") else "krotki"
    for s in sciany:       # krotki odcinek, ktorego oba konce dotykaja innych scian, to uskok lub lacznik naroznika
        if s["rodzaj"] == "krotki" and all(
                any(t is not s and t["rodzaj"] == "sciana" and (_blisko(s[kon], t["p1"]) or _blisko(s[kon], t["p2"]))
                    for t in sciany)
                for kon in ("p1", "p2")):
            s["rodzaj"] = "sciana"
            s["lacznik"] = True
    for a, b in combinations(sciany, 2):
        dl, kr = (a, b) if _dlugosc(a) >= _dlugosc(b) else (b, a)
        if kr.get("lacznik") or _kat_kierunkow(a, b) > LACZ_KAT \
                or abs(float((kr["c"] - dl["c"]) @ dl["n"])) > PRZY_SCIANIE:
            continue
        sd = sorted(float((x - dl["c"]) @ dl["k"]) for x in (dl["p1"], dl["p2"]))
        sk = sorted(float((x - dl["c"]) @ dl["k"]) for x in (kr["p1"], kr["p2"]))
        wspolne = min(sd[1], sk[1]) - max(sd[0], sk[0])
        if wspolne >= 0.5 * (sk[1] - sk[0]):
            kr["rodzaj"] = "przy scianie"
    return sciany


def narozniki(sciany):
    """Narozniki: przeciecia przedluzen odcinkow blisko ich koncow; konce odcinkow dociagane do naroznika."""
    wynik = []
    for i, j in combinations(range(len(sciany)), 2):
        a, b = sciany[i], sciany[j]
        if a["rodzaj"] != "sciana" or b["rodzaj"] != "sciana" or _kat_kierunkow(a, b) < NAROZNIK_MIN_KAT:
            continue
        if a.get("lacznik") or b.get("lacznik"):   # uskok schodka nie jest naroznikiem z katem
            continue
        x = _przeciecie(a, b)
        konce = []
        for sc in (a, b):
            odl = [float(np.hypot(*(x - sc["p1"]))), float(np.hypot(*(x - sc["p2"])))]
            konce.append((min(odl), int(np.argmin(odl))))
        if max(konce[0][0], konce[1][0]) > NAROZNIK_ODL:
            continue
        dalekie = [sc["p2"] if kon[1] == 0 else sc["p1"] for sc, kon in zip((a, b), konce)]
        r1, r2 = dalekie[0] - x, dalekie[1] - x
        kat = math.degrees(math.acos(max(-1.0, min(1.0, float(r1 @ r2 / (np.hypot(*r1) * np.hypot(*r2)))))))
        wynik.append({"sciany": (i, j), "punkt": x, "kat": kat, "konce": (konce[0][1], konce[1][1])})
    for nz in wynik:                                    # dociagniecie koncow do naroznikow
        for idx, koniec in zip(nz["sciany"], nz["konce"]):
            sciany[idx]["p1" if koniec == 0 else "p2"] = nz["punkt"].copy()
    return wynik


def grupy(p, komorka=0.02):
    """Grupy punktow z sasiadujacych komorek (8-sasiedztwo)."""
    if len(p) == 0:
        return []
    k = np.floor(p / komorka).astype(np.int64)
    komorki, odwr = np.unique(k, axis=0, return_inverse=True)
    odwr = odwr.ravel()
    indeks = {tuple(c): i for i, c in enumerate(komorki)}
    rodzic = list(range(len(komorki)))

    def korzen(i):
        while rodzic[i] != i:
            rodzic[i] = rodzic[rodzic[i]]
            i = rodzic[i]
        return i

    for i, (cx, cy) in enumerate(komorki):
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                j = indeks.get((cx + dx, cy + dy))
                if j is not None:
                    a, b = korzen(i), korzen(j)
                    if a != b:
                        rodzic[a] = b
    etykiety = np.array([korzen(i) for i in range(len(komorki))])[odwr]
    return [p[etykiety == e] for e in np.unique(etykiety)]


def _tekst_m(x):
    return f"{x:.2f}".replace(".", ",") + " m"


def rysuj_wymiary(folder, c, sciany, tor):
    """mapa_wymiary.png: cala chmura punktow z liniami wymiarowymi przy scianach (dlugosci z dopasowanych
    odcinkow). Chmura jest nieprzerzedzona i niczego nie przerysowuje; wymiary lezą obok niej."""
    u, v = c["u"], c["v"]
    srodek = np.array([np.median(u), np.median(v)])
    fig, ax = plt.subplots(figsize=(11, 11), constrained_layout=True)
    ax.scatter(u, v, s=0.6, color="0.45", linewidths=0)
    ax.plot(tor[:, 0], tor[:, 1], "--", color="red", lw=0.8, alpha=0.6)
    for s in sciany:
        if s["rodzaj"] != "sciana" or s.get("lacznik"):
            continue
        k = s["k"]
        n = s["n"] if float(((s["p1"] + s["p2"]) / 2 - srodek) @ s["n"]) >= 0 else -s["n"]   # na zewnatrz
        a, b = s["p1"] + 0.22 * n, s["p2"] + 0.22 * n
        ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle="<->", color="tab:blue", lw=1.2,
                                                        shrinkA=0, shrinkB=0))
        for pt in (s["p1"], s["p2"]):                    # linie pomocnicze od konca sciany do linii wymiarowej
            ax.plot([pt[0], pt[0] + 0.26 * n[0]], [pt[1], pt[1] + 0.26 * n[1]], "-", color="tab:blue",
                    lw=0.6, alpha=0.7)
        m = (a + b) / 2 + 0.07 * n
        kat = (math.degrees(math.atan2(k[1], k[0])) + 90) % 180 - 90
        ax.text(*m, _tekst_m(s["dl"]), rotation=kat, ha="center", va="center", fontsize=10,
                color="tab:blue", fontweight="bold", rotation_mode="anchor",
                bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.85))
    ax.set_xlim(u.min() - 0.6, u.max() + 0.6)
    ax.set_ylim(v.min() - 0.6, v.max() + 0.6)
    ax.set_aspect("equal")
    ax.grid(alpha=0.2)
    ax.set_xlabel("w prawo [m]")
    ax.set_ylabel("do przodu [m]")
    ax.set_title(f"Chmura punktów z wymiarami ścian: {folder.name}", fontsize=11)
    png = folder / "mapa_wymiary.png"
    fig.savefig(png, dpi=130)
    plt.close(fig)
    print("Zapisano:", png)
    return png


def zbuduj_czysta_mape(folder, c=None):
    c = chmura(folder) if c is None else c
    folder, ust = Path(c["folder"]), c["ust"]
    p = usun_szum(przerzedz(c["u"], c["v"]))
    sciany, reszta = znajdz_sciany(p)
    sciany = polacz(sciany)
    krotkie, reszta = znajdz_krotkie(reszta)
    sciany, nieuzyte = polacz_schodki(sciany, krotkie)
    if nieuzyte:                                    # niepolaczone krotkie odcinki wracaja do obiektow
        reszta = np.vstack([reszta] + [k["q"] for k in nieuzyte])
    sciany = rodzaje(sciany)
    nar = narozniki(sciany)
    for s in sciany:
        s["dl"] = _dlugosc(s)
    kolejnosc = sorted(range(len(sciany)), key=lambda i: -sciany[i]["dl"])   # numeracja od najdluzszej
    nowy = {stary: i for i, stary in enumerate(kolejnosc)}
    sciany = [sciany[i] for i in kolejnosc]
    for nz in nar:
        nz["sciany"] = (nowy[nz["sciany"][0]], nowy[nz["sciany"][1]])

    nozki, obiekty = [], []
    for g in grupy(reszta):
        lo, hi = g.min(axis=0), g.max(axis=0)
        rozmiar = float(np.hypot(*(hi - lo)))
        srodek = g.mean(axis=0)
        w_poblizu = np.all((p > lo - NOZKA_ODSTEP) & (p < hi + NOZKA_ODSTEP), axis=1).sum() - len(g)
        przy_scianie = any(_odl_od_odcinka(srodek, s) < NOZKA_OD_SCIANY for s in sciany)
        samotna = w_poblizu <= max(3, 0.25 * len(g))
        if rozmiar <= NOZKA_MAX and len(g) >= NOZKA_MIN_PKT and samotna and not przy_scianie:
            nozki.append({"srodek": srodek, "rozmiar": rozmiar})
        elif len(g) >= NOZKA_MIN_PKT:
            obiekty.append({"punkty": g, "srodek": srodek, "rozmiar": rozmiar})

    # ---- rysunek ----
    fig, ax = plt.subplots(figsize=(11, 11), constrained_layout=True)
    for ob in obiekty:
        ax.scatter(ob["punkty"][:, 0], ob["punkty"][:, 1], s=2, color="0.6", linewidths=0)
    tor_u, tor_v = -c["yk"], c["xk"]
    ax.plot(tor_u, tor_v, "--", color="red", lw=1.2, label="tor robota")
    for i, kolor, opis in ((0, "tab:blue", "start"), (-1, "tab:red", "koniec")):
        ou, ov = _obrys_robota(c["xk"][i], c["yk"][i], c["kurs_k"][i], ust)
        ax.plot(ou, ov, "-", color=kolor, lw=1.2, label=f"robot: {opis}")
    srodek_mapy = p.mean(axis=0)
    for s in sciany:
        glowna = s["rodzaj"] == "sciana"
        ax.plot([s["p1"][0], s["p2"][0]], [s["p1"][1], s["p2"][1]], "-", color="black" if glowna else "0.45",
                lw=3 if glowna else 1.5, solid_capstyle="round")
        if not glowna or s.get("lacznik"):      # laczniki naroznikow bez dlugosci (sa przyblizone)
            continue
        m = (s["p1"] + s["p2"]) / 2
        n = s["n"] if float((m - srodek_mapy) @ s["n"]) >= 0 else -s["n"]   # opis po stronie zewnetrznej
        kat_tekstu = (math.degrees(math.atan2(s["k"][1], s["k"][0])) + 90) % 180 - 90
        ax.text(*(m + 0.12 * n), _tekst_m(s["dl"]), rotation=kat_tekstu, ha="center", va="center",
                fontsize=9, color="tab:blue", rotation_mode="anchor")
    for nz in nar:
        ax.plot(*nz["punkt"], "o", color="tab:orange", ms=6)
        a, b = sciany[nz["sciany"][0]], sciany[nz["sciany"][1]]
        kier = (a["c"] - nz["punkt"]) / np.hypot(*(a["c"] - nz["punkt"])) + \
               (b["c"] - nz["punkt"]) / np.hypot(*(b["c"] - nz["punkt"]))
        kier = kier / (np.hypot(*kier) or 1.0)
        ax.text(*(nz["punkt"] + 0.18 * kier), f"{nz['kat']:.1f}°".replace(".", ","), color="tab:orange",
                fontsize=9, ha="center", va="center", fontweight="bold")
    for nz in nozki:
        ax.add_patch(plt.Circle(tuple(nz["srodek"]), 0.03, color="tab:brown"))
    n_glownych = sum(s["rodzaj"] == "sciana" for s in sciany)
    ax.plot([], [], "-", color="black", lw=3, label=f"ściany ({n_glownych})")
    ax.plot([], [], "-", color="0.45", lw=1.5, label=f"krótkie odcinki, przy ścianach ({len(sciany) - n_glownych})")
    ax.plot([], [], "o", color="tab:orange", label=f"narożniki ({len(nar)}) z kątem")
    ax.plot([], [], "o", color="tab:brown", label=f"nóżki ({len(nozki)})")
    if obiekty:
        ax.plot([], [], "o", color="0.6", label=f"inne obiekty ({len(obiekty)})")
    zakres = np.vstack([p, np.column_stack([tor_u, tor_v])])
    ax.set_xlim(zakres[:, 0].min() - 0.4, zakres[:, 0].max() + 0.4)
    ax.set_ylim(zakres[:, 1].min() - 0.4, zakres[:, 1].max() + 0.4)
    ax.set_aspect("equal")
    ax.grid(alpha=0.25)
    ax.set_xlabel("w prawo [m]")
    ax.set_ylabel("do przodu [m]")
    ax.legend(loc="lower left", fontsize=9)
    ax.set_title(f"Czysta mapa: {folder.name}\nściany z długościami, kąty w narożnikach, nóżki mebli", fontsize=11)
    png = folder / "mapa_czysta.png"
    fig.savefig(png, dpi=120)
    plt.close(fig)
    rysuj_wymiary(folder, c, sciany, np.column_stack([tor_u, tor_v]))

    dane = {
        "sciany": [{"nr": i, "rodzaj": s["rodzaj"], "od": [round(float(x), 3) for x in s["p1"]],
                    "do": [round(float(x), 3) for x in s["p2"]], "dlugosc_m": round(s["dl"], 3),
                    "rozrzut_punktow_m": round(s["rms"], 4), "punktow": len(s["q"])}
                   for i, s in enumerate(sciany, start=1)],
        "narozniki": [{"sciany": [nz["sciany"][0] + 1, nz["sciany"][1] + 1],
                       "punkt": [round(float(x), 3) for x in nz["punkt"]], "kat_deg": round(nz["kat"], 1)}
                      for nz in nar],
        "nozki": [{"nr": i, "srodek": [round(float(x), 3) for x in nz["srodek"]], "rozmiar_m": round(nz["rozmiar"], 3)}
                  for i, nz in enumerate(nozki, start=1)],
        "inne_obiekty": [{"srodek": [round(float(x), 3) for x in ob["srodek"]], "rozmiar_m": round(ob["rozmiar"], 3)}
                         for ob in obiekty],
        "uklad": "u w prawo, v do przodu; poczatek w srodku lidaru na starcie przejazdu [m]",
    }
    (folder / "mapa_czysta.json").write_text(json.dumps(dane, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"---- Czysta mapa: {n_glownych} scian, {len(nar)} naroznikow, {len(nozki)} nozek, "
          f"{len(obiekty)} innych obiektow ----")
    for i, s in enumerate(sciany, start=1):
        if s["rodzaj"] == "sciana":
            print(f"  sciana {i}: {s['dl']:.2f} m")
    for nz in nar:
        print(f"  naroznik scian {nz['sciany'][0] + 1} i {nz['sciany'][1] + 1}: {nz['kat']:.1f} st.")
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
    zbuduj_czysta_mape(folder)


if __name__ == "__main__":
    main()
