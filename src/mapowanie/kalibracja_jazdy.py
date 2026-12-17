"""Kalibracja jazdy na podlozu, na ktorym robot bedzie jezdzil: jazda probna do przodu i do tylu, pomiar
skretu zyroskopem i wyrownanie mocy lewej i prawej strony, powtarzane do prawie zerowego skretu.

Po co: robot nie ma enkoderow. W trakcie odcinka kurs trzyma regulator P (eksploracja.jedz). Gdy kola jednej
strony sa slabsze, robot sam z siebie skreca, a regulator P zostawia wtedy staly blad kursu (skret podzielony
przez wzmocnienie petli). Robot jedzie wiec lekko ukosnie, a kolejne korekty kursu w miejscu zajmuja czas.
Opory kol zaleza od podloza (dywan, plytki, wykladzina), a silniki TT pracuja w kazdym kierunku troche
inaczej, wiec kalibracja odbywa sie na miejscu i osobno dla jazdy do przodu i do tylu.

Przebieg (robot stoi na podlozu do mapowania, ok. 0,5 m wolnego miejsca z przodu i z tylu):
  1. Robot stoi T_OFFSETU s: offset zyroskopu.
  2. Para przejazdow: T_JAZDY s do przodu bez regulatora kursu, postoj, tyle samo do tylu (robot wraca
     w poblize startu). Predkosc obrotu w przejezdzie to nachylenie prostej dopasowanej metoda najmniejszych
     kwadratow do kursu z zyroskopu po rozpedzeniu (od T_ROZRUCH s).
  3. Nowy balans: b <- b - w / G. G to zmiana predkosci obrotu na jednostke balansu: na poczatku z modelu
     napedu (G_MODEL * moc, poprawka razy TLUMIENIE), potem z dwoch ostatnich par (metoda siecznych), jesli
     wynik jest wiarygodny.
  4. Koniec, gdy |w| < PROG_OBROTU w obu kierunkach, najpozniej po MAX_PAR parach. Gdy progu nie osiagnieto,
     zostaje balans z najmniejszym zmierzonym skretem (osobno dla kazdego kierunku).
Wynik trafia do robot.Naped.balans: lewe kola dostaja moc * (1 + b), prawe moc * (1 - b), tylko przy jezdzie
wzdluz osi przod-tyl. Jazdy w bok i po skosie kalibracja nie zmienia (nie byla mierzona).
Zyroskop mierzy tylko obrot. Przesuniecia w bok bez obrotu (poslizg rolek Mecanum) nie widzi; ten blad
poprawia dopasowanie skanow na postoju.

Bezpieczenstwo jak w jezdzie eksploracji: przed przejazdem lidar musi widziec wolna droge, w trakcie jazdy
pilnuje pasa przed robotem, a skret wiekszy niz MAX_SKRETU zatrzymuje robota.
"""
import math

import numpy as np

import robot

T_OFFSETU = 1.5         # [s] postoj na pomiar offsetu zyroskopu przed pierwszym przejazdem
T_JAZDY = 1.3           # [s] jeden przejazd (ok. 0,3 m przy mocy 0,5)
T_ROZRUCH = 0.4         # [s] poczatek przejazdu (rozpedzanie) nie wchodzi do pomiaru skretu
SPOKOJ_KAL = 0.4        # [s] postoj po przejezdzie (robot przestaje sie toczyc)
PROG_OBROTU = 0.3       # [st./s] skret ponizej tego = prawie zerowy (0,4 st. na przejazd 1,3 s)
MAX_PAR = 6             # najwiecej par przejazdow przod-tyl
G_MODEL = 220.0         # [st./s na jednostke balansu i jednostke mocy] z modelu napedu (symulator: 0,30 m/s
                        # przy mocy 0,5, 360 st. w 3,8 s); prawdziwe G wyznacza metoda siecznych
TLUMIENIE = 0.5         # czesc poprawki stosowana, dopoki G pochodzi z modelu (prawdziwe G moze byc kilka razy wieksze)
MAX_BALANS = 0.20       # najwieksza korekta mocy jednej strony
MIN_ZMIANA = 0.003      # mniejsza zmiana balansu miedzy parami nie wystarcza do oceny G
ZAKRES_G = (0.2, 10.0)  # G z siecznych przyjmujemy, gdy ma znak modelu i miesci sie w tylu modelach
MAX_SKRETU = 15.0       # [st.] wiekszy skret w przejezdzie = stop; pomiar z krotszego przejazdu jest wazny
ZAPAS_DROGI = 0.15      # [m] tyle wolnego miejsca ponad przewidywana droge przejazdu
PROG_POWROTU = 2.0      # [st.] po parze kurs rozni sie od startu bardziej = obrot z powrotem
KIERUNKI = {"przod": (1.0, 0.0), "tyl": (-1.0, math.pi)}     # znak mocy, kierunek w ukladzie robota [rad]
POMIAR_WAZNY = ("czas", "skret")


def nachylenie(t, kurs, od=T_ROZRUCH):
    """Predkosc obrotu [st./s]: nachylenie prostej dopasowanej do (t, kurs) dla t >= od; nan przy malej liczbie
    probek."""
    t, kurs = np.asarray(t, float), np.asarray(kurs, float)
    m = t >= od
    if m.sum() < 10 or np.ptp(t[m]) < 0.2:
        return float("nan")
    return float(np.polyfit(t[m], kurs[m], 1)[0])


def nowy_balans(b, w, g, tlumienie=TLUMIENIE):
    """Balans po poprawce b - tlumienie * w / g, ograniczony do +-MAX_BALANS."""
    return float(np.clip(b - tlumienie * w / g, -MAX_BALANS, MAX_BALANS))


def sieczna(poprz, b, w, g_model):
    """G z dwoch prob (poprz = (b, w) z poprzedniej pary). None, gdy zmiana balansu za mala albo wynik
    niewiarygodny (inny znak niz model albo poza ZAKRES_G)."""
    if poprz is None or abs(b - poprz[0]) < MIN_ZMIANA or not (np.isfinite(w) and np.isfinite(poprz[1])):
        return None
    g = (w - poprz[1]) / (b - poprz[0])
    if g * g_model <= 0 or not (ZAKRES_G[0] <= abs(g / g_model) <= ZAKRES_G[1]):
        return None
    return g


def przejazd(eks, kier, moc, rozped):
    """Jeden przejazd T_JAZDY s do przodu albo do tylu bez regulatora kursu. Zwraca slownik: powod zatrzymania
    ('czas' = caly przejazd, 'skret' = stop po skrecie o MAX_SKRETU; w obu pomiar jest wazny), w [st./s],
    skret [st.], czas [s]."""
    naped, zyro, lidar = eks.naped, eks.zyro, eks.lidar
    znak, beta = KIERUNKI[kier]
    v = eks.v[kier]
    if eks.droga_zajeta(beta, v * T_JAZDY + ZAPAS_DROGI):
        return {"powod": "za malo miejsca", "w": float("nan"), "skret": 0.0, "czas": 0.0}
    eks.czekaj_na_lidar()
    zyro.ustaw_postoj(False)
    t_s, kursy = [], []
    powod = None
    t0 = robot.czas()
    kurs0 = zyro.kurs()
    try:
        while True:
            eks.sprawdz_temp()
            t = robot.czas()
            el = t - t0
            if el >= T_JAZDY:
                powod = "czas"
            elif not lidar.swiezy():
                powod = f"lidar ({lidar.blad or 'brak danych'})"
            elif not zyro.swiezy():
                powod = f"zyroskop ({zyro.blad or 'brak danych'})"
            kurs = zyro.kurs()
            t_s.append(el)
            kursy.append(kurs)
            if powod is None and abs(kurs - kurs0) > MAX_SKRETU:
                powod = "skret"
            if powod is None and eks.droga_zajeta(beta, None, t0, v):
                powod = "przeszkoda na drodze"
            if powod:
                break
            naped.ustaw(znak, 0.0, 0.0, moc * (0.4 + 0.6 * min(1.0, el / rozped)))
            robot.czekaj(0.01)
    finally:
        naped.stop()
    zyro.ustaw_postoj(True)
    robot.czekaj(SPOKOJ_KAL)
    w = nachylenie(t_s, kursy)
    skret = float(kursy[-1] - kursy[0])
    if not np.isfinite(w) and powod == "skret" and t_s[-1] > 0.1:
        w = skret / t_s[-1]         # skret jeszcze w trakcie rozpedzania: srednia (zanizona, wiec poprawka ostrozna)
    return {"powod": powod, "w": w, "skret": skret, "czas": t_s[-1]}


def kalibruj(eks, moc, rozped, wypisz=print):
    """Kalibracja jazdy (opis na poczatku pliku). eks: Eksploracja albo obiekt z tymi samymi polami (naped,
    zyro, lidar, v) i metodami (droga_zajeta, czekaj_na_lidar, sprawdz_temp, obroc). Ustawia eks.naped.balans
    i zwraca opis do info.json."""
    naped, zyro = eks.naped, eks.zyro
    g_model = G_MODEL * moc
    g = {"przod": -g_model, "tyl": g_model}      # wiecej mocy lewym kolom: do przodu skret w prawo, do tylu w lewo
    poprz = {"przod": None, "tyl": None}
    z_siecznych = {"przod": False, "tyl": False}
    najl = {k: (float("inf"), naped.balans[k]) for k in KIERUNKI}
    opis = {"balans_poczatkowy": dict(naped.balans), "prog_st_s": PROG_OBROTU, "pary": []}
    naped.stop()
    zyro.ustaw_postoj(True)
    zyro.kalibruj(T_OFFSETU)
    kurs_startu = zyro.kurs()
    wypisz(f"Kalibracja jazdy: przejazdy {T_JAZDY:.1f} s do przodu i do tylu, az skret bedzie ponizej "
           f"{PROG_OBROTU} st./s (najwyzej {MAX_PAR} par)...")
    status = f"nie osiagnieto progu w {MAX_PAR} parach"
    for nr in range(1, MAX_PAR + 1):
        bal = dict(naped.balans)
        wyn = {}
        for kier in KIERUNKI:
            wyn[kier] = przejazd(eks, kier, moc, rozped)
            if wyn[kier]["powod"] not in POMIAR_WAZNY:
                break
        para = {"nr": nr, **{f"balans_{k}": round(bal[k], 4) for k in KIERUNKI}}
        for k, r in wyn.items():
            para.update({f"w_{k}_st_s": round(r["w"], 3) if np.isfinite(r["w"]) else None,
                         f"skret_{k}_st": round(r["skret"], 2), f"powod_{k}": r["powod"]})
        opis["pary"].append(para)
        przerwane = next((f"{k}: {r['powod']}" for k, r in wyn.items() if r["powod"] not in POMIAR_WAZNY), None)
        if przerwane or not all(np.isfinite(wyn[k]["w"]) for k in KIERUNKI):
            status = f"przerwana ({przerwane or 'za malo odczytow zyroskopu'})"
            break
        w = {k: wyn[k]["w"] for k in KIERUNKI}
        wypisz(f"  para {nr}: balans przod {bal['przod']:+.3f}, tyl {bal['tyl']:+.3f} -> skret przod "
               f"{w['przod']:+.2f} st./s, tyl {w['tyl']:+.2f} st./s")
        for k in KIERUNKI:
            if abs(w[k]) < najl[k][0]:
                najl[k] = (abs(w[k]), bal[k])
        if all(abs(w[k]) < PROG_OBROTU for k in KIERUNKI):
            status = "skret ponizej progu"
            break
        for k in KIERUNKI:
            gs = sieczna(poprz[k], bal[k], w[k], g[k])
            if gs is not None:
                g[k], z_siecznych[k] = gs, True
            poprz[k] = (bal[k], w[k])
            if abs(w[k]) >= PROG_OBROTU:
                naped.balans[k] = nowy_balans(bal[k], w[k], g[k], 1.0 if z_siecznych[k] else TLUMIENIE)
        dk = zyro.kurs() - kurs_startu
        if abs(dk) > PROG_POWROTU:
            eks.obroc(-dk)
    if status != "skret ponizej progu":
        for k in KIERUNKI:          # najmniejszy zmierzony skret (przy przerwaniu: z udanych par albo poczatkowy)
            naped.balans[k] = najl[k][1]
    dk = zyro.kurs() - kurs_startu
    if abs(dk) > PROG_POWROTU:
        eks.obroc(-dk)
    opis.update(status=status, balans={k: round(v, 4) for k, v in naped.balans.items()},
                g_st_s={k: round(v, 1) for k, v in g.items()},
                skret_najmniejszy_st_s={k: (round(v[0], 3) if np.isfinite(v[0]) else None) for k, v in najl.items()})
    wypisz(f"Kalibracja jazdy: {status}; balans przod {naped.balans['przod']:+.3f}, tyl {naped.balans['tyl']:+.3f}.")
    return opis
