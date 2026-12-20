"""Eksploracja pomieszczenia: robot sam objezdza pokoj i buduje mape ze wszystkimi scianami i przeszkodami.

Jak to dziala (jedz - stan - skanuj):
  0. Kalibracja jazdy (kalibracja_jazdy.py): przejazdy do przodu i do tylu wyrownuja moc lewej i prawej
     strony, az robot prawie nie skreca (zyroskop). Pomija ja --bez-kalibracji.
  1. Na starcie robot stoi 2 s: kalibracja zyroskopu i pierwszy skan (poczatek ukladu mapy).
  2. Planowanie (planowanie.py): cele to granice (wolne miejsce mapy obok niewidzianego) i przeszkody
     widziane dotad tylko z daleka albo po stycznej. Robot wybiera prosty odcinek (najwyzej 0,6 m, w jednym
     z 8 kierunkow, bez obracania sie) w strone najtanszego celu.
  3. Jazda: zyroskop trzyma kurs, a lidar pilnuje pasa przed robotem; gdy cos w nim stoi, robot staje.
  4. Postoj: robot stoi 0,25 s, potem skanuje 0,8 s (ok. 6 obrotow glowicy). Skan z postoju nie jest
     znieksztalcony ruchem, wiec dopasowanie do mapy (slam.py) daje dokladne polozenie robota. Gdy robot
     prawie sie nie przesunal, choc jechal, utknal na czyms niewidocznym dla lidaru: to miejsce trafia
     do mapy jako przeszkoda.
  5. Skan trafia do mapy i wracamy do punktu 2.
  6. Domykanie pokrycia (planowanie.py, tryb 'domykanie'): dokladnosc jest wazniejsza niz krotka trasa,
     wiec robot dojezdza jeszcze do kazdego miejsca, w ktorym sie miesci, a nie byl blizej niz 0,5 m,
     i oglada z bliska miejsca niepewne (takze granice odrzucone w eksploracji). Na tych postojach
     skanuje dluzej (SKAN_DOKLADNY). Potem robot wraca na start.
Na koniec zapisuje dane do src/dane/eksploracja_RRRRMMDD_GGMMSS/ oraz trzy pliki do analizy:
mapa_zajetosci.png (podglad mapy; siatka zajetosci z legenda z prawej strony i chmura punktow; mapa_eksploracji.py),
siatka.png z siatka.json (punkty pomiarowe; siatka.py) i wymiary.html (strona do zaznaczania
naroznikow i mierzenia scian; wymiary_klik.py). Plik mapa_zajetosci.npz sluzy pozniejszemu
przejazdowi z pomiarem Wi-Fi.

Uruchomienie (z folderu src):
    uv run python mapowanie/eksploracja.py                # eksploracja (Enter = start)
    uv run python mapowanie/eksploracja.py --krokowo      # przed kazdym odcinkiem mapa w znakach i Enter
    uv run python mapowanie/eksploracja.py --help         # wszystkie opcje
Ctrl+C w kazdej chwili zatrzymuje silniki; zebrane dane i tak zostana zapisane, a mapy narysowane.
"""
import argparse
import csv
import json
import math
import signal
from datetime import datetime
from pathlib import Path

import numpy as np

import kalibracja_jazdy
import planowanie as pl
import robot
import slam
from robot import czas, czekaj

# ============================ USTAWIENIA ============================
MOC = 0.5                   # moc jazdy (najbardziej obciazone kolo), jak w testach
MOC_OBROTU = 0.42           # moc przy korekcie kursu w miejscu
MOC_OBROTU_MIN = 0.35       # ... gdy do celu zostalo malo
ROZPED = 0.15               # [s] narastanie mocy na poczatku odcinka (mniej poslizgu kol)
KP_KURSU = 0.012            # [moc na stopien] trzymanie kursu w trakcie jazdy (zyroskop)
MAX_KOREKTY = 0.10          # [moc]
MAX_ODCHYLENIA = 20.0       # [st.] wieksze odchylenie w trakcie odcinka = awaryjny stop
PROG_OBROTU = 3.0           # [st.] wiekszy blad kursu (z dopasowania) = obrot w miejscu przed jazda
SPOKOJ = 0.25               # [s] postoj przed skanem (robot przestaje sie toczyc)
SKAN = 0.8                  # [s] skan na postoju
SKAN_STARTU = 2.0           # [s] skan na starcie (w tym czasie kalibracja zyroskopu)
SKAN_DOKLADNY = 1.6         # [s] skan na postoju przy domykaniu pokrycia (miejsca niepewne)
PREDKOSCI = {"przod": 0.28, "tyl": 0.28, "bok": 0.22, "skos": 0.18}   # [m/s] przy MOC; uczone w trakcie
NARZUT_CZASU = 0.08         # [s] dodatkowy czas odcinka na rozpedzanie
# bezpieczenstwo w trakcie jazdy
MARGINES_BOCZNY = 0.02      # [m] pas wokol obrysu bezpiecznego (+-16 cm), ktory musi byc pusty na drodze
WYPRZEDZENIE = 0.12         # [m] + predkosc * 0.3 s: jak daleko przed robotem sprawdzamy
OKNO_BEZP = 0.30            # [s] punkty lidaru z tylu czasu (ok. 2 obroty glowicy)
MIN_PKT_PRZESZKODY = 2      # tyle punktow na drodze = stop
OBRYS_ZAPAS = 0.02          # [m] punkty tak blisko obrysu robota to odbicia od robota: pomijane
# kontrola postepu
UTKNIECIE = 0.35            # przejechane mniej niz tyle planu i mniej niz 5 cm (przy odcinkach krotszych niz 10 cm:
                            # mniej niz polowa planu) = robot utknal
MAX_UTKNIEC = 3             # tyle razy z rzedu = koniec
MAX_BEZ_POSTEPU = 6         # tyle postojow w kole 0,25 m = porzucenie celu
BLOKADA_PRZY_PUNKCIE = 0.02  # [m] dojazd do punktu: tyle lub mniej przejechane przy stopie przez przeszkode = koniec proby
MAX_POSTOJOW = 400
MAX_POSTOJOW_POWROTU = 80
MAX_POSTOJOW_DOMYKANIA = 250
FAZY = {"granice": "eksploracja", "domykanie": "domykanie", "start": "powrot", "punkt": "dojazd do wezla"}
# powody konca, po ktorych robot jedzie dalej (domykanie, powrot); inne (awaria, zgubione polozenie) = stop
KONCZACE = ("mapa kompletna", "pokrycie domkniete", "do pozostalych", "limit czasu", "zbyt wiele", "brak postepu",
            "limit liczby")
FOLDER_DANYCH = Path(__file__).resolve().parent.parent / "dane"
MAX_TEMP = 75.0             # [st. C] powyzej tego przerywamy (Pi 3 zaczyna zwalniac przy 80)
TEMP_CO = 1.0               # [s] jak czesto czytac temperature procesora
LIDAR_SWIEZY = 0.15         # [s] przed jazda ostatni pomiar lidaru nie moze byc starszy niz tyle
LIDAR_CZEKAJ_MAX = 1.5      # [s] najdluzej czekamy na swiezy pomiar (potem jazda i tak zatrzyma sie przy braku danych)


class PrzegrzanieError(Exception):
    """Temperatura procesora przekroczyla --max-temp: robot zatrzymany, dane zapisywane jak po Ctrl+C."""


def klasa_kierunku(beta):
    """Kierunek jazdy w ukladzie robota [rad] -> klasa do modelu predkosci."""
    k = math.degrees(beta) % 360
    if k < 22.5 or k >= 337.5:
        return "przod"
    if 157.5 <= k < 202.5:
        return "tyl"
    if 67.5 <= k < 112.5 or 247.5 <= k < 292.5:
        return "bok"
    return "skos"


def _przedzial(p, u, lo, hi):
    """Dla q(s) = p - s*u: przedzial s, w ktorym lo <= q <= hi (tablice)."""
    if abs(u) < 1e-9:
        wew = (p >= lo) & (p <= hi)
        return np.where(wew, -np.inf, np.inf), np.where(wew, np.inf, -np.inf)
    s1, s2 = (p - hi) / u, (p - lo) / u
    return np.minimum(s1, s2), np.maximum(s1, s2)


def _wejscie(px, py, ux, uy, prost):
    """Po jakiej drodze s robot jadacy w kierunku u wjedzie prostokatem prost na punkty (s_od, s_do)."""
    a1, b1 = _przedzial(px, ux, prost[0], prost[1])
    a2, b2 = _przedzial(py, uy, prost[2], prost[3])
    return np.maximum(a1, a2), np.minimum(b1, b2)


def punkty_na_drodze(px, py, beta, zasieg, obrys=robot.OBRYS_BEZPIECZNY, margines=MARGINES_BOCZNY):
    """Maska punktow (uklad robota), na ktore robot najedzie w ciagu drogi `zasieg` jadac w kierunku beta.
    Liczy sie obrys z marginesem; punkty w samym obrysie (odbicia od robota) i obok drogi sa pomijane."""
    ux, uy = math.cos(beta), math.sin(beta)
    om = (obrys[0] - margines, obrys[1] + margines, obrys[2] - margines, obrys[3] + margines)
    od_m, do_m = _wejscie(px, py, ux, uy, om)
    od_o, do_o = _wejscie(px, py, ux, uy, obrys)
    w_obrysie = (od_o <= 0) & (do_o >= 0)
    na_marg = (od_m <= do_m) & (od_m > 0) & (od_m <= zasieg)
    na_obrys = (od_o <= do_o) & (od_o > 0) & (od_o <= zasieg)
    return (na_marg | na_obrys) & ~w_obrysie


def poza_obrysem(px, py, zapas=OBRYS_ZAPAS):
    o = robot.OBRYS
    return ~((px >= o[0] - zapas) & (px <= o[1] + zapas) & (py >= o[2] - zapas) & (py <= o[3] + zapas))


class Eksploracja:
    def __init__(self, args, naped, zyro, lidar):
        self.args = args
        self.naped, self.zyro, self.lidar = naped, zyro, lidar
        self.mapa = slam.Mapa(zasieg=args.zasieg)
        self.planer = pl.Planer(self.mapa, kierunki=args.kierunki, margines=args.margines,
                                max_promien=args.max_promien, max_odcinek=args.max_odcinek)
        self.poza = (0.0, 0.0, 0.0)
        self.offset_kursu = 0.0         # [rad] kurs w mapie = kurs zyroskopu + offset (z dopasowania)
        self.v = dict(PREDKOSCI)
        self.n_v = {k: 0 for k in PREDKOSCI}    # ile odcinkow w danym kierunku poprawilo model predkosci
        self.moc_obrotu_min = MOC_OBROTU_MIN
        self.klatki, self.ruchy, self.ster = [], [], []
        self.t_ref = None
        self.wynik = {"powod": "nie wystartowano"}
        self.utkniecia = 0
        self.historia = []
        self._t_temp = -1e9            # kiedy ostatnio czytano temperature
        self.temp_max = None           # najwyzsza zmierzona temperatura procesora [st. C]
        self.czekanie_lidar = []       # ile sekund czekano na swiezy pomiar lidaru przed jazda (gdy dluzej niz 0,05 s)
        self.faza = "skan startowy"

    # ---- pomocnicze ----
    def kurs_mapy(self):
        return math.radians(self.zyro.kurs()) + self.offset_kursu

    def zablokowany(self, beta):
        """Ten sam test co na poczatku jazdy w jedz() (punkty_na_drodze z zasiegiem WYPRZEDZENIE + v*0.3),
        liczony na biezacych pomiarach, zanim robot ruszy. beta w ukladzie robota. True = zabezpieczenie
        zatrzymaloby robota juz na starcie."""
        v = self.v[klasa_kierunku(beta)]
        zasieg = WYPRZEDZENIE + v * 0.3
        _, xp, yp = self.lidar.od_czasu(czas() - OKNO_BEZP)
        return int(punkty_na_drodze(xp, yp, beta, zasieg).sum()) >= MIN_PKT_PRZESZKODY

    def droga_zajeta(self, beta, zasieg=None, t_start=None, v=None):
        """Pilnowanie drogi jak w jedz(): czy na drodze robota (kierunek beta w ukladzie robota, droga zasieg,
        domyslnie WYPRZEDZENIE + v * 0,3 s) leza co najmniej MIN_PKT_PRZESZKODY punkty lidaru. Gdy robot jedzie
        od t_start z predkoscia v, punkty sprzed chwili sa przesuwane o przejechana droge."""
        v = self.v[klasa_kierunku(beta)] if v is None else v
        zasieg = WYPRZEDZENIE + v * 0.3 if zasieg is None else zasieg
        t = czas()
        tp, xp, yp = self.lidar.od_czasu(t - OKNO_BEZP)
        if t_start is not None:
            wiek = t - np.maximum(tp, t_start)
            xp, yp = xp - v * wiek * math.cos(beta), yp - v * wiek * math.sin(beta)
        return int(punkty_na_drodze(xp, yp, beta, zasieg).sum()) >= MIN_PKT_PRZESZKODY

    def kalibruj_jazde(self):
        """Kalibracja jazdy przod/tyl na tym podlozu (kalibracja_jazdy.py); wynik w info.json."""
        self.faza = "kalibracja jazdy"
        self.wynik["kalibracja_jazdy"] = kalibracja_jazdy.kalibruj(self, MOC, ROZPED)

    def t(self):
        return czas() - self.t_ref

    def sprawdz_temp(self):
        """Co TEMP_CO sekund czyta temperature; powyzej --max-temp rzuca PrzegrzanieError."""
        t = czas()
        if t - self._t_temp < TEMP_CO:
            return
        self._t_temp = t
        T = robot.temperatura()
        if T is None:
            return
        self.temp_max = T if self.temp_max is None else max(self.temp_max, T)
        if T >= self.args.max_temp:
            raise PrzegrzanieError(f"temperatura procesora {T:.1f} C >= {self.args.max_temp:.0f} C")

    def czekaj_na_lidar(self):
        """Przed jazda czeka (najwyzej LIDAR_CZEKAJ_MAX s), az lidar przysle swiezy pomiar. Lidar bywa na ulamek
        sekundy cicho miedzy skanem a jazda (0,55 s w jazdach z 10.12.2026); jazda ruszajaca w takiej przerwie
        zatrzymalaby sie jako 'lidar (brak danych)'. Prog swiezosci w jedz() zostaje bez zmian (0,5 s)."""
        t0 = czas()
        while self.lidar.wiek() > LIDAR_SWIEZY and czas() - t0 < LIDAR_CZEKAJ_MAX:
            self.sprawdz_temp()
            czekaj(0.02)
        czekano = czas() - t0
        if czekano > 0.05:
            self.czekanie_lidar.append(czekano)
        return self.lidar.wiek() <= LIDAR_SWIEZY

    def skan(self, czas_s):
        """Robot stoi; zbieramy pomiary lidaru przez czas_s. Zwraca (i0, i1, t0, t1, kurs zyroskopu)."""
        self.naped.stop()
        self.sprawdz_temp()
        self.zyro.ustaw_postoj(True)
        i0, t0 = self.lidar.liczba(), czas()
        czekaj(czas_s)
        i1, t1 = self.lidar.liczba(), czas()
        return i0, i1, t0, t1, self.zyro.kurs()

    def punkty(self, i0, i1):
        _, kat, odl = self.lidar.pomiary(i0, i1)
        px, py = robot.do_ukladu_robota(kat, odl)
        ok = poza_obrysem(px, py)
        return px[ok], py[ok]

    def dodaj_klatke(self, i0, i1, t0, t1, poza, dop=None, przewid=None):
        px, py = self.punkty(i0, i1)
        t_wst = czas()
        self.mapa.dodaj_skan(poza, px, py, obrys=robot.OBRYS)
        k = {"nr": len(self.klatki), "t0": t0 - self.t_ref, "t1": t1 - self.t_ref, "i0": i0, "i1": i1,
             "x": poza[0], "y": poza[1], "kurs_deg": math.degrees(poza[2]), "punktow": len(px),
             "t_wstawienia_ms": (czas() - t_wst) * 1000, "faza": self.faza}
        if dop is not None:
            k.update(zgodnosc=dop["zgodnosc"], ocena=dop["ocena"], niejednoznacznosc=dop["niejednoznacznosc"],
                     poprawka_m=math.hypot(poza[0] - przewid[0], poza[1] - przewid[1]),
                     poprawka_kursu_deg=math.degrees(poza[2] - przewid[2]), t_dopasowania_ms=dop.get("t_dop_ms"))
        self.klatki.append(k)
        if self.args.podglad:
            try:
                from mapa_eksploracji import rysuj_podglad
                rysuj_podglad(self.planer, self.poza, self.folder / "podglad.png")
            except Exception as e:
                print("Podglad:", e)

    # ---- ruch ----
    def obroc(self, kat_deg):
        """Obrot w miejscu o kat_deg (dodatni = w lewo) wedlug zyroskopu."""
        yaw0 = self.zyro.kurs()
        cel = yaw0 + kat_deg
        self.zyro.ustaw_postoj(False)
        t0 = czas()
        try:
            while czas() - t0 < 4.0:
                self.sprawdz_temp()
                if not self.zyro.swiezy():
                    break
                blad = cel - self.zyro.kurs()
                if abs(blad) < 1.0:
                    break
                moc = max(MOC_OBROTU, self.moc_obrotu_min) if abs(blad) > 8 else self.moc_obrotu_min
                self.naped.ustaw(0.0, 0.0, math.copysign(moc, blad), 0.0)
                czekaj(0.01)
        finally:
            self.naped.stop()
        czekaj(0.3)
        obrot = self.zyro.kurs() - yaw0
        if abs(obrot) < 0.3 * abs(kat_deg) and self.moc_obrotu_min < 0.55:
            self.moc_obrotu_min += 0.05          # robot ledwo sie obrocil: za mala moc (opory kol)
            print(f"      obrot za slaby - zwiekszam moc obrotu do {self.moc_obrotu_min:.2f}")
        return obrot

    def jedz(self, ruch):
        """Prosty odcinek bez obracania robota. Zwraca slownik z czasem jazdy i powodem zatrzymania."""
        alfa, dl = ruch["kierunek"], ruch["dlugosc"]
        beta = alfa - self.kurs_mapy()                  # kierunek w ukladzie robota
        przod, lewo = math.cos(beta), math.sin(beta)
        klasa = klasa_kierunku(beta)
        v = self.v[klasa]
        czas_planu = dl / v + NARZUT_CZASU
        zasieg = WYPRZEDZENIE + v * 0.3
        yaw0 = self.zyro.kurs()
        self.zyro.ustaw_postoj(False)
        powod, n_przeszk = None, 0
        t_start = czas()
        try:
            while True:
                self.sprawdz_temp()
                t = czas()
                el = t - t_start
                if el >= czas_planu:
                    powod = "czas"
                elif not self.lidar.swiezy():
                    powod = f"lidar ({self.lidar.blad or 'brak danych'})"
                elif not self.zyro.swiezy():
                    powod = f"zyroskop ({self.zyro.blad or 'brak danych'})"
                blad = self.zyro.kurs() - yaw0
                if powod is None and abs(blad) > MAX_ODCHYLENIA:
                    powod = f"kurs odchylil sie o {blad:+.0f} st."
                if powod is None:
                    tp, xp, yp = self.lidar.od_czasu(t - OKNO_BEZP)
                    wiek = t - np.maximum(tp, t_start)        # robot jedzie: punkty przesuwaja sie do tylu
                    xp, yp = xp - v * wiek * przod, yp - v * wiek * lewo
                    n_przeszk = int(punkty_na_drodze(xp, yp, beta, zasieg).sum())
                    if n_przeszk >= MIN_PKT_PRZESZKODY:
                        powod = "przeszkoda na drodze"
                if powod:
                    break
                moc = MOC * (0.4 + 0.6 * min(1.0, el / ROZPED))
                korekta = max(-MAX_KOREKTY, min(MAX_KOREKTY, KP_KURSU * blad))
                mk = self.naped.ustaw(przod, lewo, -korekta, moc)
                self.ster.append((t - self.t_ref, len(self.ruchy), przod, lewo, korekta, *mk, blad))
                czekaj(0.02)
        finally:
            self.naped.stop()
        t_stop = czas()
        self.ster.append((t_stop - self.t_ref, len(self.ruchy), 0.0, 0.0, 0.0, 0, 0, 0, 0, self.zyro.kurs() - yaw0))
        return {"powod": powod, "czas_jazdy": t_stop - t_start, "czas_planu": czas_planu, "klasa": klasa,
                "v": v, "beta_deg": math.degrees(beta), "punkty_na_drodze": n_przeszk}

    # ---- glowna petla ----
    def postoj_i_dopasowanie(self, start, kierunek, droga, czas_skanu=SKAN):
        """Skan na postoju, dopasowanie do mapy (okno obejmuje caly odcinek od startu) i dodanie do mapy.
        Zwraca (dopasowanie, ok)."""
        czekaj(SPOKOJ)
        for proba in range(2):
            i0, i1, t0, t1, yaw = self.skan(czas_skanu)
            th_pred = math.radians(yaw) + self.offset_kursu
            px, py = self.punkty(i0, i1)
            t_dop = czas()
            dop = self.mapa.dopasuj_po_ruchu(px, py, start, kierunek, droga, th_pred, ziarno=len(self.klatki))
            dop["t_dop_ms"] = (czas() - t_dop) * 1000
            if dop["zgodnosc"] >= slam.MIN_ZGODNOSC:
                self.poza = dop["poza"]
                self.offset_kursu = self.poza[2] - math.radians(yaw)
                self.dodaj_klatke(i0, i1, t0, t1, self.poza, dop, dop["przewid"])
                return dop, True
            print(f"  dopasowanie slabe (zgodnosc {dop['zgodnosc']:.2f}), skanuje jeszcze raz...")
        return dop, False

    def petla(self, tryb, max_postojow):
        """Kolejne odcinki w trybie 'granice' (eksploracja), 'domykanie' (dojazd do nieodwiedzonych miejsc
        i ogladanie z bliska miejsc niepewnych) albo 'start' (powrot). Zwraca powod konca."""
        bez_postepu = 0
        self.faza = FAZY[tryb]
        czas_skanu = SKAN_DOKLADNY if tryb == "domykanie" else SKAN
        for _ in range(max_postojow):
            if tryb != "start" and self.t() > self.args.max_czas * 60:
                return f"limit czasu {self.args.max_czas:.0f} min"
            t_planu = czas()
            ruch = self.planer.plan(self.poza, tryb)
            # odjazd w kierunku, ktory zabezpieczenie zatrzymalo by od razu: wybierz inny kierunek
            for _ in range(len(self.planer.kierunki)):
                if ruch["typ"] != "ruch" or ruch.get("powod") != "odjazd od przeszkody":
                    break
                if not self.zablokowany(ruch["kierunek"] - self.kurs_mapy()):
                    break
                self.planer.zakaz_kierunku(ruch["kier"])
                ruch = self.planer.plan(self.poza, tryb)
            t_planu = czas() - t_planu
            if ruch["typ"] == "koniec":
                return ruch["powod"]
            x, y, th = self.poza
            o = self.planer.ostatni
            if tryb == "domykanie":
                info = (f" | nieodwiedzone: {o.get('liczba_plam')}, niepewne: {o.get('liczba_granic')}, "
                        f"przeszkody: {o.get('liczba_obejrzen')}")
            elif o.get("liczba_granic") is not None:
                info = f" | granice: {o.get('liczba_granic')}, do obejrzenia: {o.get('liczba_obejrzen')}"
            else:
                info = ""
            cel = ruch.get("cel_opis")
            gdzie = f" przy ({cel['x']:+.2f}, {cel['y']:+.2f})" if cel and cel.get("x") is not None else ""
            print(f"[{len(self.klatki):3d}] ({x:+.2f}, {y:+.2f}) kurs {math.degrees(th):+.1f} st.{info}"
                  f" | {ruch['powod']}{gdzie}: {ruch['opis']} (plan {t_planu * 1000:.0f} ms)")
            if self.args.krokowo:
                print(pl.ascii_mapa(self.planer, self.poza, ruch=ruch))
                odp = input("Enter = jedz, p = porzuc ten cel, q = koniec: ").strip().lower()
                if odp == "q":
                    return "przerwano (q)"
                if odp == "p":
                    self.planer.porzuc_cel("porzucony recznie (p)")
                    continue
            if abs(math.degrees(self.kurs_mapy())) > PROG_OBROTU:
                obr = self.obroc(-math.degrees(self.kurs_mapy()))
                print(f"      korekta kursu: obrot o {obr:+.1f} st.")
            poczatek = self.poza
            self.czekaj_na_lidar()
            jazda = self.jedz(ruch)
            if jazda["powod"] != "czas" and jazda["powod"] != "przeszkoda na drodze":
                self.ruchy.append({**self._opis_ruchu(ruch, jazda), "droga_m": None})
                return f"awaryjny stop: {jazda['powod']}"
            if jazda["powod"] == "czas":
                droga_pl = ruch["dlugosc"]
            else:
                droga_pl = jazda["v"] * max(0.0, jazda["czas_jazdy"] - NARZUT_CZASU)
            alfa = ruch["kierunek"]
            dop, ok = self.postoj_i_dopasowanie(poczatek, alfa, droga_pl, czas_skanu)
            if not ok:
                self.ruchy.append({**self._opis_ruchu(ruch, jazda), "droga_m": None})
                return "robot zgubil polozenie (skan nie pasuje do mapy)"
            dx, dy = self.poza[0] - poczatek[0], self.poza[1] - poczatek[1]
            droga = dx * math.cos(alfa) + dy * math.sin(alfa)
            self.planer.odwiedz(self.poza)
            self.ruchy.append({**self._opis_ruchu(ruch, jazda), "droga_m": droga,
                               "w_bok_m": -dx * math.sin(alfa) + dy * math.cos(alfa), "t_planu_ms": t_planu * 1000})
            uwaga = ""
            if dop["zgodnosc"] < slam.DOBRA_ZGODNOSC:
                uwaga += f" | UWAGA: slabe dopasowanie ({dop['zgodnosc']:.2f})"
            if jazda["powod"] == "czas" and jazda["czas_jazdy"] > 0.4 and \
                    droga < max(min(0.05, 0.5 * ruch["dlugosc"]), UTKNIECIE * ruch["dlugosc"]):
                self.utkniecia += 1
                self._wirtualna_przeszkoda(alfa)
                uwaga = f" | UTKNAL ({self.utkniecia}): przeszkoda niewidoczna dla lidaru dopisana do mapy"
                if self.utkniecia >= MAX_UTKNIEC:
                    return "robot utknal kilka razy z rzedu"
            else:
                self.utkniecia = 0
                k = jazda["klasa"]
                stosunek = droga / ruch["dlugosc"]
                # pierwsze odcinki w danym kierunku kalibruja predkosc (np. jazda w bok nie byla mierzona)
                kalibracja = self.n_v[k] < 3 or 0.6 < stosunek < 1.6
                if jazda["powod"] == "czas" and jazda["czas_jazdy"] > 0.3 and kalibracja:
                    v_nowa = droga / max(0.05, jazda["czas_jazdy"] - NARZUT_CZASU)
                    a = 0.5 if self.n_v[k] < 3 else 0.3
                    self.v[k] = min(0.6, max(0.06, (1 - a) * self.v[k] + a * v_nowa))
                    self.n_v[k] += 1
            if jazda["powod"] == "przeszkoda na drodze":
                uwaga += f" | stop: przeszkoda na drodze ({jazda['punkty_na_drodze']} pkt)"
            print(f"      przejechal {droga:+.2f} m (plan {ruch['dlugosc']:.2f}), zgodnosc {dop['zgodnosc']:.2f}, "
                  f"poprawka {self.klatki[-1]['poprawka_m'] * 100:.0f} cm{uwaga}")
            if tryb == "punkt" and jazda["powod"] == "przeszkoda na drodze" and droga < BLOKADA_PRZY_PUNKCIE:
                # zabezpieczenie hamuje od razu, a planer proponuje ten sam odcinek: blizej punktu sie nie da
                return "przeszkoda przy punkcie (blizej sie nie da)"
            self.historia.append(self.poza[:2])
            ostatnie = self.historia[-MAX_BEZ_POSTEPU:]
            if len(ostatnie) == MAX_BEZ_POSTEPU and max(math.hypot(a[0] - ostatnie[-1][0], a[1] - ostatnie[-1][1])
                                                        for a in ostatnie) < 0.25:
                bez_postepu += 1
                self.planer.porzuc_cel("robot krazy w jednym miejscu")
                self.historia.clear()
                print("      robot krazy w jednym miejscu - porzucam ten cel")
                if bez_postepu >= 3:
                    return "brak postepu"
        return "limit liczby postojow"

    def _opis_ruchu(self, ruch, jazda):
        cel = ruch.get("cel_opis") or {}
        return {"nr": len(self.ruchy), "t_s": round(self.t(), 3), "faza": self.faza, "plan": ruch["powod"],
                "cel_x": cel.get("x"), "cel_y": cel.get("y"), "opis": ruch["opis"],
                "kierunek_deg": round(math.degrees(ruch["kierunek"]), 1), "dlugosc_plan_m": round(ruch["dlugosc"], 3),
                "beta_deg": round(jazda["beta_deg"], 1), "klasa": jazda["klasa"], "v_model": round(jazda["v"], 3),
                "czas_jazdy_s": round(jazda["czas_jazdy"], 3), "powod_stopu": jazda["powod"]}

    def _wirtualna_przeszkoda(self, alfa):
        """Robot nie jedzie, choc kola sie kreca: przed nim (w kierunku jazdy) stoi cos niskiego."""
        x, y, th = self.poza
        o = robot.OBRYS
        rogi = [(o[0], o[2]), (o[0], o[3]), (o[1], o[2]), (o[1], o[3])]
        ux, uy = math.cos(alfa), math.sin(alfa)
        wx = [x + math.cos(th) * a - math.sin(th) * b for a, b in rogi]
        wy = [y + math.sin(th) * a + math.cos(th) * b for a, b in rogi]
        wzdl = [px * ux + py * uy for px, py in zip(wx, wy)]
        w_poprz = [-px * uy + py * ux for px, py in zip(wx, wy)]
        d = max(wzdl) + 0.04
        p1, p2 = min(w_poprz) - 0.05, max(w_poprz) + 0.05
        self.mapa.dodaj_wirtualna(d * ux - p1 * uy, d * uy + p1 * ux, d * ux - p2 * uy, d * uy + p2 * ux)

    def uruchom(self, folder):
        self.folder = folder
        args = self.args
        self.t_ref = czas()
        self.wynik["t_ref_monotonic"] = self.t_ref
        if not args.bez_kalibracji:
            self.kalibruj_jazde()
        self.faza = "skan startowy"
        print(f"Kalibracja zyroskopu i skan startowy ({SKAN_STARTU:.0f} s) - nie dotykaj robota...")
        self.zyro.ustaw_postoj(True)
        i0, t0 = self.lidar.liczba(), czas()
        bias = self.zyro.kalibruj(SKAN_STARTU)
        i1, t1 = self.lidar.liczba(), czas()
        self.wynik["bias_zyro_dps"] = round(bias, 4)
        self.dodaj_klatke(i0, i1, t0, t1, self.poza)
        self.planer.odwiedz(self.poza)
        print(f"Offset zyroskopu {bias:+.3f} st./s, skan startowy: {self.klatki[0]['punktow']} punktow.")

        powod = self.petla("granice", MAX_POSTOJOW)
        self.wynik["powod"] = powod
        print(f"Koniec eksploracji: {powod}.")
        if not args.bez_domykania and powod.startswith(KONCZACE) and not powod.startswith("limit czasu"):
            print("Domykanie pokrycia: dojazd do nieodwiedzonych miejsc i ogladanie z bliska miejsc niepewnych...")
            self.planer.poprzedni = None
            n0, t0 = len(self.klatki), self.t()
            powod = self.petla("domykanie", MAX_POSTOJOW_DOMYKANIA)
            self.wynik["domykanie"] = {"powod": powod, "postojow": len(self.klatki) - n0,
                                       "czas_s": round(self.t() - t0, 1), "pozostale": self.planer.pozostale}
            print(f"Koniec domykania: {powod}.")
        if not args.bez_powrotu and powod.startswith(KONCZACE):
            print("Powrot na start...")
            self.planer.poprzedni = None
            powrot = self.petla("start", MAX_POSTOJOW_POWROTU)
            self.wynik["powrot"] = powrot
            print(f"Powrot: {powrot}.")
            if abs(math.degrees(self.kurs_mapy())) > PROG_OBROTU:
                self.obroc(-math.degrees(self.kurs_mapy()))


def zapisz(folder, eks, args):
    folder.mkdir(parents=True, exist_ok=True)
    lid, zyro = eks.lidar, eks.zyro
    t_ref = eks.t_ref
    n = lid.liczba()
    t, kat, odl = lid.pomiary(0, n)
    np.savez_compressed(folder / "punkty.npz", t=(t - t_ref).astype(np.float32),
                        kat_cst=np.round(kat * 100).astype(np.uint16), odl_mm=np.round(odl * 1000).astype(np.uint16),
                        jakosc=np.array(lid.jakosc[:n], dtype=np.uint8),
                        nr_obrotu=np.array(lid.nr[:n], dtype=np.uint32))
    m = len(zyro.zapis_t)
    np.savez_compressed(folder / "imu.npz", t=(np.array(zyro.zapis_t[:m]) - t_ref).astype(np.float32),
                        gz_dps=np.array(zyro.zapis_gz[:m], dtype=np.float32),
                        kurs_deg=np.array(zyro.zapis_yaw[:m], dtype=np.float32))
    for nazwa, wiersze in (("klatki.csv", eks.klatki), ("ruchy.csv", eks.ruchy)):
        if wiersze:
            klucze = list(dict.fromkeys(k for w in wiersze for k in w))
            with open(folder / nazwa, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=klucze)
                w.writeheader()
                for r in wiersze:
                    w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
    with open(folder / "sterowanie.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "ruch", "przod", "lewo", "korekta", "moc_fl", "moc_fr", "moc_rl", "moc_rr",
                    "blad_kursu_deg"])
        for r in eks.ster:
            w.writerow([f"{v:.4f}" if isinstance(v, float) else v for v in r])
    mapa = eks.mapa
    ys, xs = np.nonzero(mapa.obserwowane)
    if len(ys):
        y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
        np.savez_compressed(folder / "mapa_zajetosci.npz", L=mapa.L[y0:y1, x0:x1],
                            obserwowane=mapa.obserwowane[y0:y1, x0:x1], wirtualne=mapa.wirtualne[y0:y1, x0:x1],
                            x0=mapa.p0 + x0 * mapa.k, y0=mapa.p0 + y0 * mapa.k, komorka=mapa.k,
                            prog_zajete=slam.PROG_ZAJETE, prog_wolne=slam.PROG_WOLNE)
    nazwy = ["MOC", "KP_KURSU", "PROG_OBROTU", "SPOKOJ", "SKAN", "SKAN_DOKLADNY", "MARGINES_BOCZNY", "WYPRZEDZENIE"]
    info = {
        "data": datetime.now().isoformat(timespec="seconds"),
        "argumenty": {k: (str(v) if isinstance(v, Path) else v) for k, v in vars(args).items()},
        "ustawienia": {n_: globals()[n_] for n_ in nazwy},
        "robot": {"KAT_PRZODU": robot.KAT_PRZODU, "LIDAR_ZGODNIE_Z_ZEGAREM": robot.LIDAR_ZGODNIE_Z_ZEGAREM,
                  "KOR": robot.KOR, "BALANS": {k: round(v, 4) for k, v in eks.naped.balans.items()},
                  "PRZOD_OD_LIDARU": robot.PRZOD_OD_LIDARU,
                  "OBRYS_BEZPIECZNY": [round(v, 3) for v in robot.OBRYS_BEZPIECZNY],
                  "DLUGOSC_ROBOTA": robot.DLUGOSC_ROBOTA, "SZEROKOSC_ROBOTA": robot.SZEROKOSC_ROBOTA},
        "planowanie": {"MARGINES": args.margines, "R_OBSERWACJI": pl.R_OBSERWACJI, "KAT_WGLADU": pl.KAT_WGLADU,
                       "MAX_ODCINEK": args.max_odcinek, "KIERUNKI": args.kierunki, "MAX_PROMIEN": args.max_promien,
                       "ZASIEG_MAPY": args.zasieg, "PROMIEN_ODWIEDZIN": pl.PROMIEN_ODWIEDZIN, "MIN_PLAMA": pl.MIN_PLAMA,
                       "R_DOKLADNIE": pl.R_DOKLADNIE, "MAX_PROB": pl.MAX_PROB},
        "wyniki": {**eks.wynik, "postojow": len(eks.klatki), "odcinkow": len(eks.ruchy),
                   "czas_s": round(eks.t(), 1) if eks.t_ref else None,
                   "droga_m": round(sum(abs(r["droga_m"] or 0) for r in eks.ruchy), 2),
                   "predkosci_mps": {k: round(v, 3) for k, v in eks.v.items()},
                   "restarty_lidaru": lid.restarty, "bledy_i2c": zyro.bledy_i2c,
                   "lidar_przerwy_ponad_0.3_s": int((np.diff(t) > 0.3).sum()) if len(t) > 1 else 0,
                   "lidar_najdluzsza_przerwa_s": round(float(np.diff(t).max()), 2) if len(t) > 1 else 0.0,
                   "czekanie_na_lidar_przed_jazda_s": [round(x, 2) for x in eks.czekanie_lidar],
                   "odrzucone_cele": eks.planer.dziennik},
    }
    (folder / "info.json").write_text(json.dumps(info, indent=2, ensure_ascii=False), encoding="utf-8")
    return info


def argumenty(argv=None):
    p = argparse.ArgumentParser(description="Eksploracja pomieszczenia robotem FARO (mapa scian i przeszkod).")
    p.add_argument("--krokowo", action="store_true", help="przed kazdym odcinkiem mapa w znakach i potwierdzenie")
    p.add_argument("--tak", action="store_true", help="start bez pytania o Enter")
    p.add_argument("--max-czas", type=float, default=15.0, help="limit czasu eksploracji [min] (domyslnie 15)")
    p.add_argument("--bez-powrotu", action="store_true", help="nie wracaj na start po eksploracji")
    p.add_argument("--bez-domykania", action="store_true",
                   help="bez domykania pokrycia (dojazdu do nieodwiedzonych i niepewnych miejsc po eksploracji)")
    p.add_argument("--podglad", action="store_true", help="po kazdym postoju rysuj podglad.png (wolniej)")
    p.add_argument("--bez-kalibracji", action="store_true",
                   help="bez kalibracji jazdy przod/tyl na starcie (kalibracja potrzebuje ok. 0,5 m wolnego miejsca "
                        "przed i za robotem)")
    p.add_argument("--kierunki", type=int, choices=(4, 8), default=8,
                   help="4 = tylko przod/tyl/boki, 8 = tez ukosy (domyslnie 8)")
    p.add_argument("--margines", type=float, default=pl.MARGINES, help="odstep od przeszkod przy planowaniu [m]")
    p.add_argument("--max-odcinek", type=float, default=pl.MAX_ODCINEK, help="najdluzszy odcinek jazdy [m]")
    p.add_argument("--max-promien", type=float, default=pl.MAX_PROMIEN, help="jak daleko od startu badac [m]")
    p.add_argument("--zasieg", type=float, default=slam.ZASIEG_MAPY,
                   help="z jakiej odleglosci robot musi zobaczyc kazda sciane [m] (mniej = dokladniej, dluzej)")
    p.add_argument("--dane", type=Path, default=FOLDER_DANYCH, help="folder na wyniki")
    p.add_argument("--max-temp", type=float, default=MAX_TEMP,
                   help="przerwij, gdy procesor osiagnie te temperature [st. C] (domyslnie 75)")
    return p.parse_args(argv)


def _przerwij(signum, frame):
    raise KeyboardInterrupt


def main(argv=None):
    args = argumenty(argv)
    # zerwane SSH (SIGHUP) albo kill (SIGTERM): zatrzymaj silniki i zapisz dane jak po Ctrl+C
    for nazwa in ("SIGHUP", "SIGTERM"):
        if hasattr(signal, nazwa):
            signal.signal(getattr(signal, nazwa), _przerwij)
    print("Przed startem:", robot.throttled(), f"temperatura {robot.temperatura()} st. C")
    naped = robot.Naped()
    naped.stop()
    zyro = robot.Zyroskop()
    lidar = robot.Lidar()
    zyro.start()
    lidar.start()
    eks = Eksploracja(args, naped, zyro, lidar)
    folder = args.dane / f"eksploracja_{datetime.now():%Y%m%d_%H%M%S}"
    nr = 2
    while folder.exists():
        folder = folder.with_name(f"{folder.name.split('-')[0]}-{nr}")
        nr += 1
    try:
        if not lidar.gotowy.wait(15) or lidar.blad:
            raise SystemExit(f"Lidar nie odpowiada: {lidar.blad}")
        czekaj(1.0)
        if not zyro.swiezy(1.0):
            raise SystemExit(f"Zyroskop nie odpowiada: {zyro.blad}")
        _, xp, yp = lidar.od_czasu(czas() - 1.0)
        blisko = int((~poza_obrysem(xp, yp, 0.03)).sum())
        if blisko > 5:
            print(f"Uwaga: {blisko} punktow lidaru tuz przy robocie (do 3 cm od obrysu). Cos go dotyka "
                  "albo lidar widzi elementy robota - sprawdz przed startem.")
        print("Robot sam objedzie pomieszczenie. Nie stawaj mu na drodze; najlepiej wyjdz z pokoju "
              "albo stoj nieruchomo przy scianie. Ctrl+C = natychmiastowy stop.")
        if not args.tak:
            input("Enter = start, Ctrl+C = przerwij: ")
        eks.uruchom(folder)
    except KeyboardInterrupt:
        eks.wynik["powod"] = "przerwano (Ctrl+C)"
        print("\nPrzerwano.")
    except PrzegrzanieError as e:
        eks.wynik["powod"] = f"przerwano: {e}"
        print(f"\nPRZERWANO: {e}. Robot zatrzymany, dane zapisane.")
    finally:
        naped.stop()
        zyro.koniec.set()
        lidar.koniec.set()
        lidar.join(timeout=5)
        zyro.join(timeout=2)
        naped.zamknij()
        eks.wynik["throttled_po"] = robot.throttled()
        eks.wynik["temp_max_C"] = eks.temp_max
        print("Po zakonczeniu:", eks.wynik["throttled_po"])
        if eks.t_ref is not None:
            info = zapisz(folder, eks, args)
            w = info["wyniki"]
            print(f"Zapisano dane: {folder} ({w['postojow']} postojow, {w['czas_s']} s, droga {w['droga_m']} m)")
            try:
                from mapa_eksploracji import zbuduj_mapy
                zbuduj_mapy(folder)
            except Exception as e:      # mapy nie sa potrzebne do zapisu danych
                print(f"Nie udalo sie narysowac mapy ({e}). Dane sa zapisane - mape mozna zrobic pozniej:\n"
                      f"  uv run python mapowanie/mapa_eksploracji.py {folder}")
            try:                        # siatka punktow pomiarowych (siatka.json i siatka.png)
                import siatka as sk
                mapa_przejazdu = sk.wczytaj_mape(folder)
                s_wezly = sk.zbuduj_siatke(mapa_przejazdu)
                sk.zapisz(folder, s_wezly)
                sk.rysuj(mapa_przejazdu, s_wezly, folder / "siatka.png", folder.name)
                print(f"Siatka {sk.opis_kroku(s_wezly['krok'])}: {len(s_wezly['wezly'])} wezlow "
                      f"(siatka.json, siatka.png)")
            except Exception as e:
                print(f"Nie udalo sie zbudowac siatki ({e}). Mozna to zrobic pozniej:\n"
                      f"  uv run python mapowanie/siatka.py {folder}")
            try:                        # strona do zaznaczania naroznikow i mierzenia scian
                from wymiary_klik import zapisz_html
                print("Zapisano:", zapisz_html(folder))
            except Exception as e:
                print(f"Nie udalo sie zapisac wymiary.html ({e}). Mozna to zrobic pozniej:\n"
                      f"  uv run python mapowanie/wymiary_klik.py {folder}/wymiary.html {folder}")
            print("Kopia na laptopa (PowerShell):\n"
                  f"  scp -r tymon@faro.local:~/FARO/src/dane/{folder.name} "
                  "C:\\Users\\Tymon\\Desktop\\FARO\\src\\dane\\")
    return folder


if __name__ == "__main__":
    main()
