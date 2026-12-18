"""Przejazd po wezlach siatki pomiarowej z pomiarem Wi-Fi (po eksploracji pomieszczenia).

Jak to dziala:
  1. Mapa: program odtwarza mape z eksploracji (skany z postojow wstawione w polozeniach z dopasowania,
     punkty.npz + klatki.csv), wiec robot moze sie na niej lokalizowac tak samo jak w eksploracji.
     Siatka zajetosci jest dokladnie ta z mapa_zajetosci.npz.
  2. Wezly: siatka.json z folderu eksploracji (siatka.py); gdy jej nie ma albo podano --krok, siatka
     jest budowana od nowa.
  3. Kolejnosc wezlow: odleglosci po drodze, ktora robot moze przejechac (Dijkstra po komorkach
     przejezdnych, jak przy planowaniu jazdy), potem najblizszy sasiad od startu i poprawa 2-opt.
  4. Start: robot stoi tam, gdzie zaczynal eksploracje, i w tym samym kierunku (eksploracja konczy sie
     powrotem na start). Kalibracja zyroskopu, skan i dopasowanie do mapy w szerokim oknie (+-0,6 m, +-6 st.)
     daja polozenie poczatkowe. Inne miejsce startu: --start X Y KURS.
  5. Dojazd do kazdego wezla: ta sama petla jedz-stan-skanuj co w eksploracji (planowanie.py, tryb 'punkt'),
     z tym samym pilnowaniem drogi lidarem. Ostatni odcinek prowadzi prosto w punkt wezla.
  6. Pomiar: robot stoi, seria odczytow RSSI i parametrow lacza (wifi.py), ping do bramy. Do pomiaru
     zapisywane jest polozenie z dopasowania skanu, nie polozenie wezla. Wezel, do ktorego nie da sie
     dojechac blizej niz MAX_ODLEGLOSC_POMIARU, jest pomijany z powodem.
  7. Powrot na start, zapis i mapa pokrycia (mapa_wifi.py: interpolacja IDW i procesem gaussowskim,
     walidacja krzyzowa).
Robot sie nie obraca, wiec antena karty Wi-Fi ma w kazdym wezle te sama orientacje.

Uruchomienie (z folderu src):
    uv run python mapowanie/pomiar_wifi.py                                   # najnowsza eksploracja
    uv run python mapowanie/pomiar_wifi.py dane/eksploracja_XXXX --krokowo   # Enter przed kazdym odcinkiem
    uv run python mapowanie/pomiar_wifi.py dane/eksploracja_XXXX --tylko-plan   # sama trasa (tez na laptopie)
Wyniki: src/dane/wifi_RRRRMMDD_GGMMSS/ (pomiary.csv, probki.csv, mapa_wifi.png, interpolacja.json, ...).
Ctrl+C w kazdej chwili zatrzymuje silniki; zebrane pomiary i tak zostana zapisane.
"""
import argparse
import csv
import json
import math
import signal
from collections import Counter
from datetime import datetime
from pathlib import Path

import numpy as np

import eksploracja as eks
import planowanie as pl
import robot
import siatka as sk
import slam
import wifi
from mapa_eksploracji import wczytaj as wczytaj_eksploracje
from robot import czas, czekaj

# ============================ USTAWIENIA ============================
MAX_CZAS = 40.0              # [min] limit calego przejazdu
MAX_POSTOJOW_WEZLA = 25      # tyle postojow najwyzej na dojazd do jednego wezla
MAX_ODLEGLOSC_POMIARU = 0.20  # [m] pomiar, gdy robot stoi blizej wezla (blizej nie da sie podjechac); dalej = pominiety
SPOKOJ_POMIARU = 0.5         # [s] postoj przed pierwsza probka
FOLDER_DANYCH = eks.FOLDER_DANYCH
# powody konca dojazdu, po ktorych przejazd sie konczy (dalej tylko powrot, jesli mozliwy)
PRZERYWAJACE = ("awaryjny stop", "robot zgubil polozenie", "przerwano", "limit czasu", "robot utknal")


# ---------------------------------------------------------------- mapa i trasa
def odtworz_mape(folder, zasieg=None):
    """Mapa z eksploracji gotowa do lokalizacji: skany z postojow (klatki.csv, punkty.npz) wstawione
    w polozeniach z dopasowania daja pola podobienstwa do dopasowania skanow; siatka zajetosci,
    komorki obserwowane i przeszkody niewidoczne dla lidaru pochodza z mapa_zajetosci.npz."""
    folder = Path(folder)
    info, pom, klatki = wczytaj_eksploracje(folder)
    if not klatki:
        raise SystemExit(f"W {folder} nie ma klatki.csv (postojow) - nie da sie odtworzyc mapy do lokalizacji")
    if zasieg is None:
        zasieg = info.get("planowanie", {}).get("ZASIEG_MAPY", slam.ZASIEG_MAPY)
    rob = info["robot"]
    obrys = (rob["PRZOD_OD_LIDARU"] - rob["DLUGOSC_ROBOTA"], rob["PRZOD_OD_LIDARU"],
             -rob["SZEROKOSC_ROBOTA"] / 2, rob["SZEROKOSC_ROBOTA"] / 2)
    znak = 1.0 if rob["LIDAR_ZGODNIE_Z_ZEGAREM"] else -1.0
    z = eks.OBRYS_ZAPAS
    m = slam.Mapa(zasieg=zasieg)
    for k in klatki:
        i0, i1 = int(k["i0"]), int(k["i1"])
        kat, odl = pom["kat"][i0:i1], pom["odl"][i0:i1]
        phi = np.radians(znak * (rob["KAT_PRZODU"] - kat))
        px, py = odl * np.cos(phi), odl * np.sin(phi)
        ok = ~((px >= obrys[0] - z) & (px <= obrys[1] + z) & (py >= obrys[2] - z) & (py <= obrys[3] + z))
        m.dodaj_skan((k["x"], k["y"], math.radians(k["kurs_deg"])), px[ok], py[ok], obrys=obrys)
    if (folder / "mapa_zajetosci.npz").exists():
        w = sk.wczytaj_mape(folder)
        m.L[:], m.obserwowane[:], m.wirtualne[:] = w.L, w.obserwowane, w.wirtualne
    return m, info


def wezly_siatki(folder, mapa, krok=None):
    """Wezly z siatka.json (albo nowa siatka, gdy pliku nie ma lub podano krok)."""
    plik = Path(folder) / "siatka.json"
    if krok is None and plik.exists():
        d = json.loads(plik.read_text(encoding="utf-8"))
        return d["wezly"], d.get("krok_m")
    s = sk.zbuduj_siatke(mapa, krok=krok or sk.KROK_SIATKI)
    sk.zapisz(folder, s)
    sk.rysuj(mapa, s, Path(folder) / "siatka.png", Path(folder).name)
    print(f"Zbudowano siatke {sk.opis_kroku(s['krok'])}: {len(s['wezly'])} wezlow (zapisana w {plik})")
    return s["wezly"], s["krok"]


def odleglosci(planer, punkty):
    """Macierz odleglosci [m] miedzy punktami (x, y) po komorkach przejezdnych (Dijkstra z tymi samymi
    kosztami co przy jezdzie: drozej tuz przy przeszkodach). inf = nie da sie dojechac."""
    s = planer.przestrzen((punkty[0][0], punkty[0][1], 0.0))
    przej = s["przej"]
    ny, nx = przej.shape
    koszt = planer._koszt_komorek(s).ravel().tolist()
    przej_b = bytearray(przej.ravel().tobytes())
    idx = []
    for x, y in punkty:
        kom = planer._komorka_startu(s, (x, y))         # punkt za blisko przeszkody: najblizsza przejezdna komorka
        idx.append(None if kom is None else kom[0] * nx + kom[1])
    n = len(punkty)
    D = np.full((n, n), np.inf)
    for i, a in enumerate(idx):
        if a is None:
            continue
        Di, _, _ = pl.dijkstra(przej_b, nx, koszt, [(0.0, a, 0)], -1, planer.mapa.k)
        for j, b in enumerate(idx):
            if b is not None:
                D[i, j] = Di[b]
    return 0.5 * (D + D.T)


def kolejnosc(D):
    """Kolejnosc odwiedzin punktow 1..n-1 (0 = start): najblizszy sasiad, potem 2-opt dla trasy otwartej
    (bez powrotu). Punkty nieosiagalne ze startu sa pomijane. Zwraca (kolejnosc, dlugosc [m])."""
    n = len(D)
    zostalo = [j for j in range(1, n) if np.isfinite(D[0, j])]
    trasa = [0]
    while zostalo:
        j = min(zostalo, key=lambda q: (D[trasa[-1], q], q))
        trasa.append(j)
        zostalo.remove(j)
    m = len(trasa) - 1
    poprawa = True
    while poprawa:
        poprawa = False
        for i in range(1, m):
            for k in range(i + 1, m + 1):
                a, b, c = trasa[i - 1], trasa[i], trasa[k]
                zysk = D[a, c] - D[a, b]
                if k < m:
                    d = trasa[k + 1]
                    zysk += D[b, d] - D[c, d]
                if zysk < -1e-9:
                    trasa[i:k + 1] = trasa[i:k + 1][::-1]
                    poprawa = True
    dl = float(sum(D[a, b] for a, b in zip(trasa[:-1], trasa[1:])))
    return trasa[1:], dl


def plan_trasy(planer, wezly, start=(0.0, 0.0)):
    """Kolejnosc wezlow: (lista wezlow w kolejnosci, lista wezlow nieosiagalnych, dlugosc trasy [m])."""
    D = odleglosci(planer, [start] + [(w["x"], w["y"]) for w in wezly])
    kol, dl = kolejnosc(D)
    ok = set(kol)
    return [wezly[j - 1] for j in kol], [w for j, w in enumerate(wezly, start=1) if j not in ok], dl


def rysuj_plan(mapa, kolej, nieosiagalne, sciezka, tytul=""):
    """Rysunek trasy: mapa, wezly z numerami w kolejnosci odwiedzin, linia kolejnosci (nie tor jazdy)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    s = sk.dostepne(mapa)
    k = mapa.k
    ny, nx = s["wol"].shape
    rgb = np.full((ny, nx, 3), 0.86)
    rgb[s["wol"]] = 1.0
    rgb[s["zaj"]] = 0.12
    img = np.transpose(rgb, (1, 0, 2))[:, ::-1]
    xa, ya = mapa.p0 + s["x0"] * k, mapa.p0 + s["y0"] * k
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.imshow(img, origin="lower", extent=(-(ya + ny * k), -ya, xa, xa + nx * k), interpolation="nearest")
    u = [0.0] + [-w["y"] for w in kolej]
    v = [0.0] + [w["x"] for w in kolej]
    ax.plot(u, v, "-", color="tab:red", lw=1.0, alpha=0.7, label="kolejnosc odwiedzin")
    ax.plot(u[1:], v[1:], "o", color="#1f4e9c", ms=5, label=f"wezly ({len(kolej)}; numer = kolejnosc)")
    for nr, w in enumerate(kolej, start=1):
        ax.annotate(f"{nr}", (-w["y"], w["x"]), xytext=(3, 3), textcoords="offset points", fontsize=7)
    if nieosiagalne:
        ax.plot([-w["y"] for w in nieosiagalne], [w["x"] for w in nieosiagalne], "x", color="0.4",
                label=f"nieosiagalne ({len(nieosiagalne)})")
    ax.plot(0, 0, "^", color="tab:green", ms=9, label="start")
    iy, ix = np.nonzero(s["pokoj"] | s["ok"])
    ax.set_xlim(-(ya + (iy.max() + 1) * k) - 0.3, -(ya + iy.min() * k) + 0.3)
    ax.set_ylim(xa + ix.min() * k - 0.3, xa + (ix.max() + 1) * k + 0.3)
    ax.set_aspect("equal")
    ax.set_xlabel("w prawo [m]")
    ax.set_ylabel("do przodu [m]")
    ax.set_title(f"Plan pomiaru Wi-Fi{': ' + tytul if tytul else ''}", fontsize=10)
    ax.legend(loc="lower left", fontsize=8)
    fig.savefig(sciezka, dpi=120, bbox_inches="tight")
    plt.close(fig)
    return sciezka


# ---------------------------------------------------------------- przejazd
def utworz_miernik(args):
    """Miernik Wi-Fi (symulator podmienia te funkcje na model sygnalu)."""
    return wifi.Miernik(args.interfejs, ping=not args.bez_pingu, iperf=args.iperf, skan_sieci=args.skan_sieci)


class PrzejazdWifi(eks.Eksploracja):
    """Petla jazdy, pilnowanie drogi i zapis z eksploracji; inne cele (wezly siatki) i pomiar Wi-Fi."""

    def __init__(self, args, naped, zyro, lidar, mapa, wezly, miernik):
        super().__init__(args, naped, zyro, lidar)
        self.mapa = mapa
        self.planer = pl.Planer(mapa, kierunki=args.kierunki, margines=args.margines,
                                max_promien=args.max_promien, max_odcinek=args.max_odcinek)
        self.planer.tolerancja_punktu = args.tolerancja
        self.wezly = wezly
        self.miernik = miernik
        self.wezel = None
        self.wybieg = 1.0               # [st.] obrot robota po wylaczeniu silnikow (uczony w obroc)
        self.pomiary, self.probki, self.sieci = [], [], []
        self.faza = "lokalizacja startowa"

    def obroc(self, kat_deg):
        """Obrot w miejscu o kat_deg (dodatni = w lewo) wedlug zyroskopu, z kompensacja wybiegu. Po wylaczeniu
        silnikow robot obraca sie jeszcze chwile: w eksploracji z 11.12.2026 korekty kursu o 3-4 st. konczyly
        sie 2-4 st. za celem (kurs -3,4 -> +3,6 st.), a przejazd po wezlach koryguje kurs czesciej i kurs
        zaczynal sie wahac coraz mocniej (symulacja). Silniki staja wiec wczesniej o wybieg zmierzony
        w poprzednich obrotach (self.wybieg), ale najpozniej po 40% obrotu. Poza tym jak Eksploracja.obroc."""
        yaw0 = self.zyro.kurs()
        cel = yaw0 + kat_deg
        prog = max(1.0, min(self.wybieg, 0.6 * abs(kat_deg)))
        self.zyro.ustaw_postoj(False)
        t0 = czas()
        blad_stop = None
        try:
            while czas() - t0 < 4.0:
                self.sprawdz_temp()
                if not self.zyro.swiezy():
                    break
                blad = cel - self.zyro.kurs()
                if abs(blad) < prog:
                    blad_stop = abs(blad)
                    break
                moc = max(eks.MOC_OBROTU, self.moc_obrotu_min) if abs(blad) > 8 else self.moc_obrotu_min
                self.naped.ustaw(0.0, 0.0, math.copysign(moc, blad), 0.0)
                czekaj(0.01)
        finally:
            self.naped.stop()
        czekaj(0.3)
        obrot = self.zyro.kurs() - yaw0
        if blad_stop is not None:
            wybieg = (obrot - kat_deg) * math.copysign(1.0, kat_deg) + blad_stop   # obrot po zatrzymaniu silnikow
            self.wybieg = min(10.0, max(1.0, 0.5 * self.wybieg + 0.5 * wybieg))
        if abs(obrot) < 0.3 * abs(kat_deg) and self.moc_obrotu_min < 0.55:
            self.moc_obrotu_min += 0.05          # robot ledwo sie obrocil: za mala moc (opory kol)
            print(f"      obrot za slaby - zwiekszam moc obrotu do {self.moc_obrotu_min:.2f}")
        return obrot

    def dodaj_klatke(self, *a, **kw):
        super().dodaj_klatke(*a, **kw)
        self.klatki[-1]["wezel"] = self.wezel["id"] if self.wezel else None

    def lokalizacja_startowa(self):
        """Kalibracja zyroskopu, skan na starcie i dopasowanie do mapy w szerokim oknie wokol --start."""
        x, y, kurs = self.args.start
        przewid = (x, y, math.radians(kurs))
        print(f"Kalibracja zyroskopu i skan startowy ({eks.SKAN_STARTU:.0f} s) - nie dotykaj robota...")
        self.zyro.ustaw_postoj(True)
        i0, t0 = self.lidar.liczba(), czas()
        bias = self.zyro.kalibruj(eks.SKAN_STARTU)
        i1, t1 = self.lidar.liczba(), czas()
        self.wynik["bias_zyro_dps"] = round(bias, 4)
        px, py = self.punkty(i0, i1)
        dop = self.mapa.dopasuj(px, py, przewid, None, s_wzdl=0.3, s_pop=0.3, okno=slam.SZEROKIE)
        if dop["zgodnosc"] < slam.MIN_ZGODNOSC:
            raise SystemExit(f"Skan startowy nie pasuje do mapy (zgodnosc {dop['zgodnosc']:.2f}). Postaw robota "
                             "tam, gdzie zaczynal eksploracje, przodem w tym samym kierunku, albo podaj --start X Y KURS.")
        self.poza = dop["poza"]
        self.offset_kursu = self.poza[2] - math.radians(self.zyro.kurs())
        self.dodaj_klatke(i0, i1, t0, t1, self.poza, dop, przewid)
        print(f"Polozenie startowe ({self.poza[0]:+.2f}, {self.poza[1]:+.2f}) m, kurs "
              f"{math.degrees(self.poza[2]):+.1f} st., zgodnosc {dop['zgodnosc']:.2f}")

    def zmierz(self, w, powod, postojow):
        """Robot stoi przy wezle w: seria pomiarow Wi-Fi w biezacym polozeniu."""
        self.naped.stop()
        self.zyro.ustaw_postoj(True)
        czekaj(SPOKOJ_POMIARU)
        x, y, _ = self.poza
        t0 = self.t()
        wynik = self.miernik.zmierz(self.args.probki, self.args.odstep, czekaj=czekaj, czas=czas)
        pr = wynik["probki"]
        for p in pr:
            self.probki.append({"wezel": w["id"], "t_s": round(t0 + p.pop("t_s"), 3), **p})
        for s_ in wynik.get("sieci", []):
            self.sieci.append({"wezel": w["id"], "t_s": round(t0, 1), **s_})
        r = wifi.podsumuj(pr, "rssi_dbm")
        bssid = Counter(p.get("bssid") for p in pr if p.get("bssid"))
        sr = {kl: wifi.podsumuj(pr, kl)["srednia"] for kl in ("tx_mbit", "rx_mbit", "jakosc")}
        dodatki = {kl: wynik.get(kl) for kl in ("utracone_proc", "rtt_sr_ms", "rtt_max_ms", "iperf_nad_mbit",
                                                "iperf_odb_mbit") if kl in wynik}
        self.pomiary.append({
            **self._wezel_opis(w), "status": "zmierzony" if r["n"] else "brak odczytu", "powod": powod,
            "x": round(x, 3), "y": round(y, 3), "odl_od_wezla_m": round(math.hypot(x - w["x"], y - w["y"]), 3),
            "t_s": round(t0, 1), "postojow_dojazdu": postojow, "probek": r["n"],
            "rssi_srednia_dbm": r["srednia"], "rssi_mediana_dbm": r["mediana"], "rssi_odch_db": r["odch"],
            "rssi_min_dbm": r["min"], "rssi_max_dbm": r["max"],
            "tx_srednia_mbit": sr["tx_mbit"], "rx_srednia_mbit": sr["rx_mbit"], "jakosc_srednia": sr["jakosc"],
            "freq_mhz": next((p.get("freq_mhz") for p in pr if p.get("freq_mhz")), None),
            "bssid": bssid.most_common(1)[0][0] if bssid else None, "bssid_rozne": len(bssid),
            "ssid": next((p.get("ssid") for p in pr if p.get("ssid")), None), **dodatki})
        return r

    @staticmethod
    def _wezel_opis(w):
        return {"wezel": w["id"], "wiersz": w.get("wiersz"), "kolumna": w.get("kolumna"),
                "x_wezla": w["x"], "y_wezla": w["y"]}

    def uruchom(self, folder):
        self.folder = folder
        self.t_ref = czas()
        self.wynik["t_ref_monotonic"] = self.t_ref
        if not self.args.bez_kalibracji:
            self.kalibruj_jazde()          # robot przesuwa sie najwyzej o kilka cm; okno lokalizacji ma +-0,6 m
            self.faza = "lokalizacja startowa"
        self.lokalizacja_startowa()
        self.planer.odwiedz(self.poza)
        powod = "wszystkie wezly odwiedzone"
        for nr, w in enumerate(self.wezly, start=1):
            self.wezel = w
            self.planer.cel_punktu = (w["x"], w["y"])
            self.planer.poprzedni = None
            self.historia.clear()
            self.utkniecia = 0
            n0 = len(self.klatki)
            print(f"--- wezel {w['id']} ({nr}/{len(self.wezly)}): ({w['x']:+.2f}, {w['y']:+.2f}) m")
            koniec = self.petla("punkt", MAX_POSTOJOW_WEZLA)
            d = math.hypot(self.poza[0] - w["x"], self.poza[1] - w["y"])
            if koniec.startswith(PRZERYWAJACE):
                self.pomiary.append({**self._wezel_opis(w), "status": "pominiety", "powod": koniec})
                powod = f"przerwano przy wezle {w['id']}: {koniec}"
                break
            if d > MAX_ODLEGLOSC_POMIARU:
                self.pomiary.append({**self._wezel_opis(w), "status": "pominiety", "x": round(self.poza[0], 3),
                                     "y": round(self.poza[1], 3), "odl_od_wezla_m": round(d, 3),
                                     "powod": f"{koniec} (robot {d:.2f} m od wezla)"})
                print(f"      wezel pominiety: {koniec} (robot {d:.2f} m od wezla)")
                continue
            r = self.zmierz(w, koniec, len(self.klatki) - n0)
            print(f"      pomiar {d * 100:.0f} cm od wezla: RSSI {r['srednia']} dBm (odch. {r['odch']} dB, "
                  f"{r['n']} probek)")
        self.wezel = None
        self.wynik["powod"] = powod
        print(f"Koniec pomiarow: {powod}.")
        zgubiony = any(s_ in powod for s_ in ("zgubil", "awaryjny", "przerwano (q)"))
        if not self.args.bez_powrotu and not zgubiony:
            print("Powrot na start...")
            self.planer.poprzedni = None
            self.wynik["powrot"] = self.petla("start", eks.MAX_POSTOJOW_POWROTU)
            print(f"Powrot: {self.wynik['powrot']}.")
            if abs(math.degrees(self.kurs_mapy())) > eks.PROG_OBROTU:
                self.obroc(-math.degrees(self.kurs_mapy()))


def _zapisz_csv(sciezka, wiersze):
    if not wiersze:
        return
    klucze = list(dict.fromkeys(k for w in wiersze for k in w))
    with open(sciezka, "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=klucze)
        wr.writeheader()
        for r in wiersze:
            wr.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})


def zapisz(folder, prz, args, eksploracja, plan):
    """Dane jak po eksploracji (punkty, imu, klatki, ruchy, sterowanie, info.json) i pomiary Wi-Fi."""
    info = eks.zapisz(folder, prz, args)
    _zapisz_csv(folder / "pomiary.csv", prz.pomiary)
    _zapisz_csv(folder / "probki.csv", prz.probki)
    _zapisz_csv(folder / "sieci.csv", prz.sieci)
    zm = [p for p in prz.pomiary if p.get("status") == "zmierzony"]
    info["wifi"] = {
        "eksploracja": eksploracja.name, "eksploracja_sciezka": str(eksploracja.resolve()),
        "miernik": prz.miernik.opis(), "probki_na_wezel": args.probki, "odstep_s": args.odstep,
        "tolerancja_m": args.tolerancja, "max_odleglosc_pomiaru_m": MAX_ODLEGLOSC_POMIARU, "start": args.start,
        "wezlow_w_planie": len(plan["kolejnosc"]), "nieosiagalne": [w["id"] for w in plan["nieosiagalne"]],
        "kolejnosc": [w["id"] for w in plan["kolejnosc"]], "dlugosc_trasy_plan_m": round(plan["dlugosc"], 2),
        "zmierzonych": len(zm), "pominietych": sum(p.get("status") == "pominiety" for p in prz.pomiary),
        "bssid": sorted({p["bssid"] for p in zm if p.get("bssid")}),
        "odl_od_wezla_m": {"mediana": float(np.median([p["odl_od_wezla_m"] for p in zm])) if zm else None,
                           "max": max((p["odl_od_wezla_m"] for p in zm), default=None)},
    }
    (folder / "info.json").write_text(json.dumps(info, indent=2, ensure_ascii=False), encoding="utf-8")
    return info


def argumenty(argv=None):
    p = argparse.ArgumentParser(description="Przejazd robota FARO po wezlach siatki z pomiarem Wi-Fi.")
    p.add_argument("eksploracja", nargs="?", type=Path, default=None,
                   help="folder eksploracji z mapa (domyslnie najnowszy dane/eksploracja_*)")
    p.add_argument("--tylko-plan", action="store_true", help="bez jazdy: kolejnosc wezlow i plan_trasy.png")
    p.add_argument("--krok", type=float, default=None, help="zbuduj siatke od nowa z tym krokiem [m]")
    p.add_argument("--krok-x", type=float, default=None, help="krok siatki wzdluz osi x mapy [m]")
    p.add_argument("--krok-y", type=float, default=None, help="krok siatki wzdluz osi y mapy [m]")
    p.add_argument("--start", type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=("X", "Y", "KURS"),
                   help="przyblizone polozenie startowe w ukladzie mapy [m, m, st.] (domyslnie start eksploracji)")
    p.add_argument("--probki", type=int, default=wifi.PROBKI, help="odczytow RSSI w kazdym wezle")
    p.add_argument("--odstep", type=float, default=wifi.ODSTEP, help="odstep miedzy odczytami [s]")
    p.add_argument("--interfejs", default=wifi.INTERFEJS)
    p.add_argument("--bez-pingu", action="store_true", help="bez pingu do bramy w wezlach")
    p.add_argument("--iperf", default=None, help="adres serwera iperf3: test przepustowosci w kazdym wezle")
    p.add_argument("--skan-sieci", action="store_true", help="w kazdym wezle skan wszystkich sieci (sudo -n iw scan)")
    p.add_argument("--tolerancja", type=float, default=pl.TOLERANCJA_PUNKTU, help="jak blisko wezla stanac [m]")
    p.add_argument("--krokowo", action="store_true", help="przed kazdym odcinkiem mapa w znakach i potwierdzenie")
    p.add_argument("--tak", action="store_true", help="start bez pytania o Enter")
    p.add_argument("--max-czas", type=float, default=MAX_CZAS, help="limit czasu przejazdu [min]")
    p.add_argument("--bez-powrotu", action="store_true", help="nie wracaj na start po pomiarach")
    p.add_argument("--podglad", action="store_true", help="po kazdym postoju rysuj podglad.png (wolniej)")
    p.add_argument("--bez-kalibracji", action="store_true",
                   help="bez kalibracji jazdy na starcie; balans kol z eksploracji (info.json), jesli tam jest")
    p.add_argument("--kierunki", type=int, choices=(4, 8), default=8)
    p.add_argument("--margines", type=float, default=pl.MARGINES, help="odstep od przeszkod przy planowaniu [m]")
    p.add_argument("--max-odcinek", type=float, default=pl.MAX_ODCINEK, help="najdluzszy odcinek jazdy [m]")
    p.add_argument("--max-promien", type=float, default=pl.MAX_PROMIEN)
    p.add_argument("--zasieg", type=float, default=None, help="zasieg mapy [m] (domyslnie jak w eksploracji)")
    p.add_argument("--dane", type=Path, default=FOLDER_DANYCH, help="folder na wyniki")
    p.add_argument("--max-temp", type=float, default=eks.MAX_TEMP)
    return p.parse_args(argv)


def _przerwij(signum, frame):
    raise KeyboardInterrupt


def przygotuj(args):
    """Mapa, wezly i kolejnosc (bez sprzetu)."""
    folder = args.eksploracja
    if folder is None:
        lista = sorted(FOLDER_DANYCH.glob("eksploracja_*"))
        if not lista:
            raise SystemExit(f"Brak eksploracji w {FOLDER_DANYCH}")
        folder = lista[-1]
    folder = Path(folder)
    t0 = czas()
    mapa, info = odtworz_mape(folder, args.zasieg)
    if args.zasieg is None:
        args.zasieg = mapa.zasieg
    dom = (args.krok, args.krok) if args.krok else sk.KROK_SIATKI
    krok_arg = None if not (args.krok or args.krok_x or args.krok_y) else (args.krok_x or dom[0], args.krok_y or dom[1])
    wezly, krok = wezly_siatki(folder, mapa, krok_arg)
    planer = pl.Planer(mapa, kierunki=args.kierunki, margines=args.margines, max_promien=args.max_promien)
    start = (args.start[0], args.start[1])
    kolej, nieos, dl = plan_trasy(planer, wezly, start)
    print(f"Mapa z {folder.name}: {len(wezly)} wezlow (krok {sk.opis_kroku(krok)}), do odwiedzenia {len(kolej)}, "
          f"nieosiagalnych {len(nieos)}; trasa ok. {dl:.1f} m (przygotowanie {czas() - t0:.1f} s)")
    return folder, mapa, {"kolejnosc": kolej, "nieosiagalne": nieos, "dlugosc": dl, "krok": krok,
                          "balans": info.get("robot", {}).get("BALANS")}


def main(argv=None):
    args = argumenty(argv)
    eksploracja, mapa, plan = przygotuj(args)
    if args.tylko_plan:
        sc = rysuj_plan(mapa, plan["kolejnosc"], plan["nieosiagalne"], eksploracja / "plan_trasy.png",
                        eksploracja.name)
        print("Zapisano:", sc)
        print("Kolejnosc wezlow:", " ".join(str(w["id"]) for w in plan["kolejnosc"]))
        return None
    for nazwa in ("SIGHUP", "SIGTERM"):
        if hasattr(signal, nazwa):
            signal.signal(getattr(signal, nazwa), _przerwij)
    miernik = utworz_miernik(args)
    print("Miernik Wi-Fi:", miernik.opis())
    proba = miernik.probka()
    if proba.get("rssi_dbm") is None:
        print("UWAGA: brak odczytu RSSI (karta nie jest polaczona z siecia albo nie ma programu iw).")
    else:
        print(f"Odczyt probny: RSSI {proba['rssi_dbm']} dBm, siec {proba.get('ssid')} ({proba.get('bssid')}), "
              f"{proba.get('freq_mhz')} MHz")
    print("Przed startem:", robot.throttled(), f"temperatura {robot.temperatura()} st. C")
    naped = robot.Naped()
    naped.stop()
    zyro = robot.Zyroskop()
    lidar = robot.Lidar()
    zyro.start()
    lidar.start()
    if args.bez_kalibracji and plan["balans"]:
        naped.balans.update(plan["balans"])
        print(f"Balans kol z eksploracji: przod {naped.balans['przod']:+.3f}, tyl {naped.balans['tyl']:+.3f}")
    prz = PrzejazdWifi(args, naped, zyro, lidar, mapa, plan["kolejnosc"], miernik)
    folder = args.dane / f"wifi_{datetime.now():%Y%m%d_%H%M%S}"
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
        print(f"Robot objedzie {len(plan['kolejnosc'])} wezlow i w kazdym zmierzy Wi-Fi ({args.probki} odczytow "
              f"co {args.odstep} s). Robot musi stac tam, gdzie zaczynal eksploracje, przodem w tym samym "
              "kierunku. Ctrl+C = natychmiastowy stop.")
        if not args.tak:
            input("Enter = start, Ctrl+C = przerwij: ")
        prz.uruchom(folder)
    except KeyboardInterrupt:
        prz.wynik["powod"] = "przerwano (Ctrl+C)"
        print("\nPrzerwano.")
    except eks.PrzegrzanieError as e:
        prz.wynik["powod"] = f"przerwano: {e}"
        print(f"\nPRZERWANO: {e}. Robot zatrzymany, dane zapisane.")
    finally:
        naped.stop()
        zyro.koniec.set()
        lidar.koniec.set()
        lidar.join(timeout=5)
        zyro.join(timeout=2)
        naped.zamknij()
        prz.wynik["throttled_po"] = robot.throttled()
        prz.wynik["temp_max_C"] = prz.temp_max
        if prz.t_ref is not None:
            info = zapisz(folder, prz, args, eksploracja, plan)
            wf = info["wifi"]
            print(f"Zapisano dane: {folder} ({wf['zmierzonych']} wezlow zmierzonych, {wf['pominietych']} pominietych, "
                  f"czas {info['wyniki']['czas_s']} s)")
            if wf["zmierzonych"] >= 3:
                try:
                    import mapa_wifi
                    mapa_wifi.zbuduj(folder)
                except Exception as e:      # mapa nie jest potrzebna do zapisu pomiarow
                    print(f"Nie udalo sie zbudowac mapy pokrycia ({e}). Pomiary sa zapisane - mape mozna zrobic "
                          f"pozniej:\n  uv run python mapowanie/mapa_wifi.py {folder}")
            print("Kopia na laptopa (PowerShell):\n"
                  f"  scp -r tymon@faro.local:~/FARO/src/dane/{folder.name} "
                  "C:\\Users\\Tymon\\Desktop\\FARO\\src\\dane\\")
    return folder


if __name__ == "__main__":
    main()
