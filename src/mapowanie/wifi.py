"""Pomiar parametrow sieci Wi-Fi wbudowana karta Raspberry Pi (Pi 3 B: uklad BCM43438, interfejs wlan0).

Robot stoi w wezle siatki i wykonuje serie odczytow, bo pojedynczy odczyt RSSI zmienia sie w czasie
(Kaemarungsi i Krishnamurthy 2004). W kazdej probce:
  - `iw dev wlan0 link`: RSSI polaczenia z punktem dostepowym [dBm] (pole "signal"), predkosci nadawania
    i odbioru [Mbit/s], czestotliwosc kanalu [MHz], SSID i BSSID,
  - /proc/net/wireless: jakosc lacza (link, w skali sterownika) i poziom sygnalu [dBm] (zapas, gdy `iw`
    nie dziala); poziom szumu sterownik brcmfmac zwykle podaje jako -256 (brak), wtedy jest pomijany.
Raz na wezel (opcjonalnie):
  - ping do bramy domyslnej: sredni czas odpowiedzi [ms] i odsetek utraconych pakietow,
  - iperf3 do wskazanego serwera (np. laptop z `iperf3 -s`): przepustowosc [Mbit/s],
  - skan sieci (`sudo -n iw dev wlan0 scan`): RSSI wszystkich widocznych punktow dostepowych.
`iw` nie wymaga uprawnien administratora do odczytu polaczenia, ale lezy w /usr/sbin, ktorego nie ma
w PATH zwyklego uzytkownika, dlatego sciezka jest szukana takze tam.

Uruchomienie samego pomiaru (robot stoi, z folderu src):
    uv run python mapowanie/wifi.py                 # 10 probek co 0,5 s i ping do bramy
    uv run python mapowanie/wifi.py --probki 20 --skan-sieci
"""
import argparse
import json
import math
import re
import shutil
import subprocess
import time
from pathlib import Path

INTERFEJS = "wlan0"
PROBKI = 10             # tyle odczytow w kazdym wezle
ODSTEP = 0.5            # [s] miedzy odczytami
PING_ILE = 5            # pakietow ping na wezel
PING_ODSTEP = 0.2       # [s] (0,2 s to najkrotszy odstep dozwolony bez uprawnien administratora)
IPERF_CZAS = 10          # [s] czas testu przepustowosci


def _sciezka(program):
    """Pelna sciezka programu (takze z /usr/sbin i /sbin, ktorych zwykly uzytkownik nie ma w PATH)."""
    for p in (shutil.which(program), f"/usr/sbin/{program}", f"/sbin/{program}"):
        if p and Path(p).exists():
            return p
    return None


def _uruchom(polecenie, limit=10.0):
    """Wyjscie polecenia albo None (brak programu, blad, przekroczony czas)."""
    try:
        w = subprocess.run(polecenie, capture_output=True, text=True, timeout=limit)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return w.stdout if w.returncode == 0 else None


def _liczba(tekst, wzor):
    m = re.search(wzor, tekst)
    return float(m.group(1)) if m else None


def parsuj_iw_link(tekst):
    """Wyjscie `iw dev <if> link` -> slownik; {"polaczony": False}, gdy karta nie jest polaczona."""
    if tekst is None or "Connected to" not in tekst:
        return {"polaczony": False}
    m = re.search(r"Connected to ([0-9a-fA-F:]{17})", tekst)
    ssid = re.search(r"^\s*SSID: (.*)$", tekst, re.M)
    return {"polaczony": True, "bssid": m.group(1).lower() if m else None,
            "ssid": ssid.group(1).strip() if ssid else None,
            "freq_mhz": _liczba(tekst, r"freq: ([\d.]+)"),
            "rssi_dbm": _liczba(tekst, r"signal: (-?\d+(?:\.\d+)?) dBm"),
            "tx_mbit": _liczba(tekst, r"tx bitrate: ([\d.]+) MBit/s"),
            "rx_mbit": _liczba(tekst, r"rx bitrate: ([\d.]+) MBit/s")}


def parsuj_proc_wireless(tekst, interfejs=INTERFEJS):
    """Wiersz interfejsu z /proc/net/wireless -> {jakosc, poziom_dbm, szum_dbm} (None, gdy brak)."""
    if tekst:
        for linia in tekst.splitlines():
            if linia.strip().startswith(interfejs + ":"):
                pola = linia.split(":", 1)[1].split()
                try:
                    jakosc, poziom, szum = (float(p.rstrip(".")) for p in pola[1:4])
                except (ValueError, IndexError):
                    break
                return {"jakosc": jakosc, "poziom_dbm": poziom if poziom != 0 else None,
                        "szum_dbm": szum if -200 < szum < 0 else None}
    return {"jakosc": None, "poziom_dbm": None, "szum_dbm": None}


def parsuj_ping(tekst):
    """Podsumowanie `ping` -> {utracone_proc, rtt_sr_ms, rtt_max_ms}."""
    if not tekst:
        return {"utracone_proc": None, "rtt_sr_ms": None, "rtt_max_ms": None}
    m = re.search(r"= ([\d.]+)/([\d.]+)/([\d.]+)/([\d.]+) ms", tekst)
    return {"utracone_proc": _liczba(tekst, r"([\d.]+)% packet loss"),
            "rtt_sr_ms": float(m.group(2)) if m else None, "rtt_max_ms": float(m.group(3)) if m else None}


def parsuj_skan(tekst):
    """Wyjscie `iw dev <if> scan` -> lista {bssid, ssid, freq_mhz, rssi_dbm}."""
    sieci = []
    if not tekst:
        return sieci
    for blok in re.split(r"^BSS ", tekst, flags=re.M)[1:]:
        m = re.match(r"([0-9a-fA-F:]{17})", blok)
        ssid = re.search(r"^\s*SSID: (.*)$", blok, re.M)
        sieci.append({"bssid": m.group(1).lower() if m else None, "ssid": ssid.group(1).strip() if ssid else "",
                      "freq_mhz": _liczba(blok, r"freq: ([\d.]+)"),
                      "rssi_dbm": _liczba(blok, r"signal: (-?[\d.]+) dBm")})
    return sieci


def brama_domyslna():
    """Adres bramy domyslnej z `ip route` (albo None)."""
    ip = _sciezka("ip")
    wyj = _uruchom([ip, "route", "show", "default"], 3.0) if ip else None
    m = re.search(r"default via (\S+)", wyj or "")
    return m.group(1) if m else None


class Miernik:
    """Pomiar w jednym miejscu: seria probek (iw link + /proc/net/wireless) i testy raz na wezel."""

    def __init__(self, interfejs=INTERFEJS, ping=True, iperf=None, skan_sieci=False):
        self.interfejs = interfejs
        self.iw = _sciezka("iw")
        self.ping_cel = brama_domyslna() if ping else None
        self.iperf = iperf
        self.skan_sieci = skan_sieci

    def opis(self):
        return {"interfejs": self.interfejs, "iw": self.iw, "ping_do": self.ping_cel, "iperf_do": self.iperf,
                "skan_sieci": self.skan_sieci}

    def probka(self):
        """Jeden odczyt: slownik z RSSI [dBm] i pozostalymi parametrami (None, gdy niedostepne)."""
        link = parsuj_iw_link(_uruchom([self.iw, "dev", self.interfejs, "link"], 3.0) if self.iw else None)
        try:
            proc = Path("/proc/net/wireless").read_text()
        except OSError:
            proc = None
        p = parsuj_proc_wireless(proc, self.interfejs)
        if link.get("rssi_dbm") is None and p["poziom_dbm"] is not None:
            link["rssi_dbm"] = p["poziom_dbm"]                 # zapas: poziom z /proc/net/wireless
        return {**link, "jakosc": p["jakosc"], "szum_dbm": p["szum_dbm"]}

    def ping(self):
        if not self.ping_cel:
            return {}
        wyj = _uruchom(["ping", "-n", "-q", "-c", str(PING_ILE), "-i", str(PING_ODSTEP), "-W", "1", self.ping_cel],
                       PING_ILE * PING_ODSTEP + 5)
        return parsuj_ping(wyj)

    def przepustowosc(self):
        if not self.iperf:
            return {}
        iperf = _sciezka("iperf3")
        wyj = _uruchom([iperf, "-c", self.iperf, "-t", str(IPERF_CZAS), "-J"], IPERF_CZAS + 10) if iperf else None
        try:
            d = json.loads(wyj)["end"]
            return {"iperf_nad_mbit": round(d["sum_sent"]["bits_per_second"] / 1e6, 2),
                    "iperf_odb_mbit": round(d["sum_received"]["bits_per_second"] / 1e6, 2)}
        except (TypeError, ValueError, KeyError):
            return {"iperf_nad_mbit": None, "iperf_odb_mbit": None}

    def sieci(self):
        if not self.skan_sieci or not self.iw:
            return []
        return parsuj_skan(_uruchom(["sudo", "-n", self.iw, "dev", self.interfejs, "scan"], 15.0))

    def zmierz(self, probki=PROBKI, odstep=ODSTEP, czekaj=time.sleep, czas=time.monotonic):
        """Seria probek co `odstep` s, potem testy raz na wezel. Zwraca {probki: [...], ...}."""
        lista, t0 = [], czas()
        for i in range(probki):
            p = self.probka()
            p["t_s"] = round(czas() - t0, 3)
            lista.append(p)
            if i < probki - 1:
                czekaj(max(0.0, t0 + (i + 1) * odstep - czas()))
        return {"probki": lista, **self.ping(), **self.przepustowosc(), "sieci": self.sieci()}


def podsumuj(probki, klucz="rssi_dbm"):
    """Statystyki serii: liczba waznych probek, srednia, mediana, odchylenie standardowe, min, max."""
    v = sorted(p[klucz] for p in probki if p.get(klucz) is not None)
    if not v:
        return {"n": 0, "srednia": None, "mediana": None, "odch": None, "min": None, "max": None}
    n = len(v)
    sr = sum(v) / n
    med = v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])
    odch = math.sqrt(sum((x - sr) ** 2 for x in v) / (n - 1)) if n > 1 else 0.0
    return {"n": n, "srednia": round(sr, 2), "mediana": med, "odch": round(odch, 2), "min": v[0], "max": v[-1]}


def main(argv=None):
    p = argparse.ArgumentParser(description="Pomiar parametrow sieci Wi-Fi w miejscu, w ktorym stoi robot.")
    p.add_argument("--interfejs", default=INTERFEJS)
    p.add_argument("--probki", type=int, default=PROBKI)
    p.add_argument("--odstep", type=float, default=ODSTEP)
    p.add_argument("--bez-pingu", action="store_true")
    p.add_argument("--iperf", default=None, help="adres serwera iperf3 (np. laptop z 'iperf3 -s')")
    p.add_argument("--skan-sieci", action="store_true", help="skan wszystkich sieci (sudo -n iw scan)")
    a = p.parse_args(argv)
    m = Miernik(a.interfejs, ping=not a.bez_pingu, iperf=a.iperf, skan_sieci=a.skan_sieci)
    print("Miernik:", m.opis())
    w = m.zmierz(a.probki, a.odstep)
    for pr in w["probki"]:
        print(f"  t={pr['t_s']:5.2f} s  RSSI {pr.get('rssi_dbm')} dBm  tx {pr.get('tx_mbit')} Mbit/s  "
              f"jakosc {pr.get('jakosc')}")
    print("RSSI:", podsumuj(w["probki"]))
    print({k: v for k, v in w.items() if k not in ("probki", "sieci")})
    for s in w["sieci"]:
        print(f"  {s['ssid'] or '(ukryta)':24s} {s['bssid']}  {s['freq_mhz']} MHz  {s['rssi_dbm']} dBm")
    return w


if __name__ == "__main__":
    main()
