"""Probna eksploracja: pierwsza jazda robota z metoda granic i raport pokrycia pokoju.

Robot sam objezdza pomieszczenie (eksploracja.py, bez Wi-Fi i bez siatki pomiarowej). Ten skrypt
dodaje trzy rzeczy: ostrozne ustawienia na pierwszy raz, kontrole przed startem i raport pokrycia, czyli
odpowiedz na pytanie, czy robot zobaczyl i odwiedzil kazde miejsce, do ktorego mogl dojechac.

Uzycie (z folderu src, na robocie):
    uv run python mapowanie/eksploracja_probna.py                  # ostrozny profil, Enter = start
    uv run python mapowanie/eksploracja_probna.py --krokowo        # przed kazdym odcinkiem mapa i Enter
    uv run python mapowanie/eksploracja_probna.py --pelna          # ustawienia domyslne eksploracja.py
    uv run python mapowanie/eksploracja_probna.py --raport dane/eksploracja_XXXX   # sam raport
Wszystkie inne opcje sa takie jak w eksploracja.py (--help tamtego skryptu), np. --max-czas 10.
Ostrozny profil: odcinki do 0,60 m i limit 5 minut. Opcje podane w wierszu polecen go nadpisuja.

Raport (pokrycie.png i pokrycie.json w folderze eksploracji) liczy sie tylko z mapy robota, bez prawdy
o pokoju, wiec dziala tak samo na prawdziwym robocie i w symulatorze:
  - zobaczone: powierzchnia komorek, ktore lidar choc raz widzial;
  - dostepne: miejsca, w ktorych moze stac srodek lidaru i do ktorych da sie dojechac ze startu
    (siatka.dostepne, ta sama przestrzen konfiguracji co przy planowaniu);
  - odwiedzone: dostepne miejsca nie dalej niz PROMIEN_ODWIEDZIN od toru robota (odcinki proste
    miedzy kolejnymi postojami);
  - pozostale granice: wolne komorki sasiadujace z niewidzianymi (planowanie.Planer._granice, bez czarnej
    listy), czyli miejsca, ktorych robot jeszcze nie obejrzal;
  - domykanie pokrycia: ile postojow i czasu zajelo, jakie miejsca zostaly i dlaczego (info.json);
  - jakosc lokalizacji: zgodnosc dopasowania skanow i najwieksza poprawka polozenia po dopasowaniu.
Odwiedzone liczy sie tak samo jak w domykaniu pokrycia (planowanie.maska_toru), wiec po domykaniu
nieodwiedzone plamy co najmniej MIN_PLAMA zostaja tylko tam, gdzie robot nie dal rady wjechac.
Tor na rysunku ma kolory faz: eksploracja, domykanie, powrot.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

import planowanie as pl  # noqa: E402
import robot  # noqa: E402
import siatka  # noqa: E402

PROMIEN_ODWIEDZIN = pl.PROMIEN_ODWIEDZIN   # [m] miejsce dostepne jest odwiedzone, gdy tor przeszedl nie dalej
MIN_PLAMA = pl.MIN_PLAMA                   # [m2] mniejszych nieodwiedzonych plam nie opisujemy (szczeliny)
KOLORY_FAZ = {"eksploracja": "#d32f2f", "domykanie": "#6a1b9a", "powrot": "#757575"}
# odcinki do 0,6 m jak w eksploracja.py: przejazd z pomiarem Wi-Fi 15.12.2026 jezdzil takimi odcinkami (poprawka
# polozenia po dopasowaniu mediana 3 cm, najwiecej 11 cm, wszystkie dopasowania dobre), a przy 0,30 m ok. 22%
# postojow w eksploracji z 15.12.2026 lezalo w srodku prostej jazdy w jednym kierunku
PROFIL_OSTROZNY = ["--max-odcinek", "0.60", "--max-czas", "5"]


# ---------------------------------------------------------------- raport pokrycia
def wczytaj_postoje(folder, z_fazami=False):
    """Polozenia robota na kolejnych postojach (z dopasowania skanow): tablica (n, 2) [m, uklad mapy];
    z_fazami=True: takze lista faz (eksploracja, domykanie, powrot; puste w starszych zapisach)."""
    with open(Path(folder) / "klatki.csv", newline="", encoding="utf-8") as f:
        w = list(csv.DictReader(f))
    p = np.array([(float(a["x"]), float(a["y"])) for a in w])
    return (p, [a.get("faza", "") or "" for a in w]) if z_fazami else p


def _ruchy(folder):
    plik = Path(folder) / "ruchy.csv"
    if not plik.exists():
        return []
    with open(plik, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def _maska_toru(m, s, postoje, promien):
    """Komorki wycinka s, ktore leza nie dalej niz promien [m] od toru (odcinki proste miedzy postojami)."""
    return pl.maska_toru(m, s["y0"], s["x0"], s["ok"].shape, [tuple(p) for p in postoje], promien)


def raport(folder, promien=PROMIEN_ODWIEDZIN):
    """Raport pokrycia pokoju dla folderu eksploracji. Zapisuje pokrycie.png i pokrycie.json, zwraca slownik."""
    folder = Path(folder)
    if not (folder / "klatki.csv").exists() or not (folder / "mapa_zajetosci.npz").exists():
        raise SystemExit(f"W {folder} nie ma danych eksploracji (klatki.csv, mapa_zajetosci.npz).")
    m = siatka.wczytaj_mape(folder)
    postoje, fazy = wczytaj_postoje(folder, z_fazami=True)
    info = json.loads((folder / "info.json").read_text(encoding="utf-8"))
    pole = m.k * m.k
    s = siatka.dostepne(m)
    ok = s["ok"]
    odw = _maska_toru(m, s, postoje, promien)
    dojechane, niedojechane = ok & odw, ok & ~odw

    etyk, rozm = pl.grupy8(niedojechane)
    plamy = []
    for e, r in enumerate(rozm):
        if r * pole < MIN_PLAMA:
            continue
        iy, ix = np.nonzero(etyk == e)
        plamy.append({"pole_m2": round(r * pole, 2),
                      "x": round(float(m.srodek(ix.mean() + s["x0"])), 2),
                      "y": round(float(m.srodek(iy.mean() + s["y0"])), 2)})
    plamy.sort(key=lambda a: -a["pole_m2"])

    et_gr, _ = pl.Planer(m, start=(0.0, 0.0))._granice(s)
    granice = et_gr >= 0
    n_granic = len(np.unique(et_gr[granice]))

    with open(folder / "klatki.csv", newline="", encoding="utf-8") as f:
        klatki = list(csv.DictReader(f))
    zgodnosci = [float(k["zgodnosc"]) for k in klatki if k.get("zgodnosc")]
    poprawki = [float(k["poprawka_m"]) for k in klatki if k.get("poprawka_m")]
    ruchy = _ruchy(folder)
    wyniki = info.get("wyniki", {})
    dom = wyniki.get("domykanie")
    odrzucone = wyniki.get("odrzucone_cele") or []
    wynik = {
        "folder": folder.name,
        "powod_konca": wyniki.get("powod"),
        "domykanie": dom,
        "postojow_w_fazach": {f: fazy.count(f) for f in dict.fromkeys(fazy) if f},
        "odrzucone_cele": len(odrzucone),
        "odrzucone_cele_powody": _powody(odrzucone),
        "postojow": len(klatki),
        "droga_m": wyniki.get("droga_m"),
        "czas_s": wyniki.get("czas_s"),
        "zobaczone_m2": round(float((~s["nieobs"]).sum() * pole), 2),
        "wolne_m2": round(float(s["wol"].sum() * pole), 2),
        "dostepne_m2": round(float(ok.sum() * pole), 2),
        "odwiedzone_m2": round(float(dojechane.sum() * pole), 2),
        "odwiedzone_proc": round(100.0 * float(dojechane.sum()) / max(1, int(ok.sum())), 1),
        "promien_odwiedzin_m": promien,
        "nieodwiedzone_plamy": plamy,
        "pozostale_granice": n_granic,
        "pozostale_granice_dl_m": round(float(granice.sum() * m.k), 2),
        "zgodnosc_min": round(min(zgodnosci), 3) if zgodnosci else None,
        "zgodnosc_mediana": round(float(np.median(zgodnosci)), 3) if zgodnosci else None,
        "poprawka_max_cm": round(100 * max(poprawki), 1) if poprawki else None,
        "zatrzymania_przez_przeszkode": sum(r.get("powod_stopu") == "przeszkoda na drodze" for r in ruchy),
        "temp_max_C": wyniki.get("temp_max_C"),
    }
    (folder / "pokrycie.json").write_text(json.dumps(wynik, indent=2, ensure_ascii=False), encoding="utf-8")
    rysuj(m, s, postoje, dojechane, niedojechane, granice, plamy, wynik, folder / "pokrycie.png", fazy)
    drukuj(wynik)
    return wynik


def _powody(odrzucone):
    """Ile celow odrzucono z jakiego powodu, osobno w eksploracji i w domykaniu."""
    licz = {}
    for d in odrzucone:
        klucz = f"{d.get('faza')}: {d.get('typ')}: {d.get('powod')}"
        licz[klucz] = licz.get(klucz, 0) + 1
    return licz


def drukuj(w):
    print("---- Pokrycie pokoju (z mapy robota) ----")
    print(f"  koniec eksploracji: {w['powod_konca']}")
    print(f"  zobaczone: {w['zobaczone_m2']} m2, w tym wolne {w['wolne_m2']} m2")
    print(f"  dostepne dla robota: {w['dostepne_m2']} m2; odwiedzone (<= {w['promien_odwiedzin_m']:.2f} m od toru): "
          f"{w['odwiedzone_m2']} m2 = {w['odwiedzone_proc']} %")
    if w["nieodwiedzone_plamy"]:
        print(f"  dostepne, ale nieodwiedzone plamy (>= {MIN_PLAMA} m2): {len(w['nieodwiedzone_plamy'])}")
        for a in w["nieodwiedzone_plamy"][:5]:
            print(f"    {a['pole_m2']} m2 przy x = {a['x']:+.2f}, y = {a['y']:+.2f} (x do przodu, y w lewo)")
    uwaga = ""
    dom = w.get("domykanie")
    if w["pozostale_granice"] and dom:
        uwaga = " - robot ogladal je z bliska w domykaniu i nadal ich nie widzi (np. szyba, lustro) albo nie ma skad"
    elif w["pozostale_granice"] and str(w["powod_konca"]).startswith("mapa kompletna"):
        uwaga = " - program uznal je za niemozliwe do obejrzenia (czarna lista) i je porzucil"
    print(f"  pozostale granice: {w['pozostale_granice']} (lacznie {w['pozostale_granice_dl_m']} m){uwaga}")
    if dom:
        print(f"  domykanie pokrycia: {dom.get('postojow')} postojow, {dom.get('czas_s')} s; {dom.get('powod')}")
        for c in (dom.get("pozostale") or [])[:5]:
            print(f"    nie do obejrzenia: {c.get('typ')} przy x = {c.get('x')}, y = {c.get('y')}")
    if w.get("odrzucone_cele_powody"):
        print("  odrzucone cele (faza: typ: powod -> ile razy):")
        for k, v in w["odrzucone_cele_powody"].items():
            print(f"    {k} -> {v}")
    if w["zgodnosc_mediana"] is not None:
        print(f"  zgodnosc dopasowania skanow: mediana {w['zgodnosc_mediana']}, minimum {w['zgodnosc_min']}; "
              f"najwieksza poprawka polozenia {w['poprawka_max_cm']} cm")
    print(f"  postojow: {w['postojow']}, droga {w['droga_m']} m, czas {w['czas_s']} s, "
          f"zatrzymania przez przeszkode: {w['zatrzymania_przez_przeszkode']}")


def rysuj(m, s, postoje, dojechane, niedojechane, granice, plamy, w, sciezka, fazy=None):
    """Widok z gory (do przodu = do gory, w prawo = -y) z polami: dojechane, nieodwiedzone i granicami."""
    k = m.k
    ny, nx = s["ok"].shape
    rgb = np.full((ny, nx, 3), 0.86)
    rgb[s["wol"]] = 1.0
    rgb[dojechane] = (0.76, 0.91, 0.76)
    rgb[niedojechane] = (1.0, 0.85, 0.50)
    rgb[s["zaj"]] = 0.12
    rgb[s["wirt"]] = 0.45
    img = np.transpose(rgb, (1, 0, 2))[:, ::-1]
    xa, ya = m.p0 + s["x0"] * k, m.p0 + s["y0"] * k
    zakres = (-(ya + ny * k), -ya, xa, xa + nx * k)
    iy, ix = np.nonzero(~s["nieobs"])
    u_lim = (-(ya + (iy.max() + 1) * k) - 0.35, -(ya + iy.min() * k) + 0.35)
    v_lim = (xa + ix.min() * k - 0.35, xa + (ix.max() + 1) * k + 0.35)
    szer, wys = u_lim[1] - u_lim[0], v_lim[1] - v_lim[0]
    skala = min(1.5, 10.0 / max(szer, wys))
    W, H = szer * skala, wys * skala
    L_, D_, G_, P_, O_ = 0.8, 0.65, 0.45, 0.3, 3.6
    fw, fh = L_ + W + P_ + O_, D_ + max(H, 4.4) + G_
    fig = plt.figure(figsize=(fw, fh))
    d = D_ + (max(H, 4.4) - H) / 2
    ax = fig.add_axes((L_ / fw, d / fh, W / fw, H / fh))
    ax_opis = fig.add_axes(((L_ + W + P_) / fw, D_ / fh, O_ / fw, max(H, 4.4) / fh))
    ax.imshow(img, origin="lower", extent=zakres, interpolation="nearest", zorder=0)

    gy, gx = np.nonzero(granice)
    if len(gy):
        ax.plot(-m.srodek(gy + s["y0"]), m.srodek(gx + s["x0"]), "s", color="#c2185b", ms=2.5, zorder=3)
    fazy = list(fazy) if fazy is not None else [""] * len(postoje)
    for i in range(1, len(postoje)):
        kolor = KOLORY_FAZ.get(fazy[i], "#d32f2f")
        ax.plot(-postoje[i - 1:i + 1, 1], postoje[i - 1:i + 1, 0], "-", color=kolor, lw=1.3, zorder=4)
        ax.plot(-postoje[i, 1], postoje[i, 0], "o", color=kolor, ms=3.5, zorder=5)
    ax.plot(-postoje[0, 1], postoje[0, 0], "^", color="tab:green", ms=8, mec="black", mew=0.6, zorder=6)
    ax.plot(-postoje[-1, 1], postoje[-1, 0], "s", color="tab:blue", ms=6, mec="black", mew=0.6, zorder=6)
    for a in plamy[:5]:
        ax.annotate(f"{a['pole_m2']} m²", (-a["y"], a["x"]), fontsize=7, ha="center", color="#7a4a00", zorder=7)

    legenda = [
        Line2D([], [], marker="s", ls="", color=(0.76, 0.91, 0.76), mec="0.5", ms=9, label="dostępne i odwiedzone"),
        Line2D([], [], marker="s", ls="", color=(1.0, 0.85, 0.50), mec="0.5", ms=9, label="dostępne, robot nie dotarł"),
        Line2D([], [], marker="s", ls="", color="white", mec="0.5", ms=9, label="wolne, ale robot tam nie stanie"),
        Line2D([], [], marker="s", ls="", color=(0.86, 0.86, 0.86), mec="0.5", ms=9, label="nieznane"),
        Line2D([], [], marker="s", ls="", color=(0.12, 0.12, 0.12), ms=9, label="przeszkoda"),
        Line2D([], [], marker="s", ls="", color="#c2185b", ms=4, label="granica, której robot nie obejrzał"),
        Line2D([], [], color="#d32f2f", marker="o", ms=4, label="tor i postoje: eksploracja"),
        Line2D([], [], color=KOLORY_FAZ["domykanie"], marker="o", ms=4, label="domykanie pokrycia"),
        Line2D([], [], color=KOLORY_FAZ["powrot"], marker="o", ms=4, label="powrót na start"),
        Line2D([], [], marker="^", ls="", color="tab:green", mec="black", label="start"),
        Line2D([], [], marker="s", ls="", color="tab:blue", mec="black", ms=6, label="koniec"),
    ]
    ax_opis.axis("off")
    ax_opis.legend(handles=legenda, loc="upper left", fontsize=8, frameon=False)
    opis = [f"zobaczone: {w['zobaczone_m2']} m²",
            f"dostępne: {w['dostepne_m2']} m²",
            f"odwiedzone: {w['odwiedzone_m2']} m² ({w['odwiedzone_proc']} %)",
            f"(promień odwiedzin {w['promien_odwiedzin_m']:.2f} m od toru)",
            f"pozostałe granice: {w['pozostale_granice']}",
            f"postojów: {w['postojow']}, droga {w['droga_m']} m"]
    if w.get("domykanie"):
        opis.append(f"domykanie: {w['domykanie'].get('postojow')} postojów, {w['domykanie'].get('czas_s')} s")
    if w["zgodnosc_mediana"] is not None:
        opis.append(f"zgodność skanów: mediana {w['zgodnosc_mediana']}, min {w['zgodnosc_min']}")
    ax_opis.text(0.03, 0.0, "\n".join(opis), transform=ax_opis.transAxes, fontsize=8, va="bottom", ha="left")
    ax.set_xlim(*u_lim)
    ax.set_ylim(*v_lim)
    ax.set_aspect("equal")
    ax.set_xlabel("w prawo [m]")
    ax.set_ylabel("do przodu [m]")
    ax.set_title(f"Pokrycie pokoju: {w['folder']}", fontsize=10)
    fig.savefig(sciezka, dpi=130)
    plt.close(fig)
    print("Zapisano:", sciezka)


# ---------------------------------------------------------------- uruchomienie na robocie
def kontrola_przed_startem(profil):
    print("==== Probna eksploracja ====")
    print(f"Ustawienia: {' '.join(profil) if profil else 'domyslne (eksploracja.py)'}")
    wym = (robot.PRZOD_OD_LIDARU, robot.DLUGOSC_ROBOTA, robot.SZEROKOSC_ROBOTA)
    print(f"Wymiary robota w robot.py: przod od lidaru {wym[0]:.2f} m, dlugosc {wym[1]:.2f} m, "
          f"szerokosc {wym[2]:.2f} m")
    ob = robot.OBRYS_BEZPIECZNY
    print(f"Obrys bezpieczny (do planowania i hamowania): kwadrat +-{ob[1]:.2f} m wokol lidaru "
          f"(min. zasieg lidaru {robot.ZASIEG_MIN:.2f} m), przejscie musi miec co najmniej "
          f"{(ob[1] - ob[0]) + 2 * pl.MARGINES:.2f} m")
    print("Przed startem sprawdz:")
    print("  - plaska podloga bez schodow, krawedzi, kabli i delikatnych rzeczy w poblizu,")
    print("  - ok. 0,5 m wolnego miejsca przed i za robotem (kalibracja jazdy na starcie; --bez-kalibracji pomija),")
    print("  - reka przy wylaczniku silnikow, robot caly czas w polu widzenia,")
    print("  - Ctrl+C = natychmiastowy stop (silniki sa zatrzymywane takze po zerwaniu SSH).")


def main(argv=None):
    p = argparse.ArgumentParser(description="Probna eksploracja z raportem pokrycia. Pozostale opcje jak w "
                                            "eksploracja.py.", allow_abbrev=False)
    p.add_argument("--raport", type=Path, metavar="FOLDER", help="tylko raport pokrycia dla folderu eksploracji")
    p.add_argument("--pelna", action="store_true", help="bez ostroznego profilu (ustawienia domyslne)")
    p.add_argument("--promien", type=float, default=PROMIEN_ODWIEDZIN,
                   help=f"[m] odleglosc od toru, w ktorej miejsce liczy sie jako odwiedzone (domyslnie "
                        f"{PROMIEN_ODWIEDZIN})")
    a, reszta = p.parse_known_args(sys.argv[1:] if argv is None else argv)
    if a.raport is not None:
        raport(a.raport, a.promien)
        return a.raport
    import eksploracja
    profil = [] if a.pelna else PROFIL_OSTROZNY
    kontrola_przed_startem(profil)
    folder = eksploracja.main(profil + reszta)
    try:
        raport(folder, a.promien)
    except SystemExit as e:
        print(e)
    return folder


if __name__ == "__main__":
    main()
