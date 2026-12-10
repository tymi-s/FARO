# FARO

Robot mobilny zbudowany w ramach pracy inżynierskiej (AGH, WIMiIP, Inżynieria Obliczeniowa).

## Do czego służy

FARO porusza się po pomieszczeniu, rozwiązuje problem SLAM (jednoczesna lokalizacja i budowa mapy)
i tworzy dwuwymiarową mapę pomieszczenia. Podczas jazdy mierzy parametry sieci Wi-Fi (RSSI)
i nakłada na mapę interpolowane pokrycie siecią.

## Wykorzystywane elementy

- Podwozie z czterema kołami Mecanum, które pozwalają jechać w dowolnym kierunku bez obracania robota.
- Raspberry Pi (komputer pokładowy; w testach Raspberry Pi 3 Model B).
- Dwa sterowniki silników L298N (po jednym na parę kół), sterowanie przez GPIO i PWM (`gpiozero`).
- Lidar RPLIDAR A1M8 do skanowania 2D.
- Żyroskop LSM6DSOX (planowany do kontroli kierunku jazdy). Robot nie ma enkoderów.
- Zasilanie: pakiet 2S z dwóch ogniw LG INR18650MH1 dla sterowników, powerbank dla Raspberry Pi.
- Obudowa i elementy mocujące drukowane w 3D (PLA).

## Struktura repozytorium

| Folder | Zawartość |
|--------|-----------|
| `CAD/` | Modele CAD robota (poza `src/`) |
| `DOCS/` | Praca inżynierska i dokumentacja (poza `src/`) |
| `src/` | Kod robota (Python), ten folder |
| `src/tests/hardware_tests/` | Testy sprzętowe silników i ruchu |
| `src/mapowanie/` | Mapowanie: jazda do ściany, eksploracja pomieszczenia, SLAM, mapy, siatka punktów pomiarowych |
| `src/tests/symulator/` | Symulator pokoju i robota do testów eksploracji na laptopie |

## Testy sprzętowe

Skrypty z `tests/hardware_tests/` uruchamia się na Raspberry Pi. Robot musi stać na podłożu
z wolnym miejscem wokół kół albo na podstawce, a zasilanie silników musi być podłączone.

| Skrypt | Działanie |
|--------|-----------|
| `test_obrot_360.py` | Obrót w miejscu o 360° |
| `test_bok_prawo_lewo.py` | 2 s w prawo, potem 2 s w lewo |
| `test_kwadrat.py` | Jazda po kwadracie bez obrotu |
| `test_przod_2s.py` | 2 s do przodu |
| `test_tyl_2s.py` | 2 s do tyłu |
| `test_przod_tyl_2s.py` | 2 s do przodu, potem 2 s do tyłu |
| `test_kola_po_kolei.py` | Każde koło po kolei do przodu przez 2 s |
| `test_imu.py` | Odczyt przyspieszenia i żyroskopu z LSM6DSOX oraz kąta obrotu (robot stoi, nie jedzie) |
| `test_lidar.py` | Odczyt kilku skanów z lidaru RPLIDAR A1M8, statystyki pomiarów i kontrola napięcia zasilania (robot stoi) |
| `test_wspolpraca.py` | Jazda do przodu z jednoczesnym użyciem lidaru (zatrzymanie przed przeszkodą) i żyroskopu (zmiana kursu) |

```bash
cd ~/FARO/src
uv run python tests/hardware_tests/test_przod_2s.py
```

Konfiguracja Raspberry Pi i połączenie przez SSH: [SETUP.md](SETUP.md).

## Orientacja robota

Przód robota to strona lidaru, tył to strona powerbanku. Kąt 0° lidaru wskazuje do tyłu robota,
więc przód to 180° w układzie lidaru (`KAT_PRZODU = 180`). Głowica lidaru obraca się zgodnie
z ruchem wskazówek zegara (karta katalogowa RPLIDAR A1).

## Mapowanie (pierwsza wersja)

| Skrypt | Działanie |
|--------|-----------|
| `mapowanie/jazda_do_sciany.py` | Robot jedzie prosto i zatrzymuje się ok. 20 cm przed ścianą (liczone od przodu robota). Nie rusza, gdy tuż przed nim coś stoi, i staje, gdy coś nagle wejdzie mu w drogę. Zapisuje wszystkie punkty lidaru, kurs z żyroskopu i sterowanie do `dane/przejazd_RRRRMMDD_GGMMSS/` i rysuje mapy `mapa.png` i `mapa_czysta.png` |
| `mapowanie/mapa_przejazdu.py` | Rysuje mapę z zapisanego przejazdu (na Pi albo na laptopie) |
| `mapowanie/czysta_mapa.py` | Czysta mapa z przejazdu: ściany jako odcinki z długościami, kąty w narożnikach, nóżki mebli (`mapa_czysta.png`, `mapa_czysta.json`). Skrypt jazdy rysuje ją sam po przejeździe |

```bash
cd ~/FARO/src
uv run python mapowanie/jazda_do_sciany.py
```

Pomiar taśmą dla przejazdu `przejazd_20261205_210554`: ściana 1,84 m (mapa 1,84 m), ściana 1,87 m (mapa 1,88 m),
kąt między nimi z mapy 89,4°.

Kopia przejazdu na laptopa (PowerShell):
```
scp -r tymon@faro.local:~/FARO/src/dane/przejazd_RRRRMMDD_GGMMSS C:\Users\Tymon\Desktop\FARO\src\dane\
```
Położenie robota na mapie jest liczone przez dopasowanie skanów: każdy obrót lidaru jest przesuwany
i lekko obracany tak, żeby jego punkty pokryły się z mapą z poprzednich obrotów (kurs z żyroskopu,
korekta ruchu w trakcie obrotu głowicy). Kontrola: droga z dopasowania zgadza się ze zmianą odległości
do przeszkody przed robotem z dokładnością ok. 1% (przejazdy z 5.12.2026).

## Eksploracja pomieszczenia (mapa całego pokoju)

Robot sam objeżdża pomieszczenie dowolnego kształtu i buduje mapę ze wszystkimi ścianami i przeszkodami,
które lidar widzi w swojej płaszczyźnie. Ta mapa posłuży potem do przejazdu z pomiarem Wi-Fi.

| Plik | Zawartość |
|------|-----------|
| `mapowanie/eksploracja.py` | Program główny: pętla jedź–stań–skanuj, bezpieczeństwo w trakcie jazdy, zapis danych |
| `mapowanie/robot.py` | Sprzęt: napęd Mecanum, żyroskop i lidar czytane w wątkach w tle, wymiary robota |
| `mapowanie/slam.py` | Siatka zajętości i dopasowanie skanów do mapy (położenie robota) |
| `mapowanie/planowanie.py` | Wybór kolejnego odcinka: granice znanego obszaru, przeszkody do obejrzenia, koszt dojazdu |
| `mapowanie/mapa_eksploracji.py` | Mapy z zapisanej eksploracji (rysuje je też na laptopie) |
| `mapowanie/eksploracja_probna.py` | Pierwsza jazda: ostrożne ustawienia, kontrola przed startem i raport pokrycia pokoju |
| `tests/symulator/` | Symulator pokoju i robota: ten sam kod co na robocie, bez sprzętu |
| `tests/test_mapowanie.py` | Testy jednostkowe (`uv run pytest`, bez sprzętu) |
| `tests/test_eksploracja_probna.py` | Test raportu pokrycia |

### Jak robot wybiera drogę

1. Robot się nie obraca: koła Mecanum jadą w każdą stronę (8 kierunków: przód, tył, boki, skosy),
   a żyroskop trzyma kurs. Dzięki temu obrys robota na mapie ma zawsze ten sam kształt.
2. Jedzie odcinkami do 0,6 m. Po każdym staje na 0,25 s i skanuje 0,8 s (ok. 6 obrotów głowicy).
   Skan z postoju nie jest zniekształcony ruchem, więc dopasowanie do mapy daje dokładne położenie.
   Okno szukania obejmuje cały odcinek od miejsca startu, więc położenie zgadza się także wtedy,
   gdy robot utknie i nie przejedzie zaplanowanej drogi.
3. Cele jazdy:
   - **granica**: wolne miejsce mapy, które sąsiaduje z miejscem jeszcze niewidzianym (metoda granic),
   - **przeszkoda do obejrzenia**: ściana albo mebel widziane tylko z daleka (ponad 2,5 m) albo
     prawie po stycznej (ponad 65° od prostopadłej). Robot podjeżdża, żeby zmierzyć je dokładnie.

   Do mapy trafiają tylko pomiary z odległości do 3 m (opcja `--zasieg`), więc każdą ścianę robot
   mierzy z bliska.
4. Koszt dojazdu do celów liczy algorytm Dijkstry po komórkach mapy (5 cm), w których robot mieści się
   z zapasem 10 cm. Robot wybiera prosty odcinek, na którego końcu koszt jest najmniejszy.
5. Gdy celów nie ma albo pozostałe są nieosiągalne (np. szczelina za szafą), robot wraca na start.

### Bezpieczeństwo

- W trakcie jazdy lidar pilnuje pasa, w który robot wjedzie w ciągu ok. 0,2 m (obrys + 4 cm).
  Coś w tym pasie = natychmiastowy stop.
- Lidar nie widzi rzeczy poniżej swojej płaszczyzny (kable, progi, niskie pudełka, podstawa krzesła
  obrotowego). Gdy robot jechał, a według dopasowania skanów prawie się nie przesunął, uznaje, że
  utknął: dopisuje w tym miejscu przeszkodę do mapy i dalej ją omija. Trzy razy z rzędu = koniec.
- Ctrl+C, zerwanie połączenia SSH albo `kill` zatrzymują silniki; dane są zapisywane, a mapy rysowane.

### Przed pierwszym uruchomieniem

1. Zmierz robota i wpisz wymiary w `mapowanie/robot.py`: `PRZOD_OD_LIDARU` (od środka głowicy lidaru
   do przodu robota), `DLUGOSC_ROBOTA`, `SZEROKOSC_ROBOTA` (z kołami). Korzystają z nich planowanie
   i pilnowanie drogi.
2. Przygotuj pokój: zamknij drzwi, zabierz z podłogi kable i niskie rzeczy, krzesło obrotowe wsuń pod
   biurko. Wyjdź z pokoju albo stój nieruchomo przy ścianie (osoby w pokoju psują mapę).
3. Pierwsza próba w trybie krokowym: przed każdym odcinkiem mapa w znakach i Enter. Znaki: `#` przeszkoda,
   `.` wolne, `+` granica, `?` przeszkoda do obejrzenia, `R` robot, `*` koniec odcinka, `S` start
   (góra = przód robota na starcie).
4. Jeśli jazda po skosie (pracują wtedy tylko dwa koła) okaże się słaba, użyj `--kierunki 4`.

```bash
cd ~/FARO/src
uv run python mapowanie/eksploracja.py --krokowo   # pierwsza próba
uv run python mapowanie/eksploracja.py             # normalnie (Enter = start)
```
Najlepiej uruchamiać w `tmux` (SETUP.md): wtedy zerwanie SSH nie przerywa eksploracji.

| Opcja | Domyślnie | Znaczenie |
|-------|-----------|-----------|
| `--krokowo` | wył. | mapa w znakach i potwierdzenie przed każdym odcinkiem |
| `--max-czas` | 15 | limit czasu eksploracji [min] |
| `--max-temp` | 75 | przerwij, gdy procesor osiągnie tę temperaturę [°C] (zapisuje dane jak po Ctrl+C) |
| `--kierunki` | 8 | 4 = tylko przód, tył i boki |
| `--margines` | 0,10 | odstęp od przeszkód przy planowaniu [m] |
| `--max-odcinek` | 0,6 | najdłuższy odcinek między postojami [m] |
| `--zasieg` | 3,0 | z jakiej odległości robot musi zmierzyć każdą ścianę [m] (mniej = dokładniej, dłużej) |
| `--max-promien` | 8,0 | jak daleko od startu badać [m] |
| `--bez-powrotu` | wył. | nie wracaj na start po eksploracji |
| `--podglad` | wył. | po każdym postoju zapisz `podglad.png` (wolniej) |

### Próbna eksploracja z raportem pokrycia

`mapowanie/eksploracja_probna.py` uruchamia tę samą eksplorację (`eksploracja.py`), ale z ostrożnymi
ustawieniami na pierwszą jazdę (odcinki do 0,30 m, limit 5 minut), wypisuje listę kontrolną przed startem
(w tym ostrzeżenie, jeśli wymiary robota w `robot.py` nadal są wartościami początkowymi) i po jeździe liczy
raport pokrycia. Raport powstaje tylko z mapy robota, więc działa tak samo na robocie i w symulatorze.

```bash
cd ~/FARO/src
uv run python mapowanie/eksploracja_probna.py --krokowo      # pierwsza próba, Enter przed każdym odcinkiem
uv run python mapowanie/eksploracja_probna.py                # ostrożny profil, Enter = start
uv run python mapowanie/eksploracja_probna.py --pelna        # ustawienia domyślne eksploracja.py
uv run python mapowanie/eksploracja_probna.py --raport dane/eksploracja_RRRRMMDD_GGMMSS   # sam raport (też na laptopie)
```
Pozostałe opcje są takie jak w `eksploracja.py` (np. `--max-czas 10`) i nadpisują profil ostrożny.

Raport (`pokrycie.png`, `pokrycie.json` w folderze eksploracji) mówi:

- **zobaczone**: powierzchnia, którą lidar choć raz zobaczył;
- **dostępne**: miejsca, w których może stanąć środek lidaru i do których da się dojechać ze startu
  (ta sama przestrzeń konfiguracji co przy planowaniu);
- **odwiedzone**: dostępne miejsca nie dalej niż 0,5 m od toru robota (`--promien`);
- **pozostałe granice**: miejsca, których robot nie zdołał obejrzeć;
- **jakość lokalizacji**: zgodność dopasowania skanów (mediana i minimum) i największa poprawka położenia.

Metoda granic wymaga, żeby robot **zobaczył** każde miejsce, a nie żeby w nim stanął, więc w typowym pokoju
odwiedzone jest tylko część dostępnego obszaru (w symulacji 40–70 %). Dojazd do każdego węzła siatki
pomiarowej będzie osobnym etapem.

### Wyniki

Folder `dane/eksploracja_RRRRMMDD_GGMMSS/`:

| Plik | Zawartość |
|------|-----------|
| `mapa.png` | Siatka zajętości z torem i postojami oraz chmura punktów |
| `mapa_czysta.png`, `mapa_czysta.json` | Ściany z długościami, kąty w narożnikach, nóżki mebli |
| `mapa_zajetosci.npz` | Siatka zajętości (komórki 5 cm) do przejazdu z pomiarem Wi-Fi |
| `klatki.csv` | Postoje: położenie z dopasowania, zgodność skanu z mapą, czasy obliczeń |
| `ruchy.csv` | Odcinki: kierunek, plan, przejechana droga, powód zatrzymania |
| `punkty.npz`, `imu.npz`, `sterowanie.csv` | Surowe pomiary lidaru i żyroskopu, moce kół |
| `info.json` | Ustawienia i podsumowanie |
| `pokrycie.png`, `pokrycie.json` | Raport pokrycia pokoju (tylko po `eksploracja_probna.py`) |

Mapy można narysować ponownie (też na laptopie):
`uv run python mapowanie/mapa_eksploracji.py dane/eksploracja_RRRRMMDD_GGMMSS`

### Symulacja na laptopie

Symulator podmienia biblioteki `gpiozero`, `smbus2` i `rplidar` na atrapy połączone z modelem pokoju,
więc uruchamia ten sam kod co na robocie (czas płynie 3 razy szybciej). Model ma szum lidaru, braki
odczytów, poślizg kół, słabszą jazdę w bok i dryf żyroskopu. Na końcu porównuje mapę z prawdziwym
pokojem (`ocena.png`, `ocena.json`).

```bash
uv run python tests/symulator/symuluj.py --pokoj pokoj_L
uv run python tests/symulator/symuluj.py --pokoj pokoj_meble -- --kierunki 4    # opcje eksploracji po --
```
Pokoje: `pokoj_L` (litera L z meblami), `pokoj_L_pudlo` (dodatkowo niskie pudło niewidoczne dla lidaru),
`pokoj_meble` (łóżko, biurko na nogach, krzesło obrotowe, stolik, ciemna pufa), `prostokat`, `korytarz`.
Opcja `--trudny` pogarsza warunki (wolniejsza i znosząca jazda w bok, większy poślizg i dryf).

Wyniki symulacji z 7.12.2026 (test programu, nie pomiar na robocie; czas symulowany, bez obliczeń
na Pi, które dodadzą ok. 1 s na postój):

| Pokój | Postoje | Czas [s] | Pokrycie powierzchni | Nogi mebli | Maks. błąd położenia | Błąd ścian (mediana / maks.) | Kolizje |
|-------|---------|----------|----------------------|------------|----------------------|-----------------------------|---------|
| `prostokat` 4 × 3 m | 9 | 30 | 100% | 4/4 | 1,0 cm | 0,3 / 0,8 cm | 0 |
| `korytarz` | 17 | 63 | 98% | – | 1,1 cm | 0,4 / 1,1 cm | 0 |
| `pokoj_meble` 3,6 × 4,2 m | 14 | 45 | 96% | 9/9 | 1,0 cm | 0,5 / 0,7 cm | 0 |
| `pokoj_L` 5 × 4,5 m | 29 | 125 | 88% | 8/8 | 1,3 cm | 0,7 / 2,7 cm | 0 |
| `pokoj_L`, `--trudny` | 34 | 191 | 89% | 8/8 | 1,0 cm | 0,4 / 2,2 cm | 0 |
| `pokoj_L_pudlo` | 23 | 79 | 89% | 8/8 | 1,1 cm | 0,4 / 0,7 cm | 1 (pudło, wykryte) |

Pokrycie to część powierzchni ścian i mebli od strony pokoju, przy której jest punkt mapy (do 4 cm).
Brakujące fragmenty w pokoju L to miejsca niewidoczne z podłogi, na której mieści się robot (szczelina
za szafą, tył kosza przy ścianie).

## Siatka punktów pomiarowych (Wi-Fi)

Na mapie z eksploracji program rozkłada regularną siatkę. W jej węzłach robot będzie mierzył parametry
sieci Wi-Fi. Gęstość siatki ustawia stała `KROK_SIATKI` na początku `mapowanie/siatka.py`
(domyślnie 0,50 m, czyli odległość między sąsiednimi węzłami).

```bash
uv run python mapowanie/siatka.py                          # najnowsza eksploracja z dane/
uv run python mapowanie/siatka.py dane/eksploracja_XXXX     # wskazana eksploracja
uv run python mapowanie/siatka.py dane/przejazd_XXXX        # stary przejazd do ściany (mapa niepełna)
```

Wynik trafia do folderu z danymi:
- `siatka.png` to widok z góry: mapa, siatka i ponumerowane węzły,
- `siatka.json` zawiera węzły ze współrzędnymi w układzie mapy, czyli miejscem, w którym ma stanąć
  środek lidaru.

Jak powstaje siatka:
1. **Miejsca dostępne.** To komórki mapy, w których robot się mieści. Liczone są tak samo jak przy
   planowaniu jazdy: obrys robota plus 10 cm zapasu nie może dotykać przeszkody ani miejsca nieznanego.
   Do tego musi dać się do nich dojechać ze startu (algorytm Dijkstry po komórkach).
2. **Kierunek ścian.** Program obraca punkty przeszkód o kolejne kąty od −45° do 45° i liczy
   histogramy ich współrzędnych. Ściana równoległa do osi trafia do jednego słupka, a ukośna rozkłada
   się na wiele. Wybierany jest kąt z najostrzejszymi histogramami, więc linie siatki biegną wzdłuż ścian,
   nawet gdy robot stał na starcie ukośnie.
3. **Położenie całej siatki.** Program przesuwa całą siatkę o 0 do `KROK_SIATKI` w obu osiach
   (co 5 cm) i wybiera ułożenie, przy którym najwięcej węzłów wypada w miejscach dostępnych.
   Przy remisie wybiera węzły jak najdalej od przeszkód, więc siatka jest wyśrodkowana między ścianami.
4. **Punkty pominięte.** Punkt siatki, w którym robot się nie mieści (mebel, za blisko ściany, brak
   dojazdu), jest pomijany (× na rysunku) i tam pomiaru nie będzie. Węzły nie są przesuwane, więc
   wszystkie leżą dokładnie na siatce.
5. **Numeracja.** Węzły są numerowane wężykiem, wiersz po wierszu od dołu rysunku.

Sprawdzenie (8.12.2026) na mapach z symulacji z 7.12.2026: wykryty kąt ścian różnił się
od prawdziwego najwyżej o 0,2° (pokoje obrócone o 0°, 5°, 10° i 15°). Przy kroku 0,5 m symulowane
pokoje dostały od 25 do 35 węzłów. Mapy z trzech przejazdów 5.12 (prawdziwy pokój, każdy przejazd na wprost, więc mapa
jest niepełna) dały od 33 do 36 węzłów.

Kolejny krok: przejazd po węzłach i pomiar Wi-Fi w każdym z nich.

## Stan projektu

Zrobione: napęd na czterech kołach Mecanum z korektą kursu z żyroskopu, lidar, mapowanie przy jeździe
do ściany (sprawdzone taśmą), eksploracja pomieszczenia z SLAM-em (sprawdzona w symulacji, czeka na
pierwszą próbę na robocie), siatka punktów pomiarowych na mapie (`mapowanie/siatka.py`).
Kolejne etapy: przejazd po węzłach z pomiarem Wi-Fi i mapa pokrycia.
