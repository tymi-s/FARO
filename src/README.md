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
| `src/mapowanie/` | Mapowanie: jazda do ściany, eksploracja pomieszczenia, SLAM, mapy, siatka punktów pomiarowych, przejazd z pomiarem Wi-Fi i mapa pokrycia |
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
| `mapowanie/kalibracja_jazdy.py` | Kalibracja jazdy na starcie: przejazdy przód–tył i wyrównanie mocy lewej i prawej strony według żyroskopu |
| `mapowanie/slam.py` | Siatka zajętości 40 × 40 m (komórki 5 cm, start w środku) i dopasowanie skanów do mapy (położenie robota) |
| `mapowanie/planowanie.py` | Wybór kolejnego odcinka: granice znanego obszaru, przeszkody do obejrzenia, koszt dojazdu |
| `mapowanie/mapa_eksploracji.py` | Mapy z zapisanej eksploracji (rysuje je też na laptopie) |
| `mapowanie/eksploracja_probna.py` | Pierwsza jazda: ostrożne ustawienia, kontrola przed startem i raport pokrycia pokoju |
| `tests/symulator/` | Symulator pokoju i robota: ten sam kod co na robocie, bez sprzętu |
| `tests/test_mapowanie.py` | Testy jednostkowe (`uv run pytest`, bez sprzętu) |
| `tests/test_eksploracja_probna.py` | Test raportu pokrycia |
| `tests/test_domykanie.py` | Testy widoku granic, domykania pokrycia i wyjazdu z ciasnego miejsca |
| `tests/test_kalibracja.py` | Testy kalibracji jazdy (model napędu z niezrównoważonymi kołami), mapy 40 × 40 m i promienia domykania |

### Jak robot wybiera drogę

1. Robot się nie obraca: koła Mecanum jadą w każdą stronę (8 kierunków: przód, tył, boki, skosy),
   a żyroskop trzyma kurs. Dzięki temu obrys robota na mapie ma zawsze ten sam kształt.
2. Jedzie odcinkami do 0,6 m. Po każdym staje na 0,25 s i skanuje 0,8 s (ok. 6 obrotów głowicy).
   Skan z postoju nie jest zniekształcony ruchem, więc dopasowanie do mapy daje dokładne położenie.
   Okno szukania obejmuje cały odcinek od miejsca startu, więc położenie zgadza się także wtedy,
   gdy robot utknie i nie przejedzie zaplanowanej drogi.
   Długość odcinka (`--max-odcinek`): w eksploracji z 15.12.2026 (odcinki do 0,30 m, profil próbny) postoje
   zajęły ok. 70% czasu (skan, planowanie, dopasowanie), a ok. 22% z nich wypadło w środku prostej jazdy
   w jednym kierunku. Przejazd z pomiarem Wi-Fi z 15.12.2026 jeździł odcinkami do 0,6 m: poprawka położenia
   po dopasowaniu miała medianę 3 cm i najwyżej 11 cm (okno szukania: ±0,20 m w poprzek, cały odcinek
   wzdłuż), zgodność skanu z mapą najmniej 0,97. Dłuższych odcinków robot jeszcze nie jeździł.
3. Cele jazdy:
   - **granica**: wolne miejsce mapy, które sąsiaduje z miejscem jeszcze niewidzianym (metoda granic).
     Robot jedzie tam, skąd **widzi** nieznane za granicą: prosty promień przez wolne komórki (do 1 m)
     wchodzi w nieznane od strony wolnego miejsca, najwyżej 60° od kierunku „w głąb”. Sama bliskość
     nie wystarcza: granica bywa krawędzią cienia za rogiem i z boku nic za nią nie widać (tak
     w przejeździe z 10.12.2026 planer porzucił lewe skrzydło pokoju),
   - **przeszkoda do obejrzenia**: ściana albo mebel widziane tylko z daleka (ponad 2,5 m) albo
     prawie po stycznej (ponad 65° od prostopadłej). Robot podjeżdża, żeby zmierzyć je dokładnie.

   Do mapy trafiają tylko pomiary z odległości do 3 m (opcja `--zasieg`), więc każdą ścianę robot
   mierzy z bliska.
4. Koszt dojazdu do celów liczy algorytm Dijkstry po komórkach mapy (5 cm), w których robot mieści się
   z zapasem 8 cm. Robot wybiera prosty odcinek, na którego końcu koszt jest najmniejszy. Odcinek kończy
   się w środku komórki, więc odchyłka z poprzedniego odcinka się nie sumuje. W wąskim przejściu
   (np. między nogami stołu) wolno też krótszy odcinek ustawiający.
5. **Domykanie pokrycia.** Gdy celów eksploracji nie ma, robot (bo dokładność jest ważniejsza niż krótka
   trasa) dojeżdża jeszcze do każdego miejsca, w którym się mieści, a nie był bliżej niż 0,5 m
   (plamy od 0,25 m²), i ogląda z bliska miejsca niepewne: nieznane za granicami (także porzuconymi
   w eksploracji) i komórki widziane, ale niepewne, z dala od przeszkód. Na tych postojach skanuje
   dłużej (1,6 s). Każde miejsce niepewne ogląda raz z najbliższego miejsca z widokiem; jeśli nadal
   nic nie widać (szyba, lustro), zapisuje je z powodem w `info.json` (`odrzucone_cele`).
   Wszystkie cele domykania leżą w promieniu `--max-promien` od startu, tak jak granice. Do 16.12.2026 plamy
   nie miały tego ograniczenia: w otwartym korytarzu (15.12.2026) każda odwiedzona plama odsłaniała następną
   i domykanie dojechało 12,4 m od startu (eksploracja: 7,2 m), aż skończył się limit czasu.
6. Gdy mapa zamknie robota w ciasnym miejscu (np. nogi stołu „urosną” po kolejnych skanach),
   wyjeżdża trasą z twardym marginesem 2 cm. Na koniec wraca na start.

### Bezpieczeństwo

- W trakcie jazdy lidar pilnuje pasa, w który robot wjedzie w ciągu ok. 0,2 m (obrys bezpieczny + 2 cm).
  Coś w tym pasie = natychmiastowy stop.
- **Obrys bezpieczny:** do planowania i hamowania robot jest kwadratem ±16 cm wokół lidaru
  (`PROMIEN_BEZPIECZNY` w `robot.py`), niezależnie od prawdziwego kształtu. Lidar nie widzi bliżej niż 15 cm
  (A1M8), więc 16 cm gwarantuje, że wszystko, co może dotknąć robota, jest dla lidaru widoczne. Jeśli
  zmierzone wymiary wychodzą poza 16 cm, obrys bezpieczny rośnie sam. Z marginesem planowania 8 cm
  najwęższe przejście ma ok. 0,48 m.
- Lidar nie widzi rzeczy poniżej swojej płaszczyzny (kable, progi, niskie pudełka, podstawa krzesła
  obrotowego). Gdy robot jechał, a według dopasowania skanów prawie się nie przesunął, uznaje, że
  utknął: dopisuje w tym miejscu przeszkodę do mapy i dalej ją omija. Trzy razy z rzędu = koniec.
- Ctrl+C, zerwanie połączenia SSH albo `kill` zatrzymują silniki; dane są zapisywane, a mapy rysowane.

### Kalibracja jazdy na starcie

Przed skanem startowym robot sprawdza, czy na tym podłożu jedzie prosto (`mapowanie/kalibracja_jazdy.py`).
Potrzebuje ok. 0,5 m wolnego miejsca przed sobą i za sobą; `--bez-kalibracji` ją pomija.

1. Robot stoi 1,5 s (offset żyroskopu), potem jedzie 1,3 s do przodu i 1,3 s do tyłu (ok. 0,3 m, wraca w pobliże
   startu) bez regulatora kursu. Prędkość skrętu to nachylenie prostej dopasowanej do kursu z żyroskopu po
   rozpędzeniu (od 0,4 s).
2. Skręt oznacza, że jedna strona kół jest słabsza. Robot zmienia balans mocy: lewe koła dostają `moc * (1 + b)`,
   prawe `moc * (1 - b)`, osobno dla jazdy do przodu i do tyłu. Pierwsza poprawka jest liczona z modelu napędu
   (połowa wyliczonej), następne metodą siecznych z dwóch ostatnich par przejazdów.
3. Powtarza pary przejazdów, aż skręt w obu kierunkach będzie mniejszy niż 0,3 °/s (ok. 0,4° na przejazd),
   najwyżej 6 par. Gdy progu nie osiągnie, zostawia balans z najmniejszym zmierzonym skrętem. Kurs wraca
   obrotem w miejscu, gdy odszedł od startowego o ponad 2°.
4. Balans działa przy jeździe wzdłuż osi przód–tył (do 22,5° od niej). Jazdy w bok i po skosie kalibracja nie
   zmienia, bo jej nie mierzy. Żyroskop widzi tylko obrót: przesunięcia w bok bez obrotu (poślizg rolek) nie
   koryguje; te poprawia dopasowanie skanów na postoju.

W trakcie przejazdów działa to samo pilnowanie drogi lidarem co w eksploracji; za mało miejsca albo przeszkoda
przerywa kalibrację (balans zostaje bez zmian). Przebieg i wynik są w `info.json` (`wyniki.kalibracja_jazdy`,
`robot.BALANS`). Regulator kursu w trakcie jazdy działa dalej; kalibracja usuwa stały błąd kursu, który
regulator P zostawia przy niezrównoważonych kołach. W przejazdach z 13.12 i 15.12.2026 ten błąd wynosił
średnio 0,2–0,5° przy jeździe przód–tył (`sterowanie.csv`), więc na tamtej podłodze zysk jest mały; większy
będzie na innym podłożu albo po zmianach w napędzie. W symulatorze (`--trudny`, korytarz) skręt 1,1–1,2 °/s
spadł poniżej 0,3 °/s po 3 parach (ok. 12 s), a średni błąd kursu przy jeździe do przodu z 0,37° do 0,03°.

### Przed pierwszym uruchomieniem

1. Zmierz robota i wpisz wymiary w `mapowanie/robot.py`: `PRZOD_OD_LIDARU` (od środka głowicy lidaru
   do przodu robota), `DLUGOSC_ROBOTA`, `SZEROKOSC_ROBOTA` (z kołami). Korzystają z nich filtrowanie odbić od samego robota
   i (gdy wychodzą poza ±16 cm od lidaru) obrys bezpieczny używany przez planowanie i pilnowanie drogi.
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
| `--margines` | 0,08 | odstęp obrysu bezpiecznego (±16 cm od lidaru) od przeszkód przy planowaniu [m] |
| `--max-odcinek` | 0,6 | najdłuższy odcinek między postojami [m] |
| `--zasieg` | 3,0 | z jakiej odległości robot musi zmierzyć każdą ścianę [m] (mniej = dokładniej, dłużej) |
| `--max-promien` | 8,0 | jak daleko od startu badać [m]: granice, przeszkody do obejrzenia i plamy domykania; najwyżej 16 m (mapa 40 × 40 m minus zasięg 3 m i zapas 1 m) |
| `--bez-kalibracji` | wył. | bez kalibracji jazdy na starcie |
| `--bez-powrotu` | wył. | nie wracaj na start po eksploracji |
| `--bez-domykania` | wył. | bez domykania pokrycia (do porównań: sama metoda granic) |
| `--podglad` | wył. | po każdym postoju zapisz `podglad.png` (wolniej) |

### Próbna eksploracja z raportem pokrycia

`mapowanie/eksploracja_probna.py` uruchamia tę samą eksplorację (`eksploracja.py`), ale z ostrożnymi
ustawieniami na pierwszą jazdę (odcinki do 0,60 m, limit 5 minut), wypisuje listę kontrolną przed startem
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
- **domykanie pokrycia**: ile postojów i czasu zajęło i jakie miejsca zostały (z powodem);
- **odrzucone cele**: ile celów i z jakiego powodu planer porzucił (eksploracja i domykanie osobno);
- **jakość lokalizacji**: zgodność dopasowania skanów (mediana i minimum) i największa poprawka położenia.

Tor na `pokrycie.png` ma kolory faz: czerwony to eksploracja, fioletowy domykanie, szary powrót.
Sama metoda granic wymaga tylko, żeby robot **zobaczył** każde miejsce, więc bez domykania odwiedza
40–70 % dostępnego obszaru (symulacja). Domykanie podnosi to do ok. 93–97 %. Pozostałe nieodwiedzone
plamy to miejsca, do których robot nie dał rady wjechać.

### Wyniki

Folder `dane/eksploracja_RRRRMMDD_GGMMSS/`:

| Plik | Zawartość |
|------|-----------|
| `mapa_zajetosci.png` | Podgląd mapy: siatka zajętości z torem i postojami oraz chmura punktów |
| `siatka.png`, `siatka.json` | Podgląd i lista punktów pomiarowych siatki |
| `wymiary.html` | Strona do zaznaczania narożników pokoju i mierzenia odległości między ścianami |
| `mapa_zajetosci.npz` | Siatka zajętości (komórki 5 cm) do przejazdu z pomiarem Wi-Fi |
| `klatki.csv` | Postoje: położenie z dopasowania, zgodność skanu z mapą, czasy obliczeń |
| `ruchy.csv` | Odcinki: kierunek, plan, przejechana droga, powód zatrzymania |
| `punkty.npz`, `imu.npz`, `sterowanie.csv` | Surowe pomiary lidaru i żyroskopu, moce kół |
| `info.json` | Ustawienia i podsumowanie |
| `pokrycie.png`, `pokrycie.json` | Raport pokrycia pokoju (tylko po `eksploracja_probna.py`) |

W `klatki.csv` i `ruchy.csv` kolumna `faza` mówi, czy postój był w eksploracji, domykaniu czy powrocie;
w `ruchy.csv` kolumny `cel_x`, `cel_y` podają środek celu, do którego robot jechał.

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

Wyniki symulacji z 10.12.2026 po zmianach z tego dnia (obrys bezpieczny ±16 cm, miejsca obserwacji granic
z widokiem, domykanie pokrycia), opcje domyślne, czas symulacji 5 razy szybciej. „Przed” to ta sama
symulacja z planerem sprzed zmian w planowaniu (z obrysem ±16 cm). Odwiedzone liczy raport pokrycia
(do 0,5 m od toru). Czas symulowany zawiera też obliczenia planera, które w symulatorze trwają dłużej
niż na Pi, więc służy tylko do porównania wersji:

| Pokój | Postoje (przed → po) | Czas [s] | Droga [m] | Odwiedzone | Pokrycie powierzchni | Nogi mebli | Maks. błąd położenia | Najechania |
|-------|----------------------|----------|-----------|------------|----------------------|------------|----------------------|------------|
| `prostokat` | 10 → 26 | 62 → 198 | 3,4 → 11,0 | 32% → 93% | 100% → 100% | 4/4 | 1,3 cm | 0 |
| `korytarz` | 17 → 23 | 101 → 167 | 8,6 → 11,8 | 82% → 94% | 98% → 100% | – | 1,5 cm | 0 |
| `pokoj_meble` | 9 → 27 | 63 → 209 | 4,4 → 13,1 | 46% → 95% | 94% → 96% | 9/9 | 1,1 cm | 0 |
| `pokoj_L` | 21 → 35 | 174 → 293 | 9,7 → 18,5 | 64% → 93% | 90% → 90% | 8/8 | 1,3 cm | 0 |
| `pokoj_L_pudlo` | 38 → 50 | 300 → 422 | 18,2 → 24,3 | 74% → 93% | 88% → 92% | 8/8 | 1,7 cm | 2 → 1 (pudło, wykryte) |

Najechania to wykryte utknięcia na niskim pudle, którego lidar nie widzi (symulator liczy też każde
pół sekundy pchania jako osobny kontakt). Domykanie celowo wjeżdża w nieodwiedzone miejsca, więc
niewidoczne niskie przeszkody trzeba przed jazdą zabrać z podłogi.

Pokrycie to część powierzchni ścian i mebli od strony pokoju, przy której jest punkt mapy (do 4 cm).
Brakujące fragmenty w pokoju L to miejsca niewidoczne z podłogi, na której mieści się robot (szczelina
za szafą, tył kosza przy ścianie).

## Siatka punktów pomiarowych (Wi-Fi)

Na mapie z eksploracji program rozkłada regularną siatkę. W jej węzłach robot będzie mierzył parametry
sieci Wi-Fi. Gęstość siatki ustawia stała `KROK_SIATKI` na początku `mapowanie/siatka.py`
(domyślnie 0,70 m, czyli odległość między sąsiednimi węzłami).

Dlaczego 0,70 m, a nie 0,50 m: w korytarzu z 15.12.2026 robot zmierzył 149 węzłów co 0,5 m (ok. 15,5 s na węzeł
przy 20 odczytach; przejazd skończył się na limicie 40 min). Proces gaussowski dopasowany do tych danych ma zasięg korelacji
ok. 2,3 m, a ok. 5,5 dB odchylenia to zmiany na odcinkach krótszych niż odstęp węzłów (zaniki, ruch ludzi),
których żadna z tych siatek nie odtworzy. Węzły pominięte co drugi na szachownicę (odstęp 0,71 m, gęstość
jak siatka 0,7 m) dało się odtworzyć z pozostałych z błędem RMSE 5,9 dB, a z pełnej siatki (walidacja
z pominięciem jednego węzła) 5,7 dB; przy siatce 1,0 m błąd rósł do 6,7 dB. Liczba odczytów w węźle ma
jeszcze mniejszy wpływ: średnia z 10 odczytów różniła się od średniej z 20 o 0,9 dB (RMS). Jeden przejazd
w jednym korytarzu to mało, więc przy innym budynku warto to sprawdzić ponownie. Dawny krok: `--krok 0.5`
w `pomiar_wifi.py` albo `KROK_SIATKI = 0.50`. Siatka zapisana wcześniej w `siatka.json` zostaje taka, jaka była.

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
   planowaniu jazdy: obrys bezpieczny robota (±16 cm od lidaru) plus 8 cm zapasu nie może dotykać przeszkody ani miejsca nieznanego.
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

## Przejazd z pomiarem Wi-Fi i mapa pokrycia

Po eksploracji robot objeżdża węzły siatki, w każdym staje i mierzy parametry sieci Wi-Fi, a na koniec
program wyznacza z pomiarów mapę pokrycia (interpolacja) i ocenia ją walidacją krzyżową.

| Plik | Zawartość |
|------|-----------|
| `mapowanie/pomiar_wifi.py` | Program główny: mapa z eksploracji, kolejność węzłów, dojazd do węzłów, pomiar, zapis |
| `mapowanie/wifi.py` | Pomiar w jednym miejscu: RSSI i parametry łącza (`iw`, `/proc/net/wireless`), ping, opcjonalnie `iperf3` i skan sieci |
| `mapowanie/mapa_wifi.py` | Interpolacja IDW i procesem gaussowskim, walidacja krzyżowa, `mapa_wifi.png` (też na laptopie) |
| `mapowanie/planowanie.py` | Tryb `punkt`: dojazd do jednego miejsca (węzła), ostatni odcinek prosto w punkt |
| `tests/test_wifi.py` | Testy jednostkowe (odczyty `iw`, dojazd do punktu, kolejność węzłów, interpolacja, odtworzenie mapy) |
| `tests/symulator/symuluj_wifi.py` | Symulacja całego przejazdu z umownym modelem sygnału Wi-Fi |

### Jak to działa

1. **Mapa.** Program odtwarza mapę z folderu eksploracji: skany z postojów (`punkty.npz`, `klatki.csv`)
   wstawia w położeniach z dopasowania, więc robot lokalizuje się na tej mapie tak samo jak w eksploracji.
   Siatka zajętości jest dokładnie ta z `mapa_zajetosci.npz`.
2. **Węzły.** Z `siatka.json` (jeśli pliku nie ma albo podano `--krok`, siatka jest budowana od nowa).
3. **Kolejność.** Odległości między węzłami liczone po drodze, którą robot może przejechać (Dijkstra po
   komórkach przejezdnych), potem najbliższy sąsiad od startu i poprawa 2-opt. Węzły, do których nie da
   się dojechać ze startu, są pomijane.
4. **Start.** Najpierw kalibracja jazdy jak w eksploracji (`--bez-kalibracji`: balans kół z `info.json`
   eksploracji). Robot musi stać tam, gdzie zaczynał eksplorację, przodem w tym samym kierunku (eksploracja
   kończy się powrotem na start, więc najprościej uruchomić pomiar zaraz po niej; miejsce startu warto
   zaznaczyć taśmą). Skan startowy jest dopasowywany do mapy w oknie ±0,6 m i ±6°. Inne miejsce:
   `--start X Y KURS` w układzie mapy.
5. **Dojazd.** Ta sama pętla jedź–stań–skanuj co w eksploracji (z pilnowaniem drogi lidarem i wykrywaniem
   utknięcia). Bliżej niż 0,30 m od węzła robot jedzie prosto w punkt, jeśli droga jest przejezdna, i staje
   bliżej niż 5 cm (`--tolerancja`). Gdy bliżej podjechać się nie da (np. ktoś postawił krzesło),
   pomiar jest robiony, jeśli robot stoi do 0,15 m od węzła; dalej węzeł jest pomijany z powodem.
6. **Pomiar.** Robot stoi; seria odczytów (domyślnie 10 co 0,5 s): RSSI połączenia z punktem dostępowym,
   prędkość nadawania i odbioru, częstotliwość, BSSID; potem ping do bramy (5 pakietów). Do pomiaru
   zapisuje się położenie z dopasowania skanu, a nie położenie węzła. Robot się nie obraca, więc antena
   ma w każdym węźle tę samą orientację.
7. **Koniec.** Powrót na start, zapis i mapa pokrycia.

### Uruchomienie

```bash
cd ~/FARO/src
uv run python mapowanie/wifi.py                                     # sam pomiar w miejscu (robot stoi)
uv run python mapowanie/pomiar_wifi.py dane/eksploracja_XXXX --tylko-plan   # kolejność węzłów, plan_trasy.png (też na laptopie)
uv run python mapowanie/pomiar_wifi.py dane/eksploracja_XXXX --krokowo      # pierwsza próba: Enter przed każdym odcinkiem
uv run python mapowanie/pomiar_wifi.py                              # najnowsza eksploracja, Enter = start
uv run python mapowanie/mapa_wifi.py dane/wifi_XXXX                 # mapa pokrycia ponownie (też na laptopie)
```
Karta Wi-Fi musi być połączona z siecią, której pokrycie się mierzy. Przy SSH przez tę samą sieć
uruchamiaj w `tmux`: zerwanie połączenia nie przerwie przejazdu.

| Opcja | Domyślnie | Znaczenie |
|-------|-----------|-----------|
| `--tylko-plan` | wył. | bez jazdy: kolejność węzłów i `plan_trasy.png` w folderze eksploracji |
| `--krok` | z `siatka.json` | zbuduj siatkę od nowa z tym krokiem [m] |
| `--probki`, `--odstep` | 10, 0,5 | odczytów w węźle i odstęp między nimi [s] |
| `--bez-kalibracji` | wył. | bez kalibracji jazdy na starcie; balans kół z eksploracji |
| `--bez-pingu` | wył. | bez pingu do bramy |
| `--iperf ADRES` | wył. | test przepustowości `iperf3` w każdym węźle (na laptopie `iperf3 -s`) |
| `--skan-sieci` | wył. | skan wszystkich sieci w węźle (`sudo -n iw scan`, ok. 3 s) |
| `--tolerancja` | 0,05 | jak blisko węzła stanąć [m] |
| `--start X Y KURS` | 0 0 0 | przybliżone położenie startowe w układzie mapy [m, m, °] |
| `--max-czas` | 40 | limit czasu przejazdu [min] |
| `--krokowo`, `--bez-powrotu`, `--kierunki`, `--margines`, `--max-odcinek` | | jak w `eksploracja.py` |

### Mapa pokrycia (`mapa_wifi.py`)

- **IDW** (wykładnik p = 2): w punkcie pomiarowym daje dokładnie wartość zmierzoną.
- **Proces gaussowski**: RSSI = stała + pole o kowariancji kwadratowo-wykładniczej + szum. Zasięg korelacji,
  wariancja sygnału i wariancja szumu są dobierane z danych (największa wiarygodność brzegowa na siatce
  wartości). Daje też niepewność mapy (odchylenie standardowe).
- **Walidacja krzyżowa** z pominięciem jednego węzła: RMSE i MAE dla IDW (p = 1, 2, 3), procesu
  gaussowskiego (parametry dobierane od nowa w każdym kroku) i średniej z pozostałych węzłów (punkt
  odniesienia, który nie korzysta z położenia).
- Mapę liczy się w komórkach mapy (5 cm) wewnątrz pomieszczenia, bez przeszkód. Inny parametr:
  `--parametr tx_srednia_mbit` (dowolna kolumna z `pomiary.csv`).

### Wyniki

Folder `dane/wifi_RRRRMMDD_GGMMSS/`:

| Plik | Zawartość |
|------|-----------|
| `pomiary.csv` | Węzeł: położenie węzła i pomiaru, odległość od węzła, statystyki serii RSSI (średnia, mediana, odch. std., min, maks.), prędkości łącza, BSSID, ping, status i powód (pominięte węzły też) |
| `probki.csv` | Wszystkie pojedyncze odczyty z czasem |
| `sieci.csv` | Skan sieci (tylko z `--skan-sieci`) |
| `mapa_wifi.png` | IDW, proces gaussowski i jego niepewność na mapie pomieszczenia, wartości w węzłach |
| `interpolacja.json`, `mapa_wifi.npz` | Walidacja krzyżowa, parametry procesu gaussowskiego, siatki wartości |
| `info.json` | Ustawienia, kolejność węzłów, liczba zmierzonych i pominiętych, BSSID |
| `klatki.csv`, `ruchy.csv`, `punkty.npz`, ... | Postoje i odcinki jak w eksploracji (kolumna `wezel`) |

Jeśli karta zmieniała punkt dostępowy w trakcie przejazdu (kilka BSSID), `mapa_wifi.py` to zgłasza:
mapa miesza wtedy sygnał z różnych nadajników.

### Symulacja

```bash
uv run python tests/symulator/symuluj_wifi.py --pokoj prostokat
uv run python tests/symulator/symuluj_wifi.py --pokoj pokoj_L --eksploracja tests/symulator/wyniki/pokoj_L/eksploracja_XXXX
```
Model sygnału w symulatorze jest umowny (tłumienie z odległością, ściany, pole cienia, drobne zaniki
i szum odczytu); służy do sprawdzenia programu, nie do wniosków o metodach. Symulacja porównuje położenia
pomiarów i mapy z prawdą (`ocena_wifi.json`, `ocena_wifi.png`).

## Stan projektu

Zrobione: napęd na czterech kołach Mecanum z korektą kursu z żyroskopu, lidar, mapowanie przy jeździe
do ściany (sprawdzone taśmą), eksploracja pomieszczenia z SLAM-em (sprawdzona w symulacji, czeka na
pierwszą próbę na robocie), siatka punktów pomiarowych na mapie (`mapowanie/siatka.py`), przejazd po
węzłach z pomiarem Wi-Fi i mapa pokrycia (`mapowanie/pomiar_wifi.py`, `mapa_wifi.py`; sprawdzone w symulacji,
czeka na pierwszą próbę na robocie).
