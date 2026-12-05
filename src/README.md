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

## Stan projektu

Zrobione: montaż i uruchomienie napędu na czterech kołach, sterowanie w przód, tył, w bok i obrót
(czasowo, bez sprzężenia zwrotnego), testy sprzętowe. Kolejne etapy: lidar, SLAM, pomiar Wi-Fi
i mapa pokrycia.
