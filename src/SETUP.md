# FARO: konfiguracja i podstawowe komendy

Dane Raspberry Pi: hostname `faro`, użytkownik `tymon`.

## Połączenie przez SSH

Komputer i Raspberry Pi muszą być w tej samej sieci Wi-Fi (Pi 3 B obsługuje tylko 2.4 GHz).

Bezpośrednio:
```bash
ssh tymon@faro.local
ssh tymon@<adres IP>
```
Adres IP sprawdzisz na Pi komendą `hostname -I`. Router może go zmieniać (DHCP).

### Skrót przez nazwę ustawioną w konfiguracji SSH

Na laptopie dopisz do pliku `~/.ssh/config` (Windows: `C:\Users\Tymon\.ssh\config`):
```
Host faro
    HostName faro.local
    User tymon
```
Gdy `faro.local` nie działa, wpisz w `HostName` aktualny adres IP. Potem wystarczy:
```bash
ssh faro
```

Uwaga: hotspot z iPhone'a (iOS 18+) blokuje ruch między urządzeniami, więc SSH tam nie zadziała.
Użyj sieci domowej albo hotspotu Windows (2.4 GHz).

## Kod na Raspberry Pi

```bash
cd ~/FARO
git pull origin main
```
Push z Pi wymaga prawdziwego e-maila w `git config user.email` oraz logowania do GitHuba
tokenem (PAT, zakres `repo`) albo kluczem SSH. Hasło do konta nie działa.

## Sprawdzanie spadków napięcia (throttled)

```bash
vcgencmd get_throttled
```

| Wynik | Znaczenie |
|-------|-----------|
| `throttled=0x0` | Wszystko w porządku |
| `0x50000` | Spadek napięcia i throttling wystąpiły od startu, już ich nie ma |
| `0x50005` | Spadek napięcia i throttling trwają teraz |

Bity: 0 = niskie napięcie teraz, 2 = throttling teraz, 16 = niskie napięcie od startu,
18 = throttling od startu. Wartość zeruje się dopiero po restarcie Pi.

## Temperatura Raspberry Pi

```bash
vcgencmd measure_temp
```
Wynik wygląda np. tak: `temp=48.3'C`. To samo w milistopniach (48300 = 48,3°C):
```bash
cat /sys/class/thermal/thermal_zone0/temp
```
Podgląd na żywo co sekundę (przerwanie: Ctrl+C):
```bash
watch -n 1 vcgencmd measure_temp
```
Gdy temperatura jest zbyt wysoka, Pi zmniejsza taktowanie, co widać też w `vcgencmd get_throttled`
(wartość inna niż `0x0`). Temperaturę warto sprawdzać po dłuższej pracy lidaru i SLAM-u w zamkniętej obudowie.

Przydatne też: `pinout` (opis pinów GPIO), `hostname -I` (adres IP).

## Bezpieczne wyłączenie Raspberry Pi

```bash
sudo shutdown -h now
```
(albo `sudo poweroff`). Odłącz zasilanie dopiero, gdy zielona dioda przestanie migać
i zgaśnie. Odcięcie prądu w trakcie pracy może uszkodzić kartę SD.

Restart: `sudo reboot`.

## Zasilanie robota

- Najpierw podłącz zasilanie Pi, potem akumulatory sterowników.
- Wspólna masa (GND) sterowników i Pi jest połączona w jednym punkcie (WAGO).
- Po zakończeniu testów odłącz akumulatory.

## Środowisko Python na Raspberry Pi (uv)

Zależności są w `src/pyproject.toml`. Biblioteki tylko dla Pi (gpiozero, lgpio, smbus2) są w grupie `robot`,
więc na laptopie wystarczy zwykłe `uv sync`.

Instalacja uv na Pi (jednorazowo) i środowiska. Biblioteka `lgpio` nie ma gotowej wersji dla Pythona 3.13
na Pi, więc jest budowana ze źródeł i wymaga pakietów systemowych:
```bash
sudo apt install -y swig liblgpio-dev python3-dev build-essential
curl -LsSf https://astral.sh/uv/install.sh | sh
source $HOME/.local/bin/env   # albo otwórz terminal od nowa
cd ~/FARO/src
uv sync --group robot --python /usr/bin/python3
```
Skrypty uruchamia się z folderu `src`:
```bash
uv run python tests/hardware_tests/test_przod_2s.py
```
Opcja `--python /usr/bin/python3` zmusza uv do użycia systemowego Pythona zamiast pobierania własnego.

## Czujnik IMU LSM6DSOX (I2C)

Podłączenie (4 przewody, Pi wyłączone podczas podłączania):

| Pin płytki LSM6DSOX | Pin fizyczny Raspberry Pi | Funkcja |
|---------------------|---------------------------|---------|
| VIN | 1 | 3,3 V |
| GND | 6 | masa |
| SDA | 3 | GPIO2 (SDA) |
| SCL | 5 | GPIO3 (SCL) |

Pozostałe piny zostają wolne. Pin `3Vo` jest wyjściem regulatora płytki, nie zasilaniem. Pin `DO` wolny
daje adres 0x6A (po podciągnięciu do 3,3 V adres to 0x6B).

Pierwsze uruchomienie:
```bash
sudo raspi-config nonint do_i2c 0
sudo apt install -y i2c-tools
sudo reboot
i2cdetect -y 1        # w tabeli powinno być 6a
cd ~/FARO/src && uv run python tests/hardware_tests/test_imu.py
```

## Długie programy przez SSH (tmux)

Eksploracja trwa kilka minut. Gdy SSH się zerwie, program zatrzymuje robota i zapisuje dane. Żeby działał
dalej mimo zerwania połączenia, uruchom go w `tmux`:
```bash
sudo apt install -y tmux        # jednorazowo
tmux new -s faro                # nowa sesja
cd ~/FARO/src && uv run python mapowanie/eksploracja.py
```
Odłączenie od sesji (program działa dalej): Ctrl+B, potem D. Powrót: `tmux attach -t faro`.

## Testy na laptopie (bez robota)

```bash
cd C:\Users\Tymon\Desktop\FARO\src
uv sync
uv run pytest                                          # testy jednostkowe mapowania
uv run python tests/symulator/symuluj.py --pokoj pokoj_L   # symulacja eksploracji
```
`pytest` pomija `tests/hardware_tests` (te skrypty od razu uruchamiają silniki).
