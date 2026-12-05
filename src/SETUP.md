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

Instalacja uv na Pi (jednorazowo) i środowiska:
```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
# otwórz terminal od nowa, potem:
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
