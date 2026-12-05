# Kontekst projektu FARO

Ten plik jest dla agenta jedynym źródłem faktów o projekcie. Gdy autor poda nową informację albo coś się zmieni, popraw plik i zmień datę. Rzeczy planowane opisuj jako planowane, nigdy jako wykonane.

Stan na: 2026-11-27

## Osoby i formalności

- **Autor:** Tymon Szyler, kierunek Inżynieria Obliczeniowa, Wydział Inżynierii Metali i Informatyki Przemysłowej (WIMiIP) AGH, studia I stopnia, IV rok.
- **Promotor (opiekun):** Piotr Kustra. W podziękowaniach pracy przykładowej występuje jako dr inż. Aktualny tytuł sprawdź przed wpisaniem na stronę tytułową.
- **Konsultant i proponowany recenzent:** Opaliński – prowadził na kierunku zajęcia z sieci komputerowych i administracji systemów. Promotor zamierza zaproponować go na recenzenta; dla kierunku Inżynieria Obliczeniowa decyzję podejmuje kierownik Katedry Informatyki Stosowanej i Modelowania. Imię i tytuł: [DO UZUPEŁNIENIA].
- **Tekst pracy:** konsultacji z Opalińskim nie przywołuje się w treści pracy (decyzja autora, 23.11.2026).
- **Forma:** według zasad dyplomowania WIMiIP (od stycznia 2026) studia I stopnia kończą się projektem dyplomowym. Promotor nazywa dokument „pracą dyplomową” – oba określenia dotyczą tego samego dokumentu.
- **Rejestracja:** autor wgrywa plik do APD (USOS), który przesyła go do Jednolitego Systemu Antyplagiatowego (JSA). Na studiach stacjonarnych projekt trzeba zarejestrować do końca lutego. Opiekun wpisuje recenzję najpóźniej 5 dni roboczych przed tym terminem, więc wersję końcową trzeba oddać wcześniej. Tytuł podaje się po polsku i po angielsku.
- **Strona tytułowa:** oficjalny wzór WIMiIP ze strony dla dyplomantów; nie tworzyć własnej.
- **Obrona:** prezentacja ok. 7 minut (maksymalnie 10), razem z dyskusją ok. 20 minut (wskazówki redakcyjne WIMiIP).

## Temat

- **Tytuł oficjalny:** [DO UZUPEŁNIENIA – dokładnie tak jak w APD, po polsku i po angielsku]
- **Tytuł roboczy:** Autonomiczny robot mobilny do mapowania pomieszczeń i pomiaru pokrycia sieci Wi-Fi
- **Idea:** robot FARO samodzielnie buduje lidarem mapę pomieszczenia (SLAM) i zna na niej swoje położenie. W wybranych punktach mierzy jakość połączenia Wi-Fi, a z tych pomiarów metodą interpolacji przestrzennej wyznacza mapę pokrycia sieci i nakłada ją na mapę pomieszczenia.
- **Uzasadnienie:** pokrycie Wi-Fi w budynkach sprawdza się zwykle ręcznie – osoba z laptopem lub telefonem obchodzi pomieszczenia i zapisuje wyniki wraz z położeniem. Robot ma wykonywać takie pomiary powtarzalnie i sam przypisywać im położenie.
- **Wnioski z konsultacji z Opalińskim (21.09.2026):** pomysł jest dobry, jeśli robot autonomicznie mapuje teren, zna swoje położenie i sam nakłada mapę pokrycia. Sam pomiar sieci był już przedmiotem innych prac (np. pomiar telefonem), dlatego o wartości pracy decyduje autonomia. Lidar będzie potrzebny. Uwaga Opalińskiego: pole magnetyczne enkoderów może zakłócać pomiary – [DO WYJAŚNIENIA: których pomiarów dotyczy uwaga].
- **Promotor (21.09.2026)** zaakceptował ten kierunek tematu („mamy rozwiązanie problemu tematyki”).
- **Rozszerzalność (argument autora):** platforma, która zna swoje położenie, pozwala mapować dowolną wielkość mierzoną czujnikiem, np. stężenie tlenku węgla. To materiał do kierunków dalszych prac, nie do zakresu.

## Rdzeń obliczeniowy – argument na obronę na Inżynierii Obliczeniowej

Robot jest platformą pomiarową. Wkład obliczeniowy pracy stanowią:

- SLAM 2D z lidarem: estymacja położenia i mapy (filtr cząsteczkowy albo optymalizacja grafu położeń, dopasowanie skanów),
- kinematyka platformy z kołami Mecanum (zadanie proste i odwrotne), odometria, ewentualnie fuzja z IMU,
- interpolacja przestrzenna pomiarów (IDW, kriging, proces gaussowski) z jawnym uwzględnieniem szumu RSSI,
- ocena jakości: błąd mapy względem wymiarów zmierzonych ręcznie, powtarzalność lokalizacji, walidacja krzyżowa interpolacji (np. RMSE).
- **Cel dokładności mapy (autor, 24.11.2026):** wymiary pomieszczenia na mapie z dokładnością co najmniej 90%, czyli błąd względny |d_mapa − d_zmierzona| / d_zmierzona nie większy niż 10%. Do potwierdzenia z promotorem: czy kryterium dotyczy każdej zmierzonej odległości, czy średniej. Pomiar wzorcowy dalmierzem na wysokości płaszczyzny skanowania; w zestawie także obie przekątne pomieszczenia.

## Historia decyzji (żeby nie wracać do odrzuconych pomysłów)

- Na początku FARO miał być robotem kroczącym wzorowanym na TARS z filmu „Interstellar”. Uczenie chodu metodą uczenia ze wzmocnieniem odrzucono jako zbyt trudne w dostępnym czasie.
- Promotor zapytał, po co robot kroczący na płaskiej powierzchni, skoro pojazd zrobi to szybciej. Wybrano więc robota kołowego.
- Autor pracuje w Nokii przy testach sieci, ale świadomie nie korzysta ze sprzętu ani z niepublicznej wiedzy firmy. Wybrano Wi-Fi zamiast sieci komórkowej, bo karta Wi-Fi jest wbudowana w Raspberry Pi i nie ma problemów z patentami.
- Po konsultacji z Opalińskim temat poszerzono o SLAM z lidarem.

## Sprzęt (stan na 2026-11-22)

| Element | Model / opis | Stan |
| --- | --- | --- |
| Podwozie | aluminiowe podwozie 4WD z czterema kołami Mecanum (zestaw); nazwa zestawu: [DO UZUPEŁNIENIA] | zmontowane |
| Silniki | 4 motoreduktory DC typu TT z zestawu | zamontowane; bez enkoderów (decyzja autora, 24.11.2026: koła Mecanum się ślizgają, więc odometria z kół byłaby niedokładna) |
| Sterowniki silników | 2 × moduł L298N: jeden na oś przednią, drugi na oś tylną (osobny kanał dla każdego koła); kierunek kanałów osi tylnej odwracany programowo | podłączone; sterownik osi przedniej działa nieprawidłowo po zdarzeniach z listopada; planowana wymiana (typ: [DO UZUPEŁNIENIA]) |
| Komputer | Raspberry Pi 4 Model B (używany w próbach); zapasowo Raspberry Pi 3 Model B v1.2; wbudowana karta Wi-Fi służy też jako czujnik | w Pi 4 B nieprawidłowo działają linie GPIO21, GPIO25, GPIO26 (test rezystorów podciągających i ściągających) |
| Lidar | SLAMTEC RPLIDAR A1M8 (naklejka: A1M8-R5) z adapterem USB–UART, podłączony do portu USB Raspberry Pi | podłączony |
| IMU | Adafruit LSM6DSOX (I2C, adres 0x6A); styki GPIO: 1 (3,3 V), 3 (SDA), 5 (SCL), 6 (GND); zastąpił planowany MPU-6050 | kupiony |
| Kamera | w modelu CAD: Arducam IMX519 | niezamontowana; decyzja o zakresie otwarta |
| Zasilanie | tor 5 V: powerbank 5 V / 3 A → Raspberry Pi (USB-C); z Pi zasilane lidar (USB) i IMU (3,3 V); tor napędu: pakiet 2S z 2 × LG INR18650 MH1 (zmierzone 8,02 V) → wejścia mocy L298N; zacisk 5 V modułów L298N niepodłączony do Pi; wspólna masa w złączce WAGO 221; bez przetwornicy | w użyciu; chwilowy spadek napięcia po podłączeniu lidaru do Raspberry Pi 3 B (get_throttled 0x50000); planowane: bezpiecznik, wyłącznik, grubsze przewody; model i pojemność powerbanku: [DO UZUPEŁNIENIA] |
| Obudowa | SolidWorks: obudowa 200 × 175 × 81 mm (dno 4 mm; 12 tulei Ø8 mm, wysokość 5 mm; otwory Ø3,0 mm w rozstawie 37,5 × 37,5 mm dla dwóch L298N i Ø2,4 mm w rozstawie 58 × 49 mm dla Raspberry Pi), pokrywa 200 × 175 mm, półka środkowa, statyw lidaru 98,9 × 71,9 × 17 mm (pochodzenie statywu: [DO UZUPEŁNIENIA]); eksport STL z 14.11.2026 | zaprojektowana; druk: [DO UZUPEŁNIENIA] |

Przypisanie GPIO w prototypie (numeracja BCM, w nawiasie numer styku): oś przednia – IN1 5 (29), IN2 6 (31), ENA 11 (23), IN3 13 (33), IN4 19 (35), ENB 26 (37); oś tylna – IN1 7 (26), IN2 8 (24), ENA 12 (32), IN3 16 (36), IN4 20 (38), ENB 25 (22); masa – styk 39. Wejścia EN tylko na liniach GPIO9–27 (domyślny rezystor ściągający po starcie). Wejścia ENB wymagają nowego przypisania (GPIO25 i GPIO26 uszkodzone).

## Uruchamianie prototypu (listopad 2026)

- ENA osi tylnej na GPIO8 (domyślny rezystor podciągający) – silnik ruszał sam po starcie komputera; po przeniesieniu EN na GPIO12 problem ustąpił.
- Iskrzenie przy zetknięciu przewodów z aluminiowym podwoziem i nadtopiona izolacja przewodów przy koszyku ogniw; test rezystorów wykazał nieprawidłowe działanie GPIO21, GPIO25, GPIO26; sterownik osi przedniej działa nieprawidłowo. Przyczyna według oceny autora: [DO UZUPEŁNIENIA].
- Drugie nadtopienie izolacji przy próbie zasilania silników przez przetwornicę LM2596; przyczyna nieustalona.
- Przerywana praca silników – przewody zaciśnięte na izolacji w złączach śrubowych; po poprawieniu silniki pracują bez przerw.
- Spadek napięcia zasilania (vcgencmd get_throttled: 0x50000, czyli wystąpił od startu, a w chwili odczytu go nie było) – na Raspberry Pi 3 B zasilanym z powerbanku, tylko po podłączeniu lidaru w czasie pracy; lidar dalej działał. Bez lidaru: 0x0 (autor, 27.11.2026; wcześniejsza informacja „także bez lidaru” była błędna). Hipoteza: chwilowy spadek przy rozruchu lidaru – do potwierdzenia (dmesg -w przy podłączaniu).
- 27.11.2026: próby sterownika L298N i silnika na Raspberry Pi 3 B; ENB przeniesione na GPIO22 (pin 15).
- W pracy nie opisuje się tych zdarzeń (zwarcia, nadtopienia, uszkodzone linie GPIO, ostrzeżenia o napięciu) – decyzja autora z 24.11.2026; praca opisuje tylko wynikające z nich rozwiązania konstrukcyjne (wejścia EN na liniach z rezystorem ściągającym, obudowa z tworzywa, planowany bezpiecznik i wyłącznik). Praca przykładowa też nie opisuje awarii przy budowie prototypu.

## Oprogramowanie (plany – nic nie jest jeszcze wybrane na stałe)

- Python ≥ 3.11; zależności repozytorium: numpy, pandas, pytest, ruff; menedżer pakietów uv.
- Sterowanie silnikami w prototypie: Python, gpiozero (Motor) z backendem lgpio; PWM na wejściach IN, wejście EN w stanie wysokim w czasie pracy programu; skrypty testowe na Raspberry Pi: test.py, test_silnikow.py, test_pinow.py.
- SLAM: [DO WYBORU]. Kandydaci do porównania w przeglądzie: slam_toolbox (ROS 2), Cartographer, GMapping, Hector SLAM, lekkie biblioteki w Pythonie.
- Skutek braku enkoderów (research 24.11.2026): SLAM musi działać bez odometrii z kół. Cartographer 2D może opierać się na korelacyjnym dopasowaniu skanów (FAQ Cartographer: kosztowne obliczeniowo, często zbędna odometria i IMU); Hector SLAM nie wymaga odometrii, ale korzysta z wysokiej częstotliwości skanowania (Kohlbrecher i in. 2011; RPLIDAR A1M8 ma tylko 5,5 Hz); slam_toolbox i GMapping potrzebują osobnego źródła odometrii, np. odometrii z lidaru (rf2o_laser_odometry). Żyroskop LSM6DSOX może wspierać estymację obrotu. Przy jednej widocznej ścianie ruch wzdłuż niej jest nieobserwowalny dla lidaru.
- Pomiar Wi-Fi: RSSI z wbudowanej karty (narzędzie `iw`); w każdym punkcie seria próbek, z której zapisuje się średnią i odchylenie standardowe. Opcjonalnie opóźnienie i utrata pakietów (`ping`) oraz przepustowość (`iperf3`).
- Procedura: robot zatrzymuje się w punkcie, wykonuje serię pomiarów i zapisuje (x, y, metryki, czas).
- Interpolacja: porównanie IDW z krigingiem albo procesem gaussowskim. Szum RSSI uwzględniany jawnie (składnik szumu w procesie gaussowskim, efekt samorodka w krigingu).

## Do ustalenia z promotorem

| Sprawa | Fakty | Wartość domyślna do czasu ustalenia |
| --- | --- | --- |
| Objętość | zasady WIMiIP od 2026: 20–35 stron; praca przykładowa: 49 stron | 30–35 stron |
| Numeracja wstępu | wydział: numerować rozdziały od wstępu; praca przykładowa: wstęp bez numeru | bez numeru, jak w pracy przykładowej |
| Numeracja „Literatury” | wydział: bez numeru; praca przykładowa: z numerem | bez numeru |
| Separator dziesiętny | polska norma: przecinek; praca przykładowa: kropka | przecinek |
| Wzór strony tytułowej | wydział ma osobne wzory dla projektu i dla pracy dyplomowej | wzór projektu dyplomowego |
| Zakres użycia GenAI | wytyczne WIMiIP: zakres ustala promotor z dyplomantem | granice z SKILL.md |
| Rozdział „Konwencja edytorska” | wydział: opcjonalny, gdy praca zawiera kod, polecenia i wyjście konsoli | dodać, maksymalnie 1 strona |
