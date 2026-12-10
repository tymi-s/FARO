
0. Zaczynamy od mapy o sztywnym rozmiarze, w każdym z prostopadłych kierunków do robota może on się poruszać na odległość maksymalnie 15 metrów. Czyli mapa jest kwadratem o boku 30 metrów. Na sztywnym rozmiarze mapy obliczenia są prostrze, a prawie każdy pokój zmieści się w takiej przestrzeni.
    Mapa składa się z komórek o boku 5cm. 
    W trakcie jazdy robota, każdej komórce określany jest STAN, stan zależy od następujących parametrów komóki:
        Parametr L - określający jak bardzo robot jest przekonany o tym, że komórka jest zajęta. Im ta liczba jest mniejsza (min -3.0) tym mniejsza pewność. Wartość 0 oznacza że robot nic nie wie o danym punkcie. Im wartość większa (max 3.5) tym robot ma większą pewność. Wzór na tą liczbę L jest następujący ln( p / (1 - p)). Jest to metoda probabilistyczna zwan  Elfes. Liczba p we wzorze to prawdopodobieństwo zajętości. My nie używamy tego wzoru tylko określamy empirycznie parametr L w taki sposób aby mapa szybko się stabilizowała. Jeśli w danym postoju LIDAR trafi w punkt dostaje on +0,9  do wartości parametru L, jeśli nie, to otrzymuje -0,4. Wartości te są na sztywno wprowadzone w programie, na dany postój LIDAR obraca się średnio 6 razy, ale każda komórka dostaje tą wartość RAZ na postój. Jeśli dana komórka nie 


# Co zwraca LIDAR ? 

Lidar zwraca 3 wartości:
- Kąt (0% - 360%) - w którym kierunku głowica wykryła punkt
- Odległość w milimetrach od pierwszego punktu, od którego odbił się promień
- Jakość odbicia - jak mocny był sygnał odbity w porównaniu do sygnału wychodzącego



