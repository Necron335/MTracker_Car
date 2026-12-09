# Planowanie cofania do wnęki z kontrolą kolizji

## Konfiguracja przeszkód

Przeszkody są przechowywane jako YAML w katalogu `obstacles/`. Przy starcie podaje
się nazwę pliku, np. `obstacle_file:=example_recess.yaml`; plik jest odczytywany
z katalogu `obstacles/` zainstalowanego pakietu ROS 2. W YAML `opening_start` oznacza początek otworu
wzdłuż osi ściany, a `yaw_rad` określa kierunek tej osi. `inward_sign` wybiera,
po której stronie ściany znajduje się wnęka: +1 dla lewej normalnej, -1 dla prawej.

Przykład `example_recess.yaml`:
- początek otworu: (1.5, -0.5) m,
- ściana wzdłuż +Y (yaw=pi/2),
- szerokość otworu: 1.0 m,
- głębokość: 0.30 m,
- wnęka skierowana w +X.

Ta przykładowa geometria zakłada, że samochód stoi po stronie x<1.5 m,
przodem w kierunku -X (yaw nadwozia około pi), i cofa w kierunku +X.

## Model samochodu i punkt odniesienia

Odometria opisuje punkt odniesienia na środku tylnej osi. Prostokąt nadwozia ma
29 x 22 cm. Punkt osi znajduje się 3.5 cm od tylnej krawędzi nadwozia, zatem
przód nadwozia jest 25.5 cm przed punktem odniesienia. Obrys jest obracany
według yaw nadwozia (plan jest planem ruchu wstecz, więc yaw nadwozia jest
przeciwny do stycznej ścieżki).

Domyślna dodatkowa rezerwa kolizyjna to 5 mm. Można ją ustawić parametrem
`collision_clearance_m`.

## Wybór arcRatio

Po wywołaniu usługi `/clothoid_reverse_controller/preview` lub `/start`, gdy dostępna jest
świeża i nieruchoma odometria, kontroler przeszukuje arcRatio od 0.10 do 3.00
co 0.05. Dla każdej wartości generator ponownie rozwiązuje geometrię pod ten
sam punkt końcowy, następnie przelicza ją do układu odometrii i sprawdza
pełny prostokątny obrys auta wzdłuż całej trajektorii. Odrzucane są również
geometrie przekraczające limity skrętu. Wybierana jest najkrótsza bezkolizyjna
trajektoria. Jeżeli żadna nie pasuje, usługa start zwraca błąd i samochód nie
rusza.

Sprawdzanie wykorzystuje wielokąty i test osi separujących (SAT), a ścieżka
jest próbkowana co najwyżej co 1 cm. Dotknięcie ściany jest traktowane jako
kolizja. Jest to planistyczna kontrola geometrii 2-D, a nie certyfikacja
bezpieczeństwa ruchu: poślizg, błędy odometrii, opóźnienie hamowania i dynamika
pojazdu wymagają osobnego marginesu i prób na symulatorze.

## Uruchomienie

Ważne: `xf` i `yf` nadal określają punkt końcowy ścieżki w lokalnym układzie
planera. Plik YAML opisuje wyłącznie ścianę i wnękę; nie wyznacza automatycznie
miejsca zaparkowania. Dla parkowania równoległego punkt końcowy musi mieć
przesunięcie poprzeczne względem kierunku początkowego. Przy `theta0:=0`,
`yf:=0` daje odcinek prosty — nie manewr parkowania. Znak `yf` wybierz
w stronę wnęki. Przykładowo, jeśli ściana jest równoległa do osi X, wnęka
otwiera się w stronę +Y (`yaw_rad: 0`, `inward_sign: 1)), a samochód
zaczyna z `y0=0), wartość próbna to `yf:=0.15`. Dostosuj ją do położenia
rzeczywistej wnęki i sprawdź obrys auta w RViz.

Przykładowa scena zakłada pozycję początkową odometrii (0, 0), yaw=pi,
i cel względny (1.75, 0.15). Dostosuj te wartości do rzeczywistej odometrii
oraz strony, po której znajduje się wnęka:

```bash
ros2 launch mtrackercar clothoid_reverse.launch.py \
  obstacle_file:=example_recess.yaml \
  reset_odom_x:=0.0 reset_odom_y:=0.0 reset_odom_theta:=3.14159265 \
  x0:=0.0 y0:=0.0 xf:=1.75 yf:=0.15 theta0:=0.0 \
  enable_motion:=false rviz:=true
```

W RViz ustawionym na `odom` są publikowane:
- ściana i elementy wnęki jako bryły,
- samochód jako prostokąt 29 x 22 cm,
- trajektoria jako `nav_msgs/Path`,
- cel jako zielona kula.

Wizualizacja jest publikowana na
`/clothoid_reverse_controller/visualization`, ścieżka na
`/clothoid_reverse_controller/reference_path`. W RViz samochód porusza się
razem z odometrią. Trajektoria i punkt celu pojawiają się po udanym wyborze
planu przez usługę `/clothoid_reverse_controller/preview`.

Najpierw wygeneruj sam podgląd (bez ruchu):

```bash
ros2 service call /clothoid_reverse_controller/preview std_srvs/srv/Trigger '{}'
```

Przeszukiwanie 59 wartości `arcRatio` może potrwać kilkadziesiąt sekund.
W tym czasie samochód pozostaje nieruchomy i nie są wysyłane komendy jazdy.
Po zakończeniu podglądu poczekaj około sekundę, aby kontroler odebrał świeżą
odometrię. Jeśli uruchomiono go z `enable_motion:=true`, możesz teraz wywołać
`/start`. Przy pierwszym podglądzie zalecane jest jednak `enable_motion:=false`:
po ocenie sceny w RViz uruchom launch ponownie z `enable_motion:=true`, a w
nowym procesie ponownie wywołaj `/preview` (podgląd nie jest zachowywany
między restartami). Dopiero po ponownym podglądzie i odświeżeniu odometrii
uruchom:

```bash
sleep 1
ros2 service call /clothoid_reverse_controller/start std_srvs/srv/Trigger '{}'
```

`/start` nie wykonuje ponownie kosztownego przeszukiwania. Aktywuje ostatni
podgląd tylko wtedy, gdy odometria jest świeża, samochód stoi, a jego pozycja
nie zmieniła się od chwili planowania (maks. 3 cm i 3 stopnie). W przeciwnym
razie trzeba ponownie wywołać `/preview`. Usługa `/preview` nigdy nie wysyła
komendy jazdy. Samo ustawienie `enable_motion:=true` nie uruchamia samochodu;
ruch zaczyna się dopiero po wywołaniu `/start`.
