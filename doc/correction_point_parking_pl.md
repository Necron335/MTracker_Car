# Parkowanie z automatycznym punktem korekcyjnym

Ta gałąź dodaje planowanie: odcinek prosty do punktu korekcyjnego, a następnie podwójną klotoidę do punktu końcowego. Punkt końcowy jest podawany względem pozycji początkowej. Punkt korekcyjny jest wyznaczany automatycznie z geometrii opisanej w artykule IEEE Access 2023.

## Parametry

| Parametr | Znaczenie |
|---|---|
| `goal_x` | Współrzędna celu wzdłuż kierunku jazdy wstecznej, względem startu [m]. Dodatnie X oznacza kierunek przeciwny do przodu samochodu. |
| `goal_y` | Poprzeczne przesunięcie celu w układzie jazdy wstecznej [m]. Dodatnie Y oznacza lewą stronę patrząc w kierunku cofania. |
| `initial_yaw_deg` | Globalna początkowa orientacja nadwozia względem osi +X układu `odom` [stopnie]. Wartość jest używana do resetowania odometrii. Nie jest to kąt kamery RViz ani względny kąt początkowy względem pozycji końcowej. |
| `constant_speed_mps` | Moduł prędkości jazdy [m/s]. |
| `correction_clothoid_speed_mps` | Prędkość projektowa używana do wyznaczenia długości przejściowej `Lmin` w obliczeniu punktu korekcyjnego [m/s]. Nie zmienia bezpośrednio prędkości jazdy robota. |
| `max_steering_rate_deg_s` | Maksymalna szybkość skrętu kół [°/s]. Wpływa na `Lmin` i ogranicza szybkość zmian komendy kierownicy. Należy użyć wartości zmierzonej dla serwa. |
| `arcRatio` | Stosunek długości łuku kołowego do długości klotoidy dla istniejącego generatora podwójnej klotoidy. |
| `enable_motion` | Zezwolenie na sterowanie. Domyślnie ruch jest wyłączony. |

Współrzędne celu są podawane w układzie odniesienia jazdy wstecznej, a nie bezpośrednio w globalnym układzie `odom`. Początkowa orientacja z odometrii obraca całą trajektorię do świata. Przyjęto, że końcowa orientacja nadwozia jest równoległa do początkowej, dlatego względny kąt `theta_Einit` z równania (26) wynosi w tej wersji 0°. Parametr `initial_yaw_deg` obraca cały układ parkowania względem `odom`; nie zmienia względnego kąta między pozycją początkową a końcową.

Ważne: `Lmin` jest zależne od prędkości projektowej i maksymalnej szybkości skrętu. Zbyt duża zadana szybkość skrętu (czyli zbyt krótki odcinek przejściowy) może sprawić, że istniejący generator podwójnej klotoidy nie znajdzie trajektorii spełniającej minimalny promień skrętu. Wtedy `/preview` zwróci błąd i robot nie rozpocznie ruchu. Nie należy zwiększać mechanicznych limitów skrętu tylko po to, aby wymusić plan; najpierw trzeba zmierzyć szybkość serwa i sprawdzić geometrię.

## Wybór manewru

- Jeżeli punkt korekcyjny leży za początkową pozycją w kierunku jazdy wstecznej, robot cofa do punktu korekcyjnego i kontynuuje cofanie po podwójnej klotoidzie (jeden manewr).
- Jeżeli punkt korekcyjny leży przed robotem w kierunku jazdy do przodu, robot jedzie do niego prosto, zatrzymuje się, a następnie cofa po podwójnej klotoidzie (dwa manewry).

W wariancie dwumanewrowym sterownik wymaga zmierzonego zatrzymania przed zmianą kierunku. Odcinek prosty jest sprawdzany razem z klotoidą pod kątem kolizji z przeszkodami.

Generator miał odwrócony znak pierwszego skrętu dla celu z niezerowym przesunięciem poprzecznym: wygenerowana krzywa kończyła się po przeciwnej stronie niż zadany punkt, przez co wszystkie kandydaty były odrzucane jako geometrycznie niepoprawne. W aktualnej gałęzi znak został skorygowany, a test regresyjny sprawdza cele po obu stronach osi.

## RViz i usługi

- Zielona linia `/clothoid_reverse_controller/reference_path` przedstawia pełną trasę.
- Pomarańczowa sfera i etykieta `Correction point` oznaczają punkt korekcyjny.
- Zielona sfera oznacza punkt końcowy.
- Obrysy przeszkód i aktualna pozycja samochodu pozostają widoczne.
- Gdy żaden kandydat nie spełnia ograniczeń, RViz pokazuje wszystkie wygenerowane odrzucone trajektorie: czerwone oznaczają przekroczenie limitu skrętu, pomarańczowe kolizję, a fioletowe oba problemy. Tekst diagnostyczny pokazuje także liczbę kandydatów, których geometrii nie udało się w ogóle skonstruować.
- Odrzucone krzywe są publikowane wyłącznie jako markery diagnostyczne na `/clothoid_reverse_controller/diagnostic_trajectories`, nie jako `/reference_path`; kontroler nie zapisuje ich jako aktywnego planu, więc usługa `/start` ich nie uruchomi.
- Markery diagnostyczne są wysyłane dopiero po zmianie podglądu, a nie przy każdej wiadomości odometrii. RViz ma dla nich osobny display `Rejected trajectory candidates`.

Po uruchomieniu najpierw wygeneruj podgląd, bez wysyłania poleceń ruchu:

```bash
ros2 service call /clothoid_reverse_controller/preview std_srvs/srv/Trigger '{}'
```

Dopiero po sprawdzeniu całej trasy w RViz uruchom:

```bash
ros2 service call /clothoid_reverse_controller/start std_srvs/srv/Trigger '{}'
```

Aby zatrzymać lub anulować:

```bash
ros2 service call /clothoid_reverse_controller/cancel std_srvs/srv/Trigger '{}'
```

## Przykład uruchomienia

Przykład dla robota fizycznie ustawionego pod kątem 180° względem osi `odom +X`, z celem 1.75 m w kierunku jazdy wstecznej:

```bash
ros2 launch mtrackercar clothoid_reverse.launch.py \
  obstacle_file:=example_recess.yaml \
  reset_odom_x:=0.0 reset_odom_y:=0.0 \
  initial_yaw_deg:=180.0 \
  goal_x:=1.75 goal_y:=0.0 \
  constant_speed_mps:=0.05 \
  correction_clothoid_speed_mps:=0.05 \
  max_steering_rate_deg_s:=45.0 \
  arcRatio:=1.0 enable_motion:=false rviz:=true
```

Domyślnie `enable_motion:=false`; podgląd można wtedy wygenerować bez napędzania samochodu. Do jazdy trzeba ponownie uruchomić launch z `enable_motion:=true`, sprawdzić podgląd i wywołać usługę `/start`.

Przed uruchomieniem upewnij się, że rzeczywisty kierunek nadwozia zgadza się z `initial_yaw_deg`. Wartość ustawia orientację w odometrii, ale nie obraca fizycznie samochodu.

## Wzory i ograniczenia

Punkt korekcyjny wykorzystuje konstrukcję z równań (22)-(26) dodatku artykułu: Fresnel, `Rmin`, `Lmin`, środek okręgu i numeryczne rozwiązanie równania (25). Długość `Lmin` wynika z `correction_clothoid_speed_mps`, maksymalnego kąta skrętu i maksymalnej szybkości skrętu.

W równaniu (23) publikacja drukuje `y_cl = y_r + R sin(theta_r)`, ale zastosowanie tego zapisu nie odtwarza przykładu liczbowego autorów. W kodzie użyto geometrycznego składnika `R cos(theta_r)`; równanie (26) pozostaje z kątem `alpha = acos(...) - mu + theta_Einit`. Dla przykładu z artykułu (`a=2.588 m`, `delta_max=33 deg`, `Vlongi=0.3 m/s`, `steering_rate=20 deg/s`, `theta_init=-10 deg`) wynik jest bliski `(8.17, 4.00) m`, zgodnie z wartością około `(8.2, 4.0) m`. Traktujemy więc zapis sin w równaniu (23) jako prawdopodobną literówkę w publikacji, a nie jako potwierdzony wzór.

Końcowy odcinek jest generowany przez aktualny symetryczny generator podwójnej klotoidy projektu. Nadal obowiązuje jego ograniczenie kąta punktu końcowego do ±45° względem stycznej początkowej i ograniczenie minimalnego promienia wynikające z limitu skrętu. Dla geometrii poza tym zakresem podgląd zwróci błąd zamiast tworzyć niewykonalną trasę. Optymalizacja MOPSO prędkości z artykułu nie jest w tej zmianie implementowana.

**Stan implementacji:** generowanie fragmentu krzywoliniowego nadal używa dotychczasowego `build_plan()`, który dopasowuje własny promień z końców i `arcRatio`. Artykuł wymaga natomiast wyznaczenia geometrii krzywych z ustalonego `Rmin` oraz równań (27)–(28). Dla niektórych punktów korekcyjnych obecny generator odrzuca wszystkie kandydaty z powodu zbyt małego promienia. Do czasu zastąpienia tego fragmentu konstrukcją z (27)–(28) nie należy uruchamiać jazdy na tej gałęzi; można jej używać wyłącznie do podglądu/diagnostyki geometrii.

## Testy

```bash
colcon test --packages-select mtrackercar
colcon test-result --test-result-base build/mtrackercar --verbose
```
