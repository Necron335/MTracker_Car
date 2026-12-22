# Parkowanie z punktem korekcyjnym w stałym układzie miejsca

## Układy współrzędnych

Planer rozdziela trzy pojęcia, których nie wolno utożsamiać:

- `initial_yaw_deg` — rzeczywista, początkowa orientacja nadwozia względem `odom +X`. Launch używa jej do resetowania odometrii.
- `parking_yaw_deg` — stała, docelowa orientacja nadwozia równoległa do miejsca parkingowego, również względem `odom +X`.
- `goal_x`, `goal_y` — współrzędne punktu końcowego względem początkowego tylnego punktu odniesienia, ale w stałym układzie parkingowym. Oś `+X` wskazuje kierunek cofania wynikający z `parking_yaw_deg`, a nie z aktualnego kąta samochodu.

Zmiana początkowego kąta robota nie obraca celu. Dla tej samej pozycji startowej i tego samego `parking_yaw_deg`, punkt końcowy w `odom` pozostaje identyczny.

Transformacja celu:

`goal_world = start_world + R(parking_yaw + pi) * [goal_x, goal_y]`

Orientacja początkowa względem miejsca:

`theta_init = wrap(initial_yaw - parking_yaw)`

Planer akceptuje wyłącznie `-20 deg <= theta_init <= +20 deg`. Wartości poza tym zakresem są odrzucane — nie są obcinane do limitu.

## Metoda wyznaczania punktu korekcyjnego

Aktywny planer używa `compute_correction_point()`, która implementuje konstrukcję punktu korekcyjnego z równań (22)–(26) dodatku artykułu:

S. M. Daniali et al., *Automatic Parking Algorithm Design Using MOPSO*, IEEE Access, 2023.

Punkt jest obliczany w układzie związanym z celem, którego oś `+X` pokrywa się z końcową orientacją parkowania. Początkowa pozycja w tym układzie wynosi `(goal_x, goal_y)`, a kąt początkowy jest różnicą pomiędzy rzeczywistą orientacją robota i orientacją miejsca.

Punkt korekcyjny musi leżeć na prostej przechodzącej przez początkową pozycję i skierowanej zgodnie z rzeczywistym nadwoziem. Drobna korekta numeryczna punktu odbywa się wyłącznie wzdłuż tej prostej — nie ma bocznego przesunięcia.

## Generowanie trajektorii

Trajektoria składa się z:

1. prostego dojazdu do punktu korekcyjnego, z kątem skrętu równym zero;
2. dwóch sekwencji klotoida–łuk–klotoida o przeciwnych znakach krzywizny;
3. końcowego położenia i orientacji zgodnych ze stałym układem miejsca parkingowego.

Łącznik klotoidowy jest dopasowywany numerycznie do punktu końcowego i obu orientacji granicznych. Różnica długości łuków wyznacza wymagany obrót nadwozia. Promień nie może być mniejszy od promienia wynikającego z limitu skrętu, z uwzględnieniem `correction_radius_margin`.

Współrzędne prostej dojazdu są wyznaczone przez początkową orientację robota. Gdy punkt korekcyjny znajduje się przed robotem wzdłuż osi nadwozia, pierwszy odcinek jest jazdą do przodu, następuje zatrzymanie i dopiero potem cofanie po klotoidach. Gdy punkt jest za robotem, oba odcinki są wykonywane wstecz bez zmiany kierunku.

Profil prędkości z planera jest wykonywany przez kontroler: prędkość dodatnia na dojeździe do przodu, zero w punkcie zmiany kierunku i prędkość ujemna na końcowych klotoidach. Dla prostego dojazdu wstecz profil pozostaje ujemny.

Parametr `arcRatio` jest zachowany jako deterministyczny parametr startowy wyszukiwania numerycznego. W aktywnej metodzie dwa łuki mają niezależne długości, więc `arcRatio` nie oznacza już bezpośrednio stosunku długości łuku do klotoidy ze starszego generatora.

## Parametry

| Parametr | Znaczenie |
|---|---|
| `initial_yaw_deg` | Rzeczywista początkowa orientacja samochodu względem `odom +X`. Służy do resetowania odometrii. |
| `parking_yaw_deg` | Stała orientacja docelowa miejsca parkingowego względem `odom +X`. Nie zmienia się wraz z kątem samochodu. |
| `goal_x`, `goal_y` | Cel względem początkowej pozycji, ale w stałym układzie parkingowym. `+X` to kierunek cofania przy `parking_yaw_deg`. |
| `delta_max_deg` | Maksymalny fizyczny kąt skrętu kół. Domyślnie 14.9°. |
| `max_steering_rate_deg_s` | Maksymalna szybkość zmiany kąta skrętu serwa. |
| `correction_clothoid_speed_mps` | Prędkość końcowego odcinka klotoidowego; wpływa też na długość klotoidy w równaniu artykułu. |
| `constant_speed_mps` | Prędkość prostego dojazdu. |
| `arc_ratio_search_min/max/step` | Zakres deterministycznych punktów startowych dla numerycznego dopasowania geometrii. |
| `approach_search_max_m` | Maksymalna dopuszczalna odległość punktu korekcyjnego od startu wzdłuż osi nadwozia. |
| `correction_radius_margin` | Margines promienia względem limitu mechanicznego; 1.05 oznacza 5% zapasu. |
| `enable_motion` | Zezwolenie na wysyłanie komend napędu. Domyślnie false. |

Przy rozstawie osi 0.190 m i limicie skrętu 14.9° minimalny promień wynosi około 0.714 m. Z marginesem 1.05 planer wymaga co najmniej około 0.750 m.

## RViz i bezpieczeństwo

- Zielona linia pokazuje kompletną trajektorię.
- Pomarańczowa sfera wskazuje punkt korekcyjny; etykieta tekstowa nie jest używana.
- Zielona sfera wskazuje stały cel.
- Odrzucone trajektorie są publikowane wyłącznie wtedy, gdy żadna poprawna trasa nie została znaleziona.
- Planer sprawdza kolizje całego przejazdu, w tym prostego dojazdu i obu sekwencji klotoid.
- Kontroler zachowuje kontrolę kierunku ruchu, błędu poprzecznego, błędu orientacji, świeżości odometrii, diagnostyki napędu i limitów skrętu.

Najpierw uruchom z `enable_motion:=false` i wykonaj podgląd:

```bash
ros2 service call /clothoid_reverse_controller/preview std_srvs/srv/Trigger '{}'
```

Dopiero po sprawdzeniu całej trasy należy osobno uruchomić konfigurację z `enable_motion:=true` i wywołać:

```bash
ros2 service call /clothoid_reverse_controller/start std_srvs/srv/Trigger '{}'
```

W razie potrzeby zatrzymania:

```bash
ros2 service call /clothoid_reverse_controller/cancel std_srvs/srv/Trigger '{}'
```

## Przykład

Poniższy przykład zakłada, że miejsce parkingowe ma orientację 180°, robot stoi w tej samej pozycji początkowej, ale jego rzeczywista orientacja wynosi 160°:

```bash
ros2 launch mtrackercar clothoid_reverse.launch.py \
  obstacle_file:=example_recess.yaml \
  reset_odom_x:=0.0 \
  reset_odom_y:=0.0 \
  initial_yaw_deg:=160.0 \
  parking_yaw_deg:=180.0 \
  goal_x:=-0.65 \
  goal_y:=0.6 \
  constant_speed_mps:=0.05 \
  correction_clothoid_speed_mps:=0.05 \
  delta_max_deg:=14.9 \
  max_steering_rate_deg_s:=15.8 \
  arc_ratio_search_min:=1.0 \
  arc_ratio_search_max:=3.0 \
  arc_ratio_search_step:=0.25 \
  approach_search_max_m:=3.0 \
  correction_radius_margin:=1.05 \
  enable_motion:=false \
  rviz:=true
```

Dla orientacji początkowej 200° pozostaw `parking_yaw_deg:=180.0` i ustaw `initial_yaw_deg:=200.0`. Cel w układzie `odom` pozostanie w tym samym miejscu.

Wartości `initial_yaw_deg` i `parking_yaw_deg` opisują kąty względem `odom +X`. `initial_yaw_deg` musi odpowiadać rzeczywistemu ustawieniu nadwozia; ustawienie odometrii nie obraca fizycznie robota.
