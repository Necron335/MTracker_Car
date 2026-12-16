# Parkowanie z automatycznym punktem dojazdowym

Planer działa priorytetowo w dwóch trybach. Najpierw sprawdza, czy da się wykonać całe parkowanie bezpośrednio, jednym manewrem cofania od aktualnej pozycji do celu. Jeżeli istnieje choć jeden kandydat spełniający ograniczenia pojazdu i niekolidujący z przeszkodami, wybierana jest najkrótsza taka trajektoria i punkt dojazdowy nie jest używany.

Dopiero gdy wszystkie bezpośrednie warianty zostaną odrzucone, planer przechodzi do trybu awaryjnego z punktem dojazdowym stałym względem celu. Wtedy generuje klotoidę od punktu dojazdowego do celu, a następnie trasę od aktualnej pozycji do punktu dojazdowego. Oba odcinki są sprawdzane łącznie.


## Parametry

| Parametr | Znaczenie |
|---|---|
| `goal_x` | Współrzędna celu wzdłuż kierunku jazdy wstecznej, względem startu [m]. Dodatnie X oznacza kierunek przeciwny do przodu samochodu. |
| `goal_y` | Poprzeczne przesunięcie celu w układzie jazdy wstecznej [m]. Dodatnie Y oznacza lewą stronę patrząc w kierunku cofania. |
| `initial_yaw_deg` | Globalna początkowa orientacja nadwozia względem osi +X układu `odom` [stopnie]. Wartość jest używana do resetowania odometrii. Nie jest to kąt kamery RViz ani względny kąt początkowy względem pozycji końcowej. |
| `constant_speed_mps` | Moduł prędkości jazdy [m/s]. |
| `correction_clothoid_speed_mps` | Parametr zgodności ze starszymi komendami. W nowej metodzie punktu dojazdowego nie jest używany. |
| `max_steering_rate_deg_s` | Maksymalna dopuszczalna szybkość zmiany kąta skrętu [°/s]. Planer odrzuca ścieżki, które przekraczają tę wartość; kontroler ogranicza również szybkość komendy. |
| `arcRatio` | Stosunek długości łuku kołowego do długości klotoidy dla istniejącego generatora podwójnej klotoidy. |
| `enable_motion` | Zezwolenie na sterowanie. Domyślnie ruch jest wyłączony. |

Współrzędne celu są podawane w układzie odniesienia jazdy wstecznej, a nie bezpośrednio w globalnym układzie `odom`. Początkowa orientacja z odometrii obraca całą trajektorię do świata. Przyjęto, że końcowa orientacja nadwozia jest równoległa do początkowej.

**Tryb z punktem dojazdowym:** gdy bezpośrednie parkowanie jednym manewrem jest niewykonalne, punkt jest kotwiczony w układzie związanym z celem, a nie obliczany z początkowej pozycji robota. Jego przesunięcie poprzeczne wynosi `vehicle_width_m + collision_clearance_m` po stronie wskazanej znakiem `goal_y`. Dla `goal_y=0` przyjmowany jest prosty wjazd bez przesunięcia poprzecznego. Odległość wzdłużna jest dobierana numerycznie tak, aby klotoida od punktu dojazdowego do celu miała promień o 10% większy od minimalnego promienia wynikającego z `delta_max_deg`. Ten offset jest obliczany przed analizą pozycji startowej, więc pozostaje stały względem punktu końcowego dla wszystkich startów.

Po ustaleniu punktu dojazdowego planer generuje odrębną podwójną klotoidę od pozycji startowej do tego punktu. Jeżeli punkt dojazdowy leży przed pojazdem, pierwszy odcinek jest jazdą do przodu; kontroler zatrzymuje samochód w punkcie dojazdowym i dopiero potem rozpoczyna cofanie do celu.

Każdy z dwóch odcinków jest sprawdzany względem minimalnego promienia, maksymalnego kąta skrętu i maksymalnej szybkości zmiany kąta. Nie należy zwiększać mechanicznych limitów skrętu, aby wymusić plan.

## Wybór manewru

1. **Bezpośredni jeden manewr:** robot cofa po jednej podwójnej klotoidzie od swojej aktualnej pozycji do celu. Ten wariant ma zawsze pierwszeństwo, jeżeli przechodzi kontrole promienia, kąta skrętu, szybkości serwa i kolizji.
2. **Wariant z punktem dojazdowym:** używany wyłącznie wtedy, gdy żadna bezpośrednia trasa cofania nie jest wykonalna. Punkt dojazdowy jest stały względem celu. Robot jedzie do niego do przodu albo do tyłu, zależnie od położenia punktu; następnie cofa po klotoidzie do celu.
3. Jeżeli dojazd do punktu dojazdowego wymaga jazdy do przodu, sterownik zatrzymuje samochód w tym punkcie i dopiero potem zmienia kierunek na wsteczny. Jeżeli oba odcinki są pokonywane wstecz, stanowią jeden ciągły manewr bez zmiany kierunku.

Bezpośredni wariant jest sprawdzany przed wyznaczeniem punktu dojazdowego. Wariant zapasowy jest sprawdzany jako cała złożona trasa, z kontrolą kolizji i ograniczeń obu odcinków.

Punkt dojazdowy nie jest już wyznaczany z równań (22)–(26) artykułu. Zamiast tego jest ustawiany względem celu według powyższej stałej reguły. Równania (22)–(26) pozostają w module jako funkcja obliczeniowa do porównań, ale nie uczestniczą w aktywnym planowaniu.

## RViz i usługi

- Zielona linia `/clothoid_reverse_controller/reference_path` przedstawia pełną trasę.
- Pomarańczowa sfera i etykieta `Approach point` są widoczne wyłącznie w trybie zapasowym z punktem dojazdowym. Przy bezpośrednim parkowaniu marker punktu pośredniego nie jest publikowany.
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
  goal_x:=1.75 goal_y:=-0.2 \
  constant_speed_mps:=0.05 \
  correction_clothoid_speed_mps:=0.05 \
  max_steering_rate_deg_s:=45.0 \
  arcRatio:=1.0 enable_motion:=false rviz:=true
```

Domyślnie `enable_motion:=false`; podgląd można wtedy wygenerować bez napędzania samochodu. Do jazdy trzeba ponownie uruchomić launch z `enable_motion:=true`, sprawdzić podgląd i wywołać usługę `/start`.

Przed uruchomieniem upewnij się, że rzeczywisty kierunek nadwozia zgadza się z `initial_yaw_deg`. Wartość ustawia orientację w odometrii, ale nie obraca fizycznie samochodu.

## Geometria i ograniczenia

Punkt dojazdowy jest wyznaczany względem punktu końcowego, a jego odległość wzdłużna jest dobierana z warunku minimalnego promienia skrętu. Położenie początkowe robota nie wpływa na offset punktu dojazdowego względem celu. Parametr `correction_clothoid_speed_mps` pozostał w launch dla zgodności ze starszymi komendami, ale nie służy już do wyznaczania punktu dojazdowego.

Oba odcinki są generowane przez istniejący symetryczny generator podwójnej klotoidy `build_plan()`. Nie jest to jeszcze dosłowna implementacja konstrukcji kątów i długości z równań (27)–(28) artykułu. Każdy z odcinków musi spełniać ograniczenie kąta punktu końcowego ±45°, minimalnego promienia wynikającego z `delta_max_deg` oraz limitu szybkości zmiany kąta skrętu. Niespełnione warianty trafiają do diagnostyki RViz, ale nigdy do aktywnego planu. Optymalizacja MOPSO prędkości z artykułu nie jest w tej zmianie implementowana.


## Testy

```bash
colcon test --packages-select mtrackercar
colcon test-result --test-result-base build/mtrackercar --verbose
```
