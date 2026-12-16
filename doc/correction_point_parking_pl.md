# Parkowanie z automatycznym punktem dojazdowym

Planer działa w dwóch etapach i zawsze preferuje prostszy manewr. Najpierw sprawdza bezpośrednie cofanie od aktualnej pozycji do celu dla całego zakresu `arcRatio`. Jeżeli znajdzie choć jedną trajektorię spełniającą ograniczenia skrętu, szybkości serwa i kolizji, wybiera najkrótszą trasę jednego manewru.

Jeżeli wszystkie bezpośrednie trajektorie zostaną odrzucone, planer wybiera stronę punktu korekcyjnego na podstawie znaku `goal_x` w układzie jazdy wstecznej:
- Dla dodatniego `goal_x` punkt znajduje się **za robotem**. Samochód cofa do niego po prostej, a następnie kontynuuje cofanie po klotoidzie — bez zmiany biegu.
- Dla ujemnego `goal_x` punkt znajduje się **przed robotem**. Samochód dojeżdża do niego prosto do przodu, zatrzymuje się, zmienia kierunek i cofa po klotoidzie do celu.
W obu przypadkach punkt leży dokładnie na początkowej osi podłużnej robota.

Odległość punktu korekcyjnego od startu jest obliczana osobno dla każdego `arcRatio` tak, aby promień końcowej klotoidy był co najmniej równy minimalnemu promieniowi wynikającemu z maksymalnego kąta skrętu. Jeżeli dany wariant koliduje z przeszkodą albo przekracza limit szybkości skrętu, planer próbuje dalszego punktu na tej samej prostej.

## Parametry

| Parametr | Znaczenie |
|---|---|
| `goal_x` | Współrzędna celu wzdłuż kierunku jazdy wstecznej, względem startu [m]. Dodatnie X oznacza kierunek przeciwny do przodu samochodu. |
| `goal_y` | Poprzeczne przesunięcie celu w układzie jazdy wstecznej [m]. Dodatnie Y oznacza lewą stronę patrząc w kierunku cofania. |
| `initial_yaw_deg` | Globalna początkowa orientacja nadwozia względem osi +X układu `odom` [stopnie]. Wartość jest używana do resetowania odometrii. Nie jest to kąt kamery RViz ani względny kąt początkowy względem pozycji końcowej. |
| `constant_speed_mps` | Moduł prędkości jazdy [m/s]. |
| `correction_clothoid_speed_mps` | Parametr zgodności ze starszymi komendami. W nowej metodzie punktu dojazdowego nie jest używany. |
| `max_steering_rate_deg_s` | Maksymalna dopuszczalna szybkość zmiany kąta skrętu [°/s]. Planer odrzuca ścieżki, które przekraczają tę wartość; kontroler ogranicza również szybkość komendy. |
| `gear_change_projection_backtrack_tolerance_m` | Dopuszczalny niewielki spadek numerycznej projekcji ścieżki zaraz po zmianie z jazdy do przodu na cofanie. Domyślnie 0.06 m; nie zmienia kontroli rzeczywistego kierunku ruchu. |
| `approach_search_max_m` | Maksymalna odległość poszukiwania punktu korekcyjnego od startu, z przodu albo z tyłu zależnie od znaku `goal_x` [m]. Domyślnie 3.0 m. |
| `approach_search_step_m` | Krok zwiększania odległości punktu korekcyjnego, gdy bliższy wariant koliduje z przeszkodą [m]. |
| `correction_radius_margin` | Margines promienia względem minimum sprzętowego. Domyślne 1.05 oznacza 5% zapasu ponad minimalny promień. |
| `arcRatio` | Stosunek długości łuku kołowego do długości klotoidy. Automatyczne przeszukiwanie domyślnie obejmuje 1.00–3.00 co 0.25, czyli 9 wartości. |
| `enable_motion` | Zezwolenie na sterowanie. Domyślnie ruch jest wyłączony. |

Współrzędne celu są podawane w układzie odniesienia jazdy wstecznej, a nie bezpośrednio w globalnym układzie `odom`. Początkowa orientacja z odometrii obraca całą trajektorię do świata. Przyjęto, że końcowa orientacja nadwozia jest równoległa do początkowej.

**Geometria wariantu z punktem korekcyjnym:** niech `s=+1` dla dodatniego `goal_x` (punkt za robotem) i `s=-1` dla ujemnego lub zerowego `goal_x` (punkt przed robotem):
`P_c = P_0 - s*d [cos(yaw_0), sin(yaw_0)]`.
Pierwszy odcinek jest zawsze prostą na osi początkowego nadwozia. Dla punktu za robotem jest to cofanie i klotoida kontynuuje cofanie bez zmiany biegu. Dla punktu przed robotem jest to jazda do przodu; w punkcie korekcyjnym kontroler wymaga zatrzymania, po czym przełącza na cofanie po klotoidzie.

Dla każdego `arcRatio` odległość `d` jest wyznaczana numerycznie z warunku
`Rmin >= (wheelbase / tan(delta_max_deg)) * correction_radius_margin`.
Przy rozstawie osi 0.190 m i limicie 14.9° minimalny promień wynosi około 0.714 m; domyślny margines 1.05 wymaga około 0.750 m. Jeśli krzywa koliduje z przeszkodą, odległość jest zwiększana o `approach_search_step_m`, aż do `approach_search_max_m` (domyślnie 3.0 m).

Oba segmenty są sprawdzane łącznie pod kątem kolizji. Ograniczenia promienia i kąta obowiązują na klotoidzie; prosty dojazd ma zerową krzywiznę. Nie należy zwiększać mechanicznych limitów skrętu, aby wymusić plan.

Przy zmianie z jazdy do przodu na cofanie ścieżka ma wspólny punkt, ale kierunek przejazdu zmienia się o 180° (geometryczny cusp). Po potwierdzonym zatrzymaniu kontroler ustawia projekcję na pierwszym segmencie klotoidy i nie przeszukuje już zakończonego odcinka dojazdowego. Drobne cofnięcie numerycznej projekcji do 0.06 m jest traktowane jako szum lokalizacji i nie cofa licznika postępu; większy błąd nadal zatrzymuje robota. Kontrola rzeczywistego kierunku ruchu, błędu poprzecznego, błędu orientacji, świeżości odometrii i diagnostyki napędu pozostaje aktywna.

## Wybór manewru

1. **Bezpośredni jeden manewr:** robot cofa po jednej podwójnej klotoidzie od swojej aktualnej pozycji do celu. Ten wariant ma zawsze pierwszeństwo, jeżeli przechodzi kontrole promienia, kąta skrętu, szybkości serwa i kolizji.
2. **Wariant z punktem korekcyjnym:** używany tylko wtedy, gdy nie istnieje wykonalna bezpośrednia trasa. Znak `goal_x` wybiera stronę punktu: dodatni oznacza punkt za robotem, ujemny — przed robotem. Dojazd jest prosty; końcowy odcinek zawsze jest cofany po klotoidzie.

Bezpośredni wariant jest sprawdzany przed wyznaczeniem punktu dojazdowego. Wariant zapasowy jest sprawdzany jako cała złożona trasa, z kontrolą kolizji i ograniczeń obu odcinków.

Punkt dojazdowy nie jest już wyznaczany z równań (22)–(26) artykułu. Zamiast tego jest ustawiany względem celu według powyższej stałej reguły. Równania (22)–(26) pozostają w module jako funkcja obliczeniowa do porównań, ale nie uczestniczą w aktywnym planowaniu.

## RViz i usługi

- Zielona linia `/clothoid_reverse_controller/reference_path` przedstawia pełną trasę.
- Pomarańczowa sfera i etykieta `Correction point` są widoczne wyłącznie w trybie zapasowym. Przy bezpośrednim parkowaniu marker punktu pośredniego nie jest publikowany.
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
  max_steering_rate_deg_s:=15.8 \
  approach_search_max_m:=2.0 \
  approach_search_step_m:=0.1 \
  correction_radius_margin:=1.05 \
  arcRatio:=1.0 enable_motion:=false rviz:=true
```

Domyślnie `enable_motion:=false`; podgląd można wtedy wygenerować bez napędzania samochodu. Do jazdy trzeba ponownie uruchomić launch z `enable_motion:=true`, sprawdzić podgląd i wywołać usługę `/start`.

Przed uruchomieniem upewnij się, że rzeczywisty kierunek nadwozia zgadza się z `initial_yaw_deg`. Wartość ustawia orientację w odometrii, ale nie obraca fizycznie samochodu.

## Geometria i ograniczenia

Punkt korekcyjny jest wyznaczany wzdłuż osi podłużnej początkowego nadwozia. Jego odległość jest dobierana z warunku minimalnego promienia skrętu i zwiększana, gdy bliższe położenie koliduje z przeszkodą. Parametr `correction_clothoid_speed_mps` pozostał w launch dla zgodności ze starszymi komendami, ale nie jest używany przez tę metodę.

Oba odcinki są generowane przez istniejący symetryczny generator podwójnej klotoidy `build_plan()`. Nie jest to jeszcze dosłowna implementacja konstrukcji kątów i długości z równań (27)–(28) artykułu. Każdy z odcinków musi spełniać ograniczenie kąta punktu końcowego ±45°, minimalnego promienia wynikającego z `delta_max_deg` oraz limitu szybkości zmiany kąta skrętu. Niespełnione warianty trafiają do diagnostyki RViz, ale nigdy do aktywnego planu. Optymalizacja MOPSO prędkości z artykułu nie jest w tej zmianie implementowana.


## Testy

```bash
colcon test --packages-select mtrackercar
colcon test-result --test-result-base build/mtrackercar --verbose
```


