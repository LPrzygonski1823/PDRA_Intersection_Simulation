# Symulacja Wieloagentowa Skrzyżowania — System Zdarzeń Dyskretnych (SZD)

Symulacja czterech autonomicznych robotów-pojazdów na skrzyżowaniu z czterema wlotami i **dwoma pasami ruchu** na każdy kierunek. Projekt implementuje **hybrydowy system sterowania** łączący ciągłą kinematykę z dyskretną maszyną stanów, antycypację intencji metodami Bayesowskimi, rozstrzyganie konfliktów ruchu zależne od topologii skrzyżowania oraz detekcję kolizji OBB z natychmiastowym przerwaniem symulacji przy stłuczce.

**Flota jest heterogeniczna** — każdy robot może być jednego z dwóch typów napędu:

| Typ | Model | Regulator | Sterowanie |
|-----|-------|-----------|------------|
| **UNICYCLE** | jednoślad / skid-steering | Stanley Controller | `[ax, ω]` |
| **MECANUM** | holonomiczny (koła szwedzkie) | P-controller holonomiczny | `[vx, vy, ω]` |

**Obsługiwane topologie skrzyżowania** (`params.intersection_type`):

| Wartość | Opis |
|---------|------|
| `'EQUAL'` | Skrzyżowanie równorzędne — zasada prawej ręki + Agent Alfa przy zakleszczeniu 4-drożnym |
| `'ROUNDABOUT'` | Rondo — pierwszeństwo pojazdów na pierścieniu, trasy po łuku okrężnym CCW |
| `'PRIORITY'` | Droga z pierwszeństwem — wloty 1 i 3 (E–W) to droga główna, wloty 2 i 4 (N–S) podporządkowane |

---

## Zastosowanie ogólne

Projekt służy do badania zachowań wieloagentowych na skrzyżowaniu drogowym w modelu **Systemu Zdarzeń Dyskretnych (SZD)** zsynchronizowanego z ciągłą kinematyką pojazdów:

1. **Sterowanie ruchem** — każdy robot przechodzi przez stany `APPROACHING → OBSERVING → ENTERING → CLEARING` i decyduje o wjeździe na podstawie lokalnych reguł pierwszeństwa (zależnych od odkrytej topologii).
2. **Antycypacja intencji** — roboty szacują manewry sąsiadów (prosto / lewo / prawo) z obserwacji prędkości i pozycji bocznej, bez kierunkowskazów.
3. **Bezpieczeństwo** — ACC przed linią stopu, reguły pierwszeństwa, detekcja konfliktów trajektorii, kolizje OBB (SAT) z **Collision Abort**.
4. **Eksperymenty statystyczne** — `run_experiments.m` uruchamia N przebiegów bez GUI i zbiera metryki do CSV.

Kluczowa koncepcja projektowa: **Zasada Nieznanego Środowiska** — robot przy starcie zna tylko trasę dojazdu do linii stopu; pełną trasę manewru odkrywa dopiero, gdy skrzyżowanie znajdzie się w zasięgu sensora.

---

## Wymagania

- **MATLAB R2020b** lub nowszy (OOP handle classes, `containers.Map`, `VideoWriter`)
- Brak zewnętrznych toolboxów — wyłącznie wbudowane funkcje MATLAB

---

## Struktura plików

```
PDRA/
├── main_simulation.m     — punkt wejścia; definicja WSZYSTKICH parametrów; wizualizacja + wideo
├── run_experiments.m     — pętla N powtórzeń; analiza statystyczna; zapis CSV
├── Robot.m               — klasa agenta (kinematyka, regulator, sensor, stany, ACC)
├── Intersection.m        — środowisko (geometria, trasy Beziera/rondo, detekcja pozycji)
├── AnticipationEngine.m  — antycypacja, pierwszeństwo, kolizje, główna pętla SZD
├── experiment_results.csv— wyniki z run_experiments (generowany)
└── README.md             — niniejszy dokument
```

---

## Jak uruchomić

### Pojedyncza symulacja (z wizualizacją i nagrywaniem wideo)

```matlab
main_simulation
```

### Eksperymenty statystyczne (N przebiegów, bez GUI)

```matlab
run_experiments
```

Wyniki zapisywane są do `experiment_results.csv` i wyświetlane jako histogram + wykres słupkowy.

---

## Architektura systemu

```
main_simulation.m / run_experiments.m
      │
      ├─── Intersection (handle)
      │         ├── getApproachPath()           ← spawn → linia stopu (przy starcie)
      │         ├── getDynamicManeuverPath()     ← pełna trasa (po odkryciu)
      │         ├── nearestPointOnActivePath()  ← śledzenie toru (Stanley)
      │         ├── distanceToStopLine()
      │         └── plotEnvironment()
      │
      ├─── Robot (handle) ×4  [createFleet()]
      │         ├── updateDiscreteState()       ← maszyna stanów + discoverManeuverPath
      │         ├── computeControl()            ← Stanley / Mecanum + ACC
      │         ├── integrate()                 ← kinematyka
      │         └── updateIntentEstimates()     ← wywołuje AnticipationEngine
      │
      └─── AnticipationEngine (static)
                ├── runSimulation()             ← główna pętla SZD
                ├── inferIntention()            ← Bayes + heurystyki
                ├── updateProceedFlags()        ← can_proceed (topology-aware)
                ├── resolveDeadlock()           ← Agent Alfa (tylko EQUAL)
                └── resolveCollisions()         ← OBB → Collision Abort
```

### Pipeline jednego kroku (`dt = 0.1 s`)

```
┌─────────────────────────────────────────────────────────────────────┐
│  KROK t                                                             │
│                                                                     │
│  0. RESET flag kolizji (is_frozen_by_collision = false)             │
│                                                                     │
│  1. PERCEPCJA (każdy robot)                                         │
│     getVisibleRobots() → isInFieldOfView()                          │
│     updateIntentEstimates() → inferIntention()                      │
│                                                                     │
│  2. PIERWSZEŃSTWO (globalnie)                                       │
│     isFourWayDeadlock() → had_deadlock                              │
│     updateProceedFlags() → resolveDeadlock() + isSafeToProceed()    │
│                                                                     │
│  3. KINEMATYKA (każdy robot)                                        │
│     updateDiscreteState() → discoverManeuverPath() jeśli w zasięgu   │
│     computeControl() → ACC + Stanley/Mecanum                        │
│     integrate() → aktualizacja x, y, θ, v                           │
│                                                                     │
│  4. KOLIZJE (globalnie)                                             │
│     resolveCollisions() → OBB overlap → freeze obu → BREAK          │
│                                                                     │
│  5. UKOŃCZENIE                                                      │
│     isFinished() → hasClearedIntersection() → is_active = false       │
│                                                                     │
│  6. WIZUALIZACJA (opcjonalna)                                       │
└─────────────────────────────────────────────────────────────────────┘
```

### Dyskretna maszyna stanów

```
    start
      │
      ▼
 APPROACHING  ──(przód robota ≤ 0.15 m od linii stop)──►  OBSERVING
      │                                                      │
      │  (odkrycie topologii gdy dist_do_centrum < sensor_range)
      │                                                      │
      │                                          (can_proceed = true)
      │                                                      ▼
      │                                                  ENTERING
      │                                                      │
      │                              (robot opuścił strefę skrzyżowania)
      │                                                      ▼
      │                                                  CLEARING
      │                                                      │
      │                              (hasClearedIntersection = true)
      └────────────────────────────────────────────────── [koniec]
```

---

## Referencja funkcji

Poniżej opisano **każdą metodę** w projekcie: przeznaczenie i sposób działania.

### `main_simulation.m` — skrypt uruchomieniowy

| Element | Opis |
|---------|------|
| Cały skrypt | Definiuje strukturę `params`, tworzy `Intersection` i `fleet_params`/`sim_params`, wywołuje `AnticipationEngine.runSimulation(..., true)` z włączoną wizualizacją. Na starcie wywołuje `rng('shuffle')` dla losowego scenariusza. Wyświetla status: OK / TIMEOUT / KOLIZJA OBB. |

### `run_experiments.m` — skrypt eksperymentalny

| Element | Opis |
|---------|------|
| Pętla `N_EXPERIMENTS` | Dla każdego przebiegu ustawia unikalne `fleet_params.rng_seed`, uruchamia symulację bez GUI (`enable_viz = false`). |
| Analiza | Klasyfikuje wyniki: sukces (`finished && ~had_collision`), kolizja, timeout. Oblicza statystyki czasów dla „czystych” sukcesów. |
| Wyjście | Zapisuje tabelę do `experiment_results.csv`; rysuje histogram czasów i wykres słupkowy Sukces/Kolizja/Timeout. |

---

### Klasa `Intersection` — środowisko

#### Konstruktor

| Metoda | Opis |
|--------|------|
| `Intersection(half_size, lane_width, stop_line_dist, approach_length, intersection_type)` | Inicjalizuje geometrię: `road_width = 2·lane_width`, typ topologii (`'EQUAL'` domyślnie). Wloty: 1=Zachód, 2=Północ, 3=Wschód, 4=Południe. |

#### Ścieżki i geometria (publiczne)

| Metoda | Opis |
|--------|------|
| `getApproachPath(entry_id, spawn_x, spawn_y)` | Zwraca `[2×2]` waypointów **spawn → linia stopu**. Dla `ROUNDABOUT` punkt docelowy leży na pierścieniu ronda (prawy pas). Dla `EQUAL`/`PRIORITY` — współrzędna linii stopu wzdłuż osi wlotu. Przekazywana robotowi przy spawnie (Nieznane Środowisko). |
| `getDynamicManeuverPath(entry_id, intention, spawn_x, spawn_y, intersection_type)` | Generuje **pełną trasę** spawn → manewr → wyjazd. Dla `ROUNDABOUT` wywołuje `buildRoundaboutPath` (łuk CCW, R = 0.75·half_size). Dla `EQUAL`/`PRIORITY` — `buildEqualPath` (prosto lub łuk Beziera). Wywoływana przez `Robot.discoverManeuverPath`. |
| `getLaneOffset(entry_id, intention)` | Zwraca przesunięcie osi **prawego pasa** względem osi drogi [m]. Używana przy spawnie, antycypacji i strefach konfliktu. |
| `getStopLineInfo(entry_id)` | Zwraca współrzędną linii stopu i kąt podejścia `approach_theta` dla danego wlotu. |
| `getRightEntry(entry_id)` | Implementuje zasadę prawej ręki: `mod(entry_id − 2, 4) + 1`. |
| `getSpawnPose(entry_id, intention, dist_from_stop)` | Oblicza pozycję i orientację startową robota w odległości `dist_from_stop` przed linią stopu, na właściwym pasie. |
| `isInsideIntersection(x, y)` | Sprawdza, czy punkt leży w kwadracie `±half_size`. |
| `isOnRoad(x, y)` | Sprawdza, czy punkt leży na jezdni (ramiona E–W, N–S lub płyta skrzyżowania). |
| `hasClearedIntersection(x, y, entry_id, intention)` | Kryterium ukończenia trasy. Dla `ROUNDABOUT`: odległość radialna od centrum > margines. Dla `EQUAL`/`PRIORITY`: pozycja poza strefą wyjazdu zależna od wlotu i intencji. |
| `distanceToStopLine(x, y, entry_id)` | Odległość punktu (np. przedniego zderzaka) do linii stopu; dodatnia = przed linią, ujemna = za linią. |

#### Śledzenie ścieżki (publiczne)

| Metoda | Opis |
|--------|------|
| `nearestPointOnActivePath(robot)` | Szuka najbliższego punktu na trasie robota, przeszukując segmenty od `path_index−1` do końca (nie cofa się po miniętych odcinkach). Zwraca `(px, py, dist, seg_theta)` — używane przez regulator Stanley'a. |
| `nearestPointOnPathWithDist(robot)` | Jak wyżej, ale przeszukuje **całą** trasę od początku. |
| `pointToSegment(px, py, x1, y1, x2, y2)` | Projekcja punktu na odcinek; zwraca najbliższy punkt i dystans (clamp parametru `t ∈ [0,1]`). |
| `constrainToPath(~, ~)` | **Wyłączone** — śledzenie realizuje regulator, nie twarde ograniczenie geometryczne. |

#### Wizualizacja (publiczne)

| Metoda | Opis |
|--------|------|
| `plotEnvironment(ax)` | Rysuje tło, jezdnie (2 pasy), linie stopu, kontur skrzyżowania. Dla `ROUNDABOUT` — wyspa centralna i pierścień (`drawRoundaboutFeatures`). Dla `PRIORITY` — pogrubione linie stopu na drodze podporządkowanej (N–S). |

#### Metody prywatne

| Metoda | Opis |
|--------|------|
| `drawRoundaboutFeatures(ax)` | Rysuje wyspę centralną (zieloną), pierścień jezdni, linię środkową i strzałki kierunku CCW. |
| `buildRoundaboutPath(entry_id, intention, spawn_x, spawn_y)` | Buduje trasę ronda: wjazd na pierścień → łuk CCW (30 punktów) → zjazd na docelowy wlot (STRAIGHT = następny wlot, RIGHT = ten sam, LEFT = naprzeciwko). |
| `buildEqualPath(entry_id, intention, spawn_x, spawn_y)` | Buduje trasę klasyczną: odcinki proste + łuk Beziera (`bezierArc`, 15 punktów) dla skrętów lewo/prawo. |

#### Metody statyczne

| Metoda | Opis |
|--------|------|
| `bezierArc(P0, P3, d0, d3, N)` | Generuje `N` punktów sześciennej krzywej Beziera stopnia 3 z warunkami tangent G1. Ramiona kontrolne: `α = ‖P3−P0‖/3`. Wynik C¹-ciągły — nadaje się do śledzenia bez zatrzymywania. |

---

### Klasa `Robot` — agent autonomiczny

#### Konstruktor i stałe

| Element | Opis |
|---------|------|
| Stałe stanów | `STATE_APPROACHING`, `STATE_OBSERVING`, `STATE_ENTERING`, `STATE_CLEARING` |
| Stałe intencji | `INTENT_STRAIGHT`, `INTENT_LEFT`, `INTENT_RIGHT` |
| Stałe napędu | `DRIVE_UNICYCLE`, `DRIVE_MECANUM` |
| `Robot(id, entry_id, intention, x, y, theta, params, path_waypoints)` | Tworzy robota ze stanem `[x,y,θ,v=0]`, parametrami dynamiki/sensora/regulatora i początkową trasą (zwykle 2 punkty: spawn → stop). |

#### Percepcja i antycypacja

| Metoda | Opis |
|--------|------|
| `getVisibleRobots(all_robots, ~)` | Iteruje po flocie; zwraca roboty widoczne w FOV (`isInFieldOfView`). Pomija nieaktywnych. |
| `isInFieldOfView(other)` | Stożek sensora: `dist ≤ sensor_range` oraz `\|bearing − θ\| ≤ sensor_fov/2`. Minimalna odległość 0.01 m (unikanie auto-detekcji). |
| `updateIntentEstimates(visible_robots, intersection)` | Dla każdego widocznego sąsiada wywołuje `AnticipationEngine.inferIntention`, zapisuje rozkład w `intent_estimates` (Map) i buduje tekst `anticipation_text` do wizualizacji. |

#### Maszyna stanów i sterowanie

| Metoda | Opis |
|--------|------|
| `updateDiscreteState(intersection, sim_time)` | Przejścia stanów: APPROACHING→OBSERVING (przód ≤ 0.15 m od stop, rejestracja `stop_line_arrival_time`), OBSERVING→ENTERING (`can_proceed`), ENTERING→CLEARING (poza skrzyżowaniem). W APPROACHING wywołuje `discoverManeuverPath` gdy `hypot(x,y) < sensor_range`. |
| `computeControl(intersection, dt, all_robots)` | Główny regulator. **ACC** aktywne w APPROACHING (oraz ENTERING na rondzie) — `computeACCSpeed` ogranicza prędkość do 0 przed pojazdem z tego samego wlotu (lub na pierścieniu). UNICYCLE: Stanley (`nearestPointOnActivePath` → e_cte, e_ψ → δ → ω, ax). MECANUM: wektor prędkości ku waypointowi + opcjonalna rotacja `k_mecanum·e_heading`. |
| `integrate(cmd1, cmd2, cmd3, dt)` | Jedyna aktualizacja kinematyczna. UNICYCLE: `v, θ, x, y` z ax i ω. MECANUM: `x, y` z vx, vy (saturacja do v_max), `θ` z ω. Blokada gdy `is_frozen_by_collision` lub `~is_active`. |
| `getPathTarget()` | Zwraca bieżący waypoint; automatycznie zwiększa `path_index` gdy robot jest w promieniu `WAYPOINT_TOL` (1.2 m). |

#### Geometria i status

| Metoda | Opis |
|--------|------|
| `getCorners()` | 4 wierzchołki OBB obróconego o `θ` — używane w detekcji kolizji. |
| `isFinished(intersection)` | `true` gdy stan CLEARING i `hasClearedIntersection`. |
| `getLateralOffset(intersection)` | Odchylenie boczne od osi pasa (Y dla E–W, X dla N–S). |
| `getStateLabel()` | Etykieta do GUI: APPROACH / WAITING / ENTERING / CLEARING. |
| `saveState()` / `restoreState(obj, snap)` | Zapis/przywrócenie `(x, y, v, θ)` — narzędzie pomocnicze. |

#### Wizualizacja

| Metoda | Opis |
|--------|------|
| `drawRobot(ax)` | Patch OBB; MECANUM — pomarańczowa krawędź kreska-kropka + litera „M”. |
| `drawFOV(ax)` | Półprzezroczysty stożek pola widzenia. |
| `drawPath(ax)` | Linia przerywana trasy `path_waypoints`. |

#### Metody prywatne

| Metoda | Opis |
|--------|------|
| `computeACCSpeed(all_robots, intersection)` | Adaptive Cruise Control. Na EQUAL/PRIORITY: hamuje przed pojazdem z **tego samego wlotu** w stożku ±45° i zasięgu `2·length`. Na ROUNDABOUT: uwzględnia pojazdy na pierścieniu (ENTERING/CLEARING) z innych wlotów. Zwraca `0` (twarde hamowanie) lub `Inf` (brak ograniczenia). |
| `discoverManeuverPath(intersection)` | Wywołuje `getDynamicManeuverPath`, dokleja segment `full_path(3:end,:)` do istniejącej trasy (bez duplikacji spawn i stop_line). Ustawia `has_discovered_intersection = true`. |
| `getTargetSpeed(intersection)` | Prędkość skalarna zależna od stanu: hamowanie przed stop (APPROACHING), 0 (OBSERVING), 75%/50% v_max (ENTERING/CLEARING — prosto/skręt). |

#### Metody statyczne

| Metoda | Opis |
|--------|------|
| `saturate(val, limit)` | Ogranicza wartość do `[-limit, limit]`. |
| `createFleet(intersection, fleet_params)` | Tworzy 4 roboty: losowe wloty (`randperm(4)`), intencje, dystans spawnu, v_max, typ napędu (`mecanum_ratio`), kolory. Każdy dostaje tylko `getApproachPath`. Opcjonalne `rng_seed` dla powtarzalności. |

---

### Klasa `AnticipationEngine` — logika globalna (wszystkie metody statyczne)

#### Wnioskowanie o intencji

| Metoda | Opis |
|--------|------|
| `inferIntention(robot, intersection, ant_params)` | Bayesowskie szacowanie `[P_straight, P_left, P_right]`. Warstwy: (1) prior, (2) heurystyka prędkości (`v_ratio`), (3) heurystyka pozycji bocznej (`lat_norm`), (4) wzmocnienie przy niskiej prędkości, (5) heurystyka PRIORITY — hamowanie na drodze głównej → spadek P_straight, (6) w ENTERING/CLEARING — pewna intencja z ruchu. Normalizacja przez `normalizeProbs`. |
| `normalizeProbs(probs)` | Dzieli wektor przez sumę; fallback `[1/3, 1/3, 1/3]` przy sumie ≈ 0. |

#### Pierwszeństwo i zakleszczenia

| Metoda | Opis |
|--------|------|
| `updateProceedFlags(robots, intersection)` | Dla robotów w OBSERVING: najpierw `resolveDeadlock`, potem Agent Alfa (jeśli aktywny deadlock EQUAL) lub `isSafeToProceed`. Ustawia `can_proceed`. |
| `isSafeToProceed(robot, all_robots, intersection)` | **Dyspozytor topologii**. Przed odkryciem skrzyżowania stosuje reguły EQUAL (konserwatywnie). Po odkryciu: ROUNDABOUT → `isSafeToProceedRoundabout`, PRIORITY → `isSafeToProceedPriority`, EQUAL → `isSafeToProceedEqual`. |
| `isSafeToProceedEqual(robot, all_robots, intersection)` | Zasada prawej ręki + konflikt trajektorii (`pathsConflict`) + failsafe OBB (< 12 m). |
| `isSafeToProceedRoundabout(robot, all_robots, intersection)` | Ustępowanie pojazdom na pierścieniu (ENTERING/CLEARING) w strefie 7.5 m od punktu wjazdu; rozładowanie remisów na linii stopu (wcześniejszy przyjazd / wlot z lewej CCW / mniejsze ID). |
| `isSafeToProceedPriority(robot, all_robots, intersection)` | R1: droga podporządkowana (2,4) ustępuje głównej (1,3). R2: prawo ręki i skręt w lewo (przepuść prosto z naprzeciwka) w obrębie tej samej kategorii drogi. R3: failsafe OBB. |
| `resolveDeadlock(robots, intersection_type)` | **Tylko dla `'EQUAL'`**. Przy 4-drożnym deadlocku wybiera Agenta Alfa — najwcześniejszy `stop_line_arrival_time` (remis → losowanie). Ustawia `is_alpha_agent`. |
| `isFourWayDeadlock(observing_robots)` | `true` gdy 4 unikalne wloty i każdy ma sąsiada po prawej wśród obserwujących. |
| `getObservingRobots(robots)` | Filtr robotów w stanie OBSERVING. |

#### Konflikty trajektorii i kolizje

| Metoda | Opis |
|--------|------|
| `isInConflictZone(robot, intersection)` | Prostokąt `±(half_size + 1.5·lane_width)` — strefa, w której obowiązują reguły pierwszeństwa. |
| `pathsConflict(robot_a, robot_b, intersection)` | Densyfikuje obie trasy (punkt co 20 cm), ogranicza do strefy skrzyżowania, oblicza minimalną odległość między punktami. Konflikt gdy `min_dist < 2.8 m`. |
| `getOccupiedZone(robot, intersection)` | Prostokąt `[x_min,x_max; y_min,y_max]` zajętości trajektorii na płycie (używany w starszej logice; `pathsConflict` jest precyzyjniejszy). |
| `zonesOverlap(za, zb)` | Test nakładania prostokątów 2D. |
| `robotsCollide(r1, r2, margin_factor)` | Dwustopniowo: SAT na OBB (`polygonsOverlap`), potem heurystyka odległości środków `< (l1+l2)/2 · 0.55 · margin_factor`. |
| `polygonsOverlap(p1, p2)` | Separating Axis Theorem — test 8 osi (4 krawędzie × 2 wielokąty). |
| `resolveCollisions(robots, ~)` | Para po parze: przy kolizji OBB ustawia `is_frozen_by_collision = true` na **obu** robotach. `runSimulation` przerywa pętlę (Collision Abort). |
| `priority(robot)` | Numeryczny priorytet stanu (CLEARING=4 … OBSERVING=1) — zachowany dla kompatybilności; `resolveCollisions` nie używa hierarchii. |
| `freezeRobot(robot)` | Zatrzymuje robota; cofa ENTERING→OBSERVING — zachowane, nieużywane w bieżącym `resolveCollisions`. |

#### Główna pętla

| Metoda | Opis |
|--------|------|
| `runSimulation(intersection, fleet_params, sim_params, enable_viz)` | Inicjalizuje flotę, pętla `while sim_time < t_max`: percepcja → pierwszeństwo → kinematyka → kolizje → ukończenie → wizualizacja. Zwraca: `finished` (wszyscy ukończyli), `travel_time` (`last_exit − first_entry`, NaN przy kolizji/timeout), `had_deadlock`, `had_collision`. Opcjonalnie nagrywa MP4 przez `VideoWriter`. |

---

## Parametry modyfikowalne

Wszystkie parametry edytuje się w `main_simulation.m` (wizualizacja) lub `run_experiments.m` (batch). Nie trzeba modyfikować klas.

### Topologia i geometria

| Parametr | Domyślnie (`main_simulation`) | Opis |
|----------|--------------------------------|------|
| `params.intersection_type` | `'ROUNDABOUT'` | `'EQUAL'` \| `'ROUNDABOUT'` \| `'PRIORITY'` |
| `params.half_size` | `15.0 m` | Połowa boku kwadratu skrzyżowania / promień zewnętrzny ronda |
| `params.lane_width` | `3.5 m` | Szerokość jednego pasa; `road_width = 2 × lane_width` |
| `params.stop_line_dist` | `1.5 m` | Odległość linii stopu od krawędzi skrzyżowania |
| `params.approach_length` | `22.0 m` | Długość ramienia drogi od linii stopu do granicy mapy |

### Dynamika robotów

| Parametr | Domyślnie | Opis |
|----------|-----------|------|
| `params.v_max_min` / `v_max_max` | `5.0 / 5.0 m/s` | Zakres losowania v_max każdego robota |
| `params.a_max` | `2.5 m/s²` | Maksymalne przyspieszenie/hamowanie (UNICYCLE) |
| `params.omega_max` | `1.5 rad/s` | Maksymalna prędkość kątowa |
| `params.length` | `3.2 m` | Długość pojazdu (OBB) |
| `params.width` | `1.7 m` | Szerokość pojazdu (OBB) |

### Sensor

| Parametr | Domyślnie | Opis |
|----------|-----------|------|
| `params.sensor_range` | `20.0 m` | Zasięg sensora; także próg odkrycia topologii skrzyżowania |
| `params.sensor_fov` | `90°` (`deg2rad(90)`) | Całkowity kąt pola widzenia |

### Rozmieszczenie startowe

| Parametr | Domyślnie | Opis |
|----------|-----------|------|
| `params.spawn_min_dist` | `8.0 m` | Minimalna odległość spawnu od linii stopu |
| `params.spawn_max_dist` | `25.0 m` | Maksymalna odległość spawnu |
| `params.rng_seed` | `[]` | Ziarno RNG (`[]` = losowe; liczba = powtarzalny scenariusz) |

### Regulatory śledzenia

| Parametr | Domyślnie | Opis |
|----------|-----------|------|
| `params.k_stanley` | `1.5` | Wzmocnienie Stanley'a (UNICYCLE). Zakres zalecany: `0.5–3.0` |
| `params.k_mecanum` | `1.5` | Wzmocnienie wyrównania kursu (MECANUM) [1/s]. Zakres: `0.5–3.0` |

### Flota heterogeniczna

| Parametr | Domyślnie | Opis |
|----------|-----------|------|
| `params.mecanum_ratio` | `0.50` | Udział MECANUM (0.0 = sam UNICYCLE, 1.0 = sam MECANUM) |

### Antycypacja Bayesowska (`params.ant_params`)

| Parametr | Domyślnie | Opis |
|----------|-----------|------|
| `p_base_straight` / `p_base_left` / `p_base_right` | `0.33 / 0.33 / 0.34` | Prior (suma = 1.0) |
| `v_ratio_high` | `0.65` | Próg prędkości → wzrost P_straight |
| `v_ratio_low` | `0.45` | Próg wolnej jazdy → wzmocnienie sygnału pozycji |
| `lat_lane_thresh` | `0.35` | Próg `\|lat_norm\|` do detekcji zmiany pasa |
| `k_straight_fast` | `0.70` | P_straight przy szybkiej jeździe |
| `k_left_lat` | `0.65` | P_left przy pozycji w lewym pasie |
| `k_right_lat` | `0.60` | P_right przy pozycji w prawym pasie |
| `p_known_straight` / `p_known_turn` | `0.85` | Pewność intencji wewnątrz skrzyżowania |

### Symulacja i wideo

| Parametr | Domyślnie | Opis |
|----------|-----------|------|
| `params.dt` | `0.1 s` | Krok całkowania Eulera |
| `params.t_max` | `120.0 s` | Limit czasu symulacji |
| `params.record_video` | `true` | Nagrywanie pliku `.mp4` |
| `params.video_filename` | `'intersection_simulation.mp4'` | Nazwa pliku wideo |
| `params.video_fps` | `10` | Klatki na sekundę nagrania |

### Parametry tylko w `run_experiments.m`

| Parametr | Domyślnie | Opis |
|----------|-----------|------|
| `N_EXPERIMENTS` | `50` | Liczba niezależnych przebiegów |
| `output_csv` | `'experiment_results.csv'` | Plik wynikowy |

> **Uwaga:** `run_experiments.m` ma własne wartości geometrycznych i dynamicznych parametrów (np. `half_size = 7.0`, `intersection_type = 'PRIORITY'`). Aby zsynchronizować z `main_simulation.m`, skopiuj sekcję `params` między plikami.

---

## Scenariusze badawcze

### Zmiana topologii skrzyżowania

```matlab
params.intersection_type = 'EQUAL';      % prawo ręki + Agent Alfa
params.intersection_type = 'ROUNDABOUT'; % rondo CCW
params.intersection_type = 'PRIORITY';   % droga główna E-W
```

### Flota jednorodna

```matlab
params.mecanum_ratio = 1.0;   % tylko MECANUM
params.mecanum_ratio = 0.0;   % tylko UNICYCLE
```

### Reprodukowalność scenariusza

```matlab
rng(42);                  % zamiast rng('shuffle') w main_simulation
params.rng_seed = 42;
```

### Gęsty ruch (więcej konfliktów)

```matlab
params.spawn_min_dist = 2.0;
params.spawn_max_dist = 5.0;
params.v_max_min = 5.0;
params.v_max_max = 7.0;
```

### Słabsza antycypacja

```matlab
params.ant_params.lat_lane_thresh = 0.80;
params.ant_params.k_left_lat      = 0.45;
params.ant_params.k_right_lat     = 0.45;
```

### Szybki przebieg bez GUI i wideo

```matlab
params.record_video = false;
AnticipationEngine.runSimulation(intersection, fleet_params, sim_params, false);
```

---

## Wyniki z `run_experiments.m`

Plik `experiment_results.csv` zawiera kolumny:

| Kolumna | Znaczenie |
|---------|-----------|
| `run_id` | Numer przebiegu |
| `finished` | Wszyscy 4 roboty ukończyli trasę |
| `travel_time_s` | `last_exit − first_entry` [s]; NaN przy kolizji/timeout |
| `had_deadlock` | Wystąpiło zakleszczenie 4-drożne (informacyjnie) |
| `had_collision` | Fizyczna stłuczka OBB — symulacja przerwana |

**Sukces do histogramu:** `finished == true AND had_collision == false`.

Metryki w konsoli: liczba sukcesów, kolizji, timeoutów; średnia/mediana/std/min/max czasu obsługi skrzyżowania.

---

## Ograniczenia i możliwe rozszerzenia

| Ograniczenie | Możliwe rozszerzenie |
|---|---|
| Stała flota 4 robotów | Parametryzacja liczby pojazdów; kolejki na wlotach |
| Sensor idealny (brak szumu) | Szum Gaussa na pozycji/prędkości obserwowanego |
| Całkowanie Eulera | Runge-Kutta 4 przy dużym `dt` |
| Antycypacja bez historii czasowej | Filtr Kalmana / filtr cząsteczkowy |
| Brak semaforów | Logika świateł sterująca `can_proceed` |
| Mecanum: uproszczony model | Macierz Jacobiego kół + ograniczenia per-koło |
| PRIORITY: droga główna na stałe E–W | Konfigurowalny kierunek drogi z pierwszeństwem |

---

## Odniesienia

- **Stanley Controller**: Thrun et al., *Stanley: The Robot that Won the DARPA Grand Challenge*, JFR, 2006
- **Separating Axis Theorem**: Ericson, *Real-Time Collision Detection*, 2005
- **Krzywe Beziera**: Farin, *Curves and Surfaces for CAGD*, 5th ed., 2002
- **Model unicycle**: LaValle, *Planning Algorithms*, rozdz. 13, 2006
- **DES / systemy hybrydowe**: Cassandras & Lafortune, *Introduction to Discrete Event Systems*, 2008
- **Napęd holonomiczny**: Siegwart et al., *Introduction to Autonomous Mobile Robots*, rozdz. 2.4, 2011
