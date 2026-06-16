classdef AnticipationEngine
    %ANTICIPATIONENGINE Antycypacja intencji, kolizje, rozstrzyganie konfliktów ruchu.
    %
    % ── Architektura modułu ────────────────────────────────────────────────────
    %
    %  inferIntention        — Bayesowskie wnioskowanie o intencji robota.
    %                          Rozszerzone o heurystykę hamowania dla PRIORITY.
    %
    %  isSafeToProceed       — Główny strażnik wjazdu; TOPOLOGY-AWARE.
    %                          Dispatch do jednej z trzech strategii:
    %                            • isSafeToProceedEqual    ('EQUAL')
    %                            • isSafeToProceedRoundabout ('ROUNDABOUT')
    %                            • isSafeToProceedPriority   ('PRIORITY')
    %
    %  resolveDeadlock       — Wybór Agenta Alpha przy zakleszczeniu 4-drożnym.
    %                          AKTYWNA tylko w trybie 'EQUAL' — na skrzyżowaniach
    %                          z jawnym pierwszeństwem agent alpha jest zbędny
    %                          i prawnie błędny.
    %
    %  updateProceedFlags    — Odpytuje resolveDeadlock i isSafeToProceed dla
    %                          wszystkich robotów w STATE_OBSERVING.
    %
    %  resolveCollisions     — Fizyczne arbiter OBB: zatrzymuje robota o niższym
    %                          priorytecie stanu. Niezależny od topologii.
    %
    % ── Zasada Nieznanego Środowiska ──────────────────────────────────────────
    %  Robot podejmuje decyzję o wjeździe na podstawie LOKALNIE odkrytej topologii
    %  (robot.has_discovered_intersection). Dopóki robot nie zbliżył się do
    %  skrzyżowania w zasięgu sensora, domyślnie stosuje reguły EQUAL.
    %  Po odkryciu — stosuje reguły właściwe dla typu skrzyżowania.

    methods (Static)

        % =================================================================
        % INFERINTENTION — Bayesowskie wnioskowanie o intencji
        % =================================================================
        function probs = inferIntention(robot, intersection, ant_params)
            %INFERINTENTION Bayesowskie wnioskowanie o intencji obserwowanego robota.
            %
            % Trzy warstwy wnioskowania (stosowane sekwencyjnie, wyniki normalizowane):
            %
            %   1. Prior bazowy (równomierny z main_simulation.m).
            %   2. Heurystyki ogólne (prędkość + pozycja boczna) — dla APPROACHING/OBSERVING.
            %   3. Heurystyka PRIORITY: gwałtowne hamowanie pojazdu z drogi głównej
            %      daleko od centrum → sygnał zamiaru skrętu (na drodze z pierwszeństwem
            %      nie trzeba hamować przy jeździe prosto).
            %   4. Jeśli robot jest już w skrzyżowaniu — intencja odczytana z ruchu.

            % ── Priors bazowe ─────────────────────────────────────────────
            P_straight = ant_params.p_base_straight;
            P_left     = ant_params.p_base_left;
            P_right    = ant_params.p_base_right;

            % Stosunek bieżącej prędkości do v_max ∈ [0, 1]
            v_ratio = robot.v / max(robot.v_max, 0.1);

            % ── Przesunięcie boczne od osi CAŁEJ jezdni ───────────────────
            % Wloty E-W: oś = Y=0; wloty N-S: oś = X=0.
            switch robot.entry_id
                case {1, 3},  lat_from_center = robot.y;
                case {2, 4},  lat_from_center = robot.x;
            end

            % Normalizacja: +1 = prawy pas, -1 = lewy pas, 0 = środkowy
            right_offset = intersection.getLaneOffset(robot.entry_id, Robot.INTENT_RIGHT);
            if abs(right_offset) > 1e-6
                lat_norm = lat_from_center / right_offset;
            else
                lat_norm = 0;
            end

            approaching = strcmp(robot.discrete_state, Robot.STATE_APPROACHING) || ...
                          strcmp(robot.discrete_state, Robot.STATE_OBSERVING);

            if approaching
                % ── Heurystyka PRĘDKOŚCI ───────────────────────────────────
                % Szybka jazda → robot prawdopodobnie jedzie prosto (nie hamuje do skrętu)
                if v_ratio > ant_params.v_ratio_high
                    P_straight = ant_params.k_straight_fast;
                    rem = (1 - ant_params.k_straight_fast) / 2;
                    P_left  = rem;
                    P_right = rem;
                end

                % ── Heurystyka POZYCJI: lewy pas ───────────────────────────
                % lat_norm < -thresh → robot jest bliżej pasa do skrętu w lewo
                if lat_norm < -ant_params.lat_lane_thresh
                    P_left  = ant_params.k_left_lat;
                    rem = (1 - ant_params.k_left_lat) / 2;
                    P_straight = rem;
                    P_right    = rem;
                end

                % ── Heurystyka POZYCJI: prawy pas ──────────────────────────
                if lat_norm > ant_params.lat_lane_thresh
                    P_right    = ant_params.k_right_lat;
                    rem = (1 - ant_params.k_right_lat) / 2;
                    P_straight = rem;
                    P_left     = rem;
                end

                % ── Wzmocnienie przy niskiej prędkości ────────────────────
                % Wolna jazda + wyraźna pozycja boczna = silny sygnał skrętu
                if v_ratio < ant_params.v_ratio_low
                    if lat_norm < -ant_params.lat_lane_thresh
                        P_left = min(0.90, P_left * 1.20);
                    elseif lat_norm > ant_params.lat_lane_thresh
                        P_right = min(0.90, P_right * 1.20);
                    end
                end

                % ── Heurystyka PRIORITY: hamowanie pojazdu z drogi głównej ──
                % Na drodze z pierwszeństwem (wloty 1 i 3) pojazd jadący
                % PROSTO NIE musi hamować do zera — może utrzymywać prędkość.
                % Jeśli obserwujemy gwałtowne hamowanie (v_ratio < v_ratio_low)
                % przy relatywnie dużej odległości od centrum, wnioskujemy
                % o zamiarze skrętu i zmniejszamy P_straight o połowę.
                %
                % Zasada Nieznanego Środowiska: heurystyka aktywna TYLKO wtedy,
                % gdy OBSERWUJĄCY robot sam już odkrył topologię skrzyżowania.
                % Przed odkryciem obserwator nie wie, że to droga z pierwszeństwem
                % i nie ma podstaw do stosowania tej logiki.
                if robot.has_discovered_intersection && ...
                        strcmp(intersection.intersection_type, 'PRIORITY') && ...
                        ismember(robot.entry_id, [1, 3])
                    dist_to_center = hypot(robot.x, robot.y);
                    far_thresh     = intersection.half_size + ...
                                     2 * intersection.lane_width;
                    if v_ratio < ant_params.v_ratio_low && dist_to_center > far_thresh
                        % Uwolnione prawdopodobieństwo redystrybuowane równo
                        % na P_left i P_right.
                        released   = P_straight * 0.50;
                        P_straight = P_straight * 0.50;
                        P_left     = P_left  + released / 2;
                        P_right    = P_right + released / 2;
                    end
                end

            else
                % Robot jest wewnątrz skrzyżowania — intencja ujawniona ruchem
                switch robot.intention
                    case Robot.INTENT_STRAIGHT
                        P_straight = ant_params.p_known_straight;
                        rem = (1 - ant_params.p_known_straight) / 2;
                        P_left  = rem; P_right = rem;
                    case Robot.INTENT_LEFT
                        P_left  = ant_params.p_known_turn;
                        rem = (1 - ant_params.p_known_turn) / 2;
                        P_straight = rem; P_right = rem;
                    case Robot.INTENT_RIGHT
                        P_right    = ant_params.p_known_turn;
                        rem = (1 - ant_params.p_known_turn) / 2;
                        P_straight = rem; P_left = rem;
                end
            end

            probs = AnticipationEngine.normalizeProbs([P_straight, P_left, P_right]);
        end

        % =================================================================
        % RESOLVEDEADLOCK — wybór Agenta Alpha
        % =================================================================
        function resolveDeadlock(robots, intersection_type)
            %RESOLVEDEADLOCK Wykrywa zakleszczenie 4-drożne i wyznacza Agenta Alpha.
            %
            % Mechanizm Agenta Alpha jest mechanizmem ARBITRAŻOWYM dla sytuacji,
            % w których cztery równorzędne pojazdy stoją naprzeciwko siebie
            % jednocześnie i żaden nie może ustąpić z prawnego punktu widzenia.
            %
            % W trybach 'ROUNDABOUT' i 'PRIORITY' skrzyżowanie posiada JAWNE
            % reguły pierwszeństwa, które zawsze rozwiązują zakleszczenie
            % bez potrzeby arbitrażu. Włączenie Agenta Alpha w tych trybach
            % byłoby błędem prawnym (np. pojazd podporządkowany dostałby
            % sztuczne pozwolenie na wjazd przed pojazdem głównym).
            %
            % Argument:
            %   intersection_type — 'EQUAL' | 'ROUNDABOUT' | 'PRIORITY'
            %                       (przekazywany przez updateProceedFlags)

            if nargin < 2 || ~strcmp(intersection_type, 'EQUAL')
                % Tryby z jawnym pierwszeństwem — Agent Alpha nie jest potrzebny
                return;
            end

            observing = AnticipationEngine.getObservingRobots(robots);
            if numel(observing) < 4 || ~AnticipationEngine.isFourWayDeadlock(observing)
                return;
            end

            % Najwcześniej przybyły robot do linii stopu dostaje priorytet.
            % Przy remisie czasowym — losowanie (symetria sytuacji).
            times = [observing.stop_line_arrival_time];
            min_t = min(times);
            cand  = observing(abs(times - min_t) < 1e-6);
            if numel(cand) == 1
                alpha = cand;
            else
                alpha = cand(randi(numel(cand)));
            end

            for k = 1:numel(robots)
                robots(k).is_alpha_agent = (robots(k).id == alpha.id);
            end
        end

        function deadlock = isFourWayDeadlock(observing_robots)
            %IFOURWAYDEADLOCK Sprawdza, czy cztery pojazdy stoją na wszystkich wlotach.
            if numel(observing_robots) < 4, deadlock = false; return; end
            entries = [observing_robots.entry_id];
            if numel(unique(entries)) < 4, deadlock = false; return; end
            for k = 1:numel(observing_robots)
                re = mod(observing_robots(k).entry_id - 2, 4) + 1;
                if ~any(entries == re), deadlock = false; return; end
            end
            deadlock = true;
        end

        % =================================================================
        % UPDATEPROCEEDFLAGS — rozdysponowanie flag can_proceed
        % =================================================================
        function updateProceedFlags(robots, intersection)
            %UPDATEPROCEEDFLAGS Wyznacza, które roboty mogą wjechać na skrzyżowanie.
            %
            % Kolejność:
            %   1. resolveDeadlock — ewentualny wybór Agenta Alpha (tylko EQUAL).
            %   2. Dla każdego robota w STATE_OBSERVING:
            %      a) Agent Alpha w aktywnym zakleszczeniu → can_proceed = true.
            %      b) isSafeToProceed (zależna od topologii) → can_proceed.

            % Przekaż typ topologii, by resolveDeadlock mógł zadecydować
            % o aktywacji Agenta Alpha.
            AnticipationEngine.resolveDeadlock(robots, intersection.intersection_type);

            for k = 1:numel(robots)
                robot = robots(k);
                robot.can_proceed = false;
                if ~strcmp(robot.discrete_state, Robot.STATE_OBSERVING), continue; end

                % Specjalny przypadek: Agent Alpha w aktywnym zakleszczeniu EQUAL
                if robot.is_alpha_agent && AnticipationEngine.isFourWayDeadlock( ...
                        AnticipationEngine.getObservingRobots(robots))
                    robot.can_proceed = true;
                    continue;
                end

                if AnticipationEngine.isSafeToProceed(robot, robots, intersection)
                    robot.can_proceed = true;
                end
            end
        end

        % =================================================================
        % ISSAFETOPROCEED — główny strażnik wjazdu (TOPOLOGY-AWARE)
        % =================================================================
        function safe = isSafeToProceed(robot, all_robots, intersection)
            %ISSAFETOPROCEED Decyduje, czy robot może wjechać na skrzyżowanie.
            %
            % Zasada Nieznanego Środowiska:
            %   Robot stosuje reguły ZGODNE Z LOKALNIE ODKRYTĄ topologią.
            %   Przed odkryciem skrzyżowania (has_discovered_intersection = false)
            %   domyślnie stosuje reguły EQUAL — zachowanie konserwatywne.
            %
            % Dyspatch per topologia:
            %   'EQUAL'      → Zasada prawej ręki + kolizja trajektorii
            %   'ROUNDABOUT' → Bezwzględne pierwszeństwo pojazdu na pierścieniu
            %   'PRIORITY'   → Droga podporządkowana zawsze ustępuje głównej

            if robot.has_discovered_intersection
                topology = intersection.intersection_type;
            else
                % Robot nie odkrył jeszcze skrzyżowania — zachowanie domyślne
                topology = 'EQUAL';
            end

            switch topology
                case 'ROUNDABOUT'
                    safe = AnticipationEngine.isSafeToProceedRoundabout( ...
                               robot, all_robots, intersection);
                case 'PRIORITY'
                    safe = AnticipationEngine.isSafeToProceedPriority( ...
                               robot, all_robots, intersection);
                otherwise  % 'EQUAL' i nieznane typy
                    safe = AnticipationEngine.isSafeToProceedEqual( ...
                               robot, all_robots, intersection);
            end
        end

        % -----------------------------------------------------------------
        % ISSAFETOPROCEEDEQUAL — reguły skrzyżowania równorzędnego
        % -----------------------------------------------------------------
        function safe = isSafeToProceedEqual(robot, all_robots, intersection)
            %ISSAFETOPROCEEDEQUAL Zasada prawej ręki + omijanie kolizji trajektorii.
            %
            % Reguły (kolejność sprawdzania ma znaczenie):
            %   1. Zasada prawej ręki:
            %      Jeśli pojazd z wlotu PRAWEGO wchodzi w strefę konfliktu
            %      lub stoi na linii stopu (z prawem do wjazdu) → czekaj.
            %   2. Konflikt trajektorii:
            %      Jeśli pojazd w ENTERING/CLEARING zajmuje tę samą strefę
            %      płyty co ego-pojazd → czekaj.
            %   3. Kolizja fizyczna (failsafe OBB) w bezpośrednim sąsiedztwie.

            right_entry = intersection.getRightEntry(robot.entry_id);

            for k = 1:numel(all_robots)
                other = all_robots(k);
                if ~other.is_active, continue; end
                if other.id == robot.id, continue; end

                % ── Zasada prawej ręki ────────────────────────────────────
                if other.entry_id == right_entry && ...
                        AnticipationEngine.isInConflictZone(other, intersection)

                    if strcmp(other.discrete_state, Robot.STATE_ENTERING)
                        safe = false; return;
                    elseif strcmp(other.discrete_state, Robot.STATE_OBSERVING) && ...
                            other.can_proceed
                        safe = false; return;
                    elseif strcmp(other.discrete_state, Robot.STATE_OBSERVING)
                        safe = false; return;
                    elseif strcmp(other.discrete_state, Robot.STATE_APPROACHING)
                        fx = other.x + (other.length/2)*cos(other.theta);
                        fy = other.y + (other.length/2)*sin(other.theta);
                        if intersection.distanceToStopLine(fx, fy, other.entry_id) < 5.0
                            safe = false; return;
                        end
                    end
                end

                % ── Konflikt trajektorii ──────────────────────────────────
                if AnticipationEngine.isInConflictZone(other, intersection)
                    if strcmp(other.discrete_state, Robot.STATE_ENTERING) || ...
                            strcmp(other.discrete_state, Robot.STATE_CLEARING)
                        if AnticipationEngine.pathsConflict(robot, other, intersection)
                            safe = false; return;
                        end
                    end
                end

                % ── Kolizja fizyczna (failsafe) ────────────────────────────
                if hypot(robot.x - other.x, robot.y - other.y) < 12
                    if AnticipationEngine.robotsCollide(robot, other, 1.0)
                        safe = false; return;
                    end
                end
            end
            safe = true;
        end

        % -----------------------------------------------------------------
        % ISSAFETOPROCEEDROUNDABOUT — reguły ronda
        % -----------------------------------------------------------------
        function safe = isSafeToProceedRoundabout(robot, all_robots, intersection)
            safe = true;
            
            % 1. Obliczamy punkt fizycznego wejścia ego-robota na okrąg
            R = intersection.half_size * 0.75;
            lw = intersection.lane_width;
            switch robot.entry_id
                case 1, y_in = -lw/2; x_in = -sqrt(R^2 - y_in^2);
                case 2, x_in = -lw/2; y_in =  sqrt(R^2 - x_in^2);
                case 3, y_in =  lw/2; x_in =  sqrt(R^2 - y_in^2);
                case 4, x_in =  lw/2; y_in = -sqrt(R^2 - x_in^2);
            end

            for k = 1:numel(all_robots)
                other = all_robots(k);
                if ~other.is_active || other.id == robot.id, continue; end

                % 2. Ustępowanie pojazdom JUŻ BĘDĄCYM NA RONDZIE (ENTERING oraz CLEARING!)
                if strcmp(other.discrete_state, Robot.STATE_ENTERING) || ...
                   strcmp(other.discrete_state, Robot.STATE_CLEARING)
                   
                    % Dystans obcego pojazdu do NASZEGO punktu wjazdu
                    dist_to_entry = hypot(other.x - x_in, other.y - y_in);
                    
                    % Iloczyn skalarny: czy wektor prędkości obcego wskazuje w stronę naszego wjazdu?
                    vec_x = x_in - other.x;
                    vec_y = y_in - other.y;
                    dot_prod = cos(other.theta)*vec_x + sin(other.theta)*vec_y;
                    
                    % Jeśli obcy jest w strefie 7.5m i ZBLIŻA SIĘ do nas (dot_prod > 0)
                    % LUB jeśli jest przed samym naszym nosem (< 3.5m) -> BEZWZGLĘDNIE Czekamy!
                    if dist_to_entry < 7.5 && (dot_prod > 0 || dist_to_entry < 3.5)
                        safe = false; return;
                    end
                end

                % 3. Zapobieganie "owczemu pędowi" (jednoczesny wjazd z linii stopu)
                if strcmp(other.discrete_state, Robot.STATE_OBSERVING)
                    time_diff = other.stop_line_arrival_time - robot.stop_line_arrival_time;
                    if time_diff < -1e-3
                        safe = false; return;
                    elseif abs(time_diff) <= 1e-3
                        % Rozładowanie remisu - wpuszczamy z lewej (Ruch CCW)
                        left_entry = mod(robot.entry_id + 2, 4) + 1; % np. dla 1(W) to 4(S)
                        if other.entry_id == left_entry
                            safe = false; return;
                        end
                        if other.id < robot.id
                            safe = false; return;
                        end
                    end
                end
                
                % 4. Failsafe OBB
                if hypot(robot.x - other.x, robot.y - other.y) < 10
                    if AnticipationEngine.robotsCollide(robot, other, 1.0)
                        safe = false; return;
                    end
                end
            end
        end

        % -----------------------------------------------------------------
        % ISSAFETOPROCEEDPRIORITY — reguły drogi z pierwszeństwem
        % -----------------------------------------------------------------
        function safe = isSafeToProceedPriority(robot, all_robots, intersection)
            is_main_road = ismember(robot.entry_id, [1, 3]);
            opposite_entry = mod(robot.entry_id + 1, 4) + 1; % Obliczenie wlotu z naprzeciwka

            for k = 1:numel(all_robots)
                other = all_robots(k);
                if ~other.is_active || other.id == robot.id, continue; end
                
                other_is_main = ismember(other.entry_id, [1, 3]);

                % ── R1: Pojazd podporządkowany vs. droga główna ───────────
                if ~is_main_road && other_is_main
                    if strcmp(other.discrete_state, Robot.STATE_ENTERING) || ...
                            strcmp(other.discrete_state, Robot.STATE_OBSERVING)
                        if AnticipationEngine.pathsConflict(robot, other, intersection)
                            safe = false; return;
                        end
                    end
                    if strcmp(other.discrete_state, Robot.STATE_CLEARING) && ...
                            AnticipationEngine.isInConflictZone(other, intersection)
                        if AnticipationEngine.pathsConflict(robot, other, intersection)
                            safe = false; return;
                        end
                    end
                    if strcmp(other.discrete_state, Robot.STATE_APPROACHING)
                        fx = other.x + (other.length/2)*cos(other.theta);
                        fy = other.y + (other.length/2)*sin(other.theta);
                        % Zwiększony dystans ostrzegawczy dla drogi z pierwszeństwem
                        if intersection.distanceToStopLine(fx, fy, other.entry_id) < 12.0
                            if AnticipationEngine.pathsConflict(robot, other, intersection)
                                safe = false; return;
                            end
                        end
                    end
                    continue; % R1 obsłużone, przechodzimy do kolejnego robota
                end

                % ── R2: Konflikty równorzędne (Główna vs Główna LUB Sub vs Sub) ───
                % Jeśli oba są na głównej LUB oba na podporządkowanej, obowiązują te same zasady:
                if (is_main_road && other_is_main) || (~is_main_road && ~other_is_main)
                    
                    % a) Zasada prawej ręki (dla wlotów prostopadłych)
                    right_entry = intersection.getRightEntry(robot.entry_id);
                    if other.entry_id == right_entry && AnticipationEngine.isInConflictZone(other, intersection)
                        if strcmp(other.discrete_state, Robot.STATE_ENTERING) || ...
                                (strcmp(other.discrete_state, Robot.STATE_OBSERVING) && other.can_proceed)
                            safe = false; return;
                        elseif strcmp(other.discrete_state, Robot.STATE_OBSERVING)
                            safe = false; return;
                        elseif strcmp(other.discrete_state, Robot.STATE_APPROACHING)
                            fx = other.x + (other.length/2)*cos(other.theta);
                            fy = other.y + (other.length/2)*sin(other.theta);
                            if intersection.distanceToStopLine(fx, fy, other.entry_id) < 5.0
                                safe = false; return;
                            end
                        end
                    end

                    % b) Zasada skrętu w lewo (przepuść jadącego prosto z naprzeciwka)
                    if strcmp(robot.intention, Robot.INTENT_LEFT) && other.entry_id == opposite_entry
                        if strcmp(other.intention, Robot.INTENT_STRAIGHT) || strcmp(other.intention, Robot.INTENT_RIGHT)
                            if strcmp(other.discrete_state, Robot.STATE_ENTERING) || ...
                               strcmp(other.discrete_state, Robot.STATE_OBSERVING)
                                safe = false; return;
                            elseif strcmp(other.discrete_state, Robot.STATE_APPROACHING)
                                fx = other.x + (other.length/2)*cos(other.theta);
                                fy = other.y + (other.length/2)*sin(other.theta);
                                if intersection.distanceToStopLine(fx, fy, other.entry_id) < 8.0
                                    safe = false; return;
                                end
                            end
                        end
                    end

                    % c) Konflikt trajektorii i ROZWIĄZYWANIE REMISÓW (Blokada owczego pędu)
                    if AnticipationEngine.pathsConflict(robot, other, intersection)
                        if strcmp(other.discrete_state, Robot.STATE_ENTERING) || ...
                           strcmp(other.discrete_state, Robot.STATE_CLEARING)
                            safe = false; return;
                        elseif strcmp(other.discrete_state, Robot.STATE_OBSERVING)
                            % OBAJ stoją na linii stopu i mają kolizyjną ścieżkę. 
                            % Ustępujemy temu, kto podjechał ułamek sekundy wcześniej.
                            time_diff = other.stop_line_arrival_time - robot.stop_line_arrival_time;
                            if time_diff < -1e-3
                                safe = false; return;
                            elseif abs(time_diff) <= 1e-3
                                % Idealny remis (z dokładnością do milisekundy) - puszczamy mniejsze ID
                                if other.id < robot.id
                                    safe = false; return;
                                end
                            end
                        end
                    end
                end

                % ── R3: Kolizja fizyczna (failsafe OBB) ────────────────────
                if hypot(robot.x - other.x, robot.y - other.y) < 12
                    if AnticipationEngine.robotsCollide(robot, other, 1.0)
                        safe = false; return;
                    end
                end
            end % for k
            safe = true;
        end

        % =================================================================
        % POMOCNICZE — strefy konfliktu i detekcja kolizji
        % =================================================================

        function inside = isInConflictZone(robot, intersection)
            %ISINCONFLICTZONE Sprawdza, czy robot jest w strefie konfliktu skrzyżowania.
            % Margines: half_size + 1.5·lane_width obejmuje zarówno płytę
            % skrzyżowania, jak i przylegający fragment pasów.
            margin = intersection.half_size + intersection.lane_width * 1.5;
            inside = abs(robot.x) <= margin && abs(robot.y) <= margin;
        end

        function conflict = pathsConflict(robot_a, robot_b, intersection)
            % PATHSCONFLICT — Precyzyjne sprawdzanie konfliktów z densyfikacją ścieżek
            wpts_a = robot_a.path_waypoints;
            wpts_b = robot_b.path_waypoints;
            
            if isempty(wpts_a) || isempty(wpts_b), conflict = false; return; end
            
            % 1. Densyfikacja ścieżki A (wstawianie punktów co 20 cm)
            pts_a = [];
            for s = 1:size(wpts_a,1)-1
                len = hypot(wpts_a(s+1,1)-wpts_a(s,1), wpts_a(s+1,2)-wpts_a(s,2));
                n_pts = max(2, round(len / 0.2)); % punkt co 20 cm
                seg_x = linspace(wpts_a(s,1), wpts_a(s+1,1), n_pts)';
                seg_y = linspace(wpts_a(s,2), wpts_a(s+1,2), n_pts)';
                pts_a = [pts_a; seg_x(1:end-1), seg_y(1:end-1)]; %#ok<AGROW>
            end
            pts_a = [pts_a; wpts_a(end, :)];
            
            % 2. Densyfikacja ścieżki B (wstawianie punktów co 20 cm)
            pts_b = [];
            for s = 1:size(wpts_b,1)-1
                len = hypot(wpts_b(s+1,1)-wpts_b(s,1), wpts_b(s+1,2)-wpts_b(s,2));
                n_pts = max(2, round(len / 0.2));
                seg_x = linspace(wpts_b(s,1), wpts_b(s+1,1), n_pts)';
                seg_y = linspace(wpts_b(s,2), wpts_b(s+1,2), n_pts)';
                pts_b = [pts_b; seg_x(1:end-1), seg_y(1:end-1)]; %#ok<AGROW>
            end
            pts_b = [pts_b; wpts_b(end, :)];
            
            % 3. Ograniczenie analizy do strefy skrzyżowania (+ mały margines bezpieczeństwa)
            margin = intersection.half_size + 1.0;
            in_a = abs(pts_a(:,1)) <= margin & abs(pts_a(:,2)) <= margin;
            in_b = abs(pts_b(:,1)) <= margin & abs(pts_b(:,2)) <= margin;
            
            pts_a = pts_a(in_a, :);
            pts_b = pts_b(in_b, :);
            
            if isempty(pts_a) || isempty(pts_b), conflict = false; return; end
            
            % 4. Obliczanie macierzy odległości ndgrid na gęstej siatce liniowej
            [X_a, X_b] = ndgrid(pts_a(:,1), pts_b(:,1));
            [Y_a, Y_b] = ndgrid(pts_a(:,2), pts_b(:,2));
            distances = hypot(X_a - X_b, Y_a - Y_b);
            min_dist = min(distances(:));
            
            % 5. Ocena kryterium bezkolizyjności:
            % Środki równoległych pasów ruchu są oddalone o 3.5m (min_dist = 3.5m).
            % Jeśli ścieżki zbliżą się na mniej niż 2.8m, oznacza to realne ryzyko
            % zajechania drogi lub skrzyżowania się torów (konflikt = true).
            conflict = min_dist < 2.8; 
        end

        function zone = getOccupiedZone(robot, intersection)
            %GETOCCUPIEDZONE Prostokąt zajętości trajektorii robota na płycie [2×2].
            % Format: [x_min, x_max; y_min, y_max]
            hs = intersection.half_size;
            lw = intersection.lane_width;
            lo = intersection.getLaneOffset(robot.entry_id, robot.intention);
            hw = lw * 0.55;
            switch robot.entry_id
                case 1
                    switch robot.intention
                        case Robot.INTENT_STRAIGHT, zone = [-hs,hs; lo-hw,lo+hw];
                        case Robot.INTENT_LEFT,     zone = [-hs,hs; lo-hw,hs+lw];
                        case Robot.INTENT_RIGHT,    zone = [-hs,hs; -hs-lw,lo+hw];
                    end
                case 2
                    switch robot.intention
                        case Robot.INTENT_STRAIGHT, zone = [lo-hw,lo+hw; -hs,hs];
                        case Robot.INTENT_LEFT,     zone = [lo-hw,hs+lw; -hs,hs];
                        case Robot.INTENT_RIGHT,    zone = [-hs-lw,lo+hw; -hs,hs];
                    end
                case 3
                    switch robot.intention
                        case Robot.INTENT_STRAIGHT, zone = [-hs,hs; lo-hw,lo+hw];
                        case Robot.INTENT_LEFT,     zone = [-hs,hs; -hs-lw,lo+hw];
                        case Robot.INTENT_RIGHT,    zone = [-hs,hs; lo-hw,hs+lw];
                    end
                case 4
                    switch robot.intention
                        case Robot.INTENT_STRAIGHT, zone = [lo-hw,lo+hw; -hs,hs];
                        case Robot.INTENT_LEFT,     zone = [-hs-lw,lo+hw; -hs,hs];
                        case Robot.INTENT_RIGHT,    zone = [lo-hw,hs+lw; -hs,hs];
                    end
            end
        end

        function overlap = zonesOverlap(za, zb)
            overlap = za(1,1)<zb(1,2) && za(1,2)>zb(1,1) && ...
                      za(2,1)<zb(2,2) && za(2,2)>zb(2,1);
        end

        function hit = robotsCollide(r1, r2, margin_factor)
            if nargin < 3, margin_factor = 1.0; end
            if r1.id == r2.id, hit = false; return; end
            c1 = r1.getCorners(); c2 = r2.getCorners();
            hit = AnticipationEngine.polygonsOverlap(c1, c2);
            if ~hit
                d = hypot(r1.x - r2.x, r1.y - r2.y);
                min_sep = (r1.length + r2.length) / 2 * 0.55 * margin_factor;
                hit = d < min_sep;
            end
        end

        function overlap = polygonsOverlap(p1, p2)
            %POLYGONSOVERLAP Test SAT (Separating Axis Theorem) dla dwóch wielokątów.
            overlap = false;
            polys = {p1, p2};
            for p = 1:2
                poly = polys{p}; n = size(poly,1);
                for i = 1:n
                    j = mod(i,n) + 1;
                    edge   = poly(j,:) - poly(i,:);
                    normal = [-edge(2), edge(1)];
                    norm_len = hypot(normal(1), normal(2));
                    if norm_len < 1e-9, continue; end
                    normal = normal / norm_len;
                    proj1 = poly * normal';
                    proj2 = polys{3-p} * normal';
                    if max(proj1) < min(proj2) || max(proj2) < min(proj1)
                        overlap = false; return;
                    end
                end
            end
            overlap = true;
        end

        % =================================================================
        % RESOLVECOLLISIONS — fizyczny arbiter OBB
        % =================================================================
        function resolveCollisions(robots, ~)
            %RESOLVECOLLISIONS Wykrywa fizyczne kolizje OBB i zamraża OBA pojazdy.
            %
            % TASK 1 — zmiana semantyki względem poprzedniej implementacji:
            %   Dawniej: zatrzymywano tylko robot o niższym priorytecie stanu,
            %            drugi kontynuował ruch (dawało to efekt "przenikania duchów").
            %   Teraz:   kolizja fizyczna = wypadek drogowy → oba pojazdy ulegają
            %            awarii i są natychmiast unieruchamiane przez ustawienie
            %            is_frozen_by_collision = true na obu uczestnikach.
            %
            % runSimulation po wywołaniu tej funkcji sprawdza flagi wszystkich
            % robotów i przy wykryciu kolizji natychmiast przerywa symulację
            % (blok Collision Abort — TASK 3).
            %
            % Niezależne od topologii — identyczne dla EQUAL/ROUNDABOUT/PRIORITY.
            n = numel(robots);
            for i = 1:n
                if ~robots(i).is_active, continue; end
                for j = i+1:n
                    if ~robots(j).is_active, continue; end
                    if AnticipationEngine.robotsCollide(robots(i), robots(j), 1.0)
                        % Fizyczna stłuczka — oba pojazdy blokują skrzyżowanie.
                        % Nie nadajemy priorytetów: przy faktycznym zderzeniu
                        % symulacja jest nieodwracalnie spalona.
                        robots(i).is_frozen_by_collision = true;
                        robots(j).is_frozen_by_collision = true;
                    end
                end
            end
        end

        function p = priority(robot)
            %PRIORITY Numeryczny priorytet stanu dla resolveCollisions.
            switch robot.discrete_state
                case Robot.STATE_CLEARING,    p = 4;
                case Robot.STATE_ENTERING,    p = 3;
                case Robot.STATE_APPROACHING, p = 2;
                case Robot.STATE_OBSERVING,   p = 1;
                otherwise,                    p = 0;
            end
        end

        function freezeRobot(robot)
            %FREEZEROBOT Zatrzymuje robota; cofa do OBSERVING jeśli był w ENTERING.
            robot.v = 0;
            if strcmp(robot.discrete_state, Robot.STATE_ENTERING)
                robot.discrete_state = Robot.STATE_OBSERVING;
                robot.can_proceed    = false;
            end
        end

        % =================================================================
        % NARZĘDZIA
        % =================================================================

        function observing = getObservingRobots(robots)
            %GETOBSERVINGROBOTS Filtruje roboty w stanie STATE_OBSERVING.
            observing = Robot.empty(0,1);
            for k = 1:numel(robots)
                if robots(k).is_active && strcmp(robots(k).discrete_state, Robot.STATE_OBSERVING)
                    observing(end+1) = robots(k); %#ok<AGROW>
                end
            end
        end

        function probs = normalizeProbs(probs)
            s = sum(probs);
            if s < 1e-9, probs = [1/3, 1/3, 1/3]; else, probs = probs/s; end
        end

        % =================================================================
        % GŁÓWNA PĘTLA SYMULACJI
        % =================================================================
        function [finished, travel_time, had_deadlock, had_collision] = runSimulation( ...
                intersection, fleet_params, sim_params, enable_viz)
            %RUNSIMULATION Główna pętla symulacji dyskretnej (6-krokowa).
            %
            % Krok 1: Obserwacja (aktualizacja estymowanych intencji sąsiadów)
            % Krok 2: Zakleszczenie + flagi can_proceed (topology-aware)
            % Krok 3: Kinematyka (discrete_state → sterowanie → integracja)
            %         + rejestracja first_entry_time przy pierwszym wjeździe
            % Krok 4: Fizyczne kolizje OBB → Collision Abort jeśli stłuczka
            % Krok 5: Sprawdzenie ukończenia trasy + zapis last_exit_time
            % Krok 6: Wizualizacja (opcjonalnie)
            %
            % TASK 3 — rozszerzone wartości zwracane:
            %   finished      — true gdy wszystkie roboty ukończyły trasę
            %   travel_time   — (last_exit_time − first_entry_time) [s];
            %                   eliminuje wpływ losowego dystansu spawnu.
            %                   NaN jeśli kolizja, timeout lub brak wjazdu.
            %   had_deadlock  — true gdy wystąpiło zakleszczenie 4-drożne
            %   had_collision — true gdy doszło do fizycznej stłuczki OBB

            robots = Robot.createFleet(intersection, fleet_params);
            dt               = sim_params.dt;
            t_max            = sim_params.t_max;
            sim_time         = 0;
            had_deadlock     = false;
            had_collision    = false;   % TASK 3: flaga fizycznej stłuczki OBB
            first_entry_time = NaN;     % TASK 3: sim_time pierwszego wjazdu na skrzyżowanie
            last_exit_time   = NaN;     % TASK 3: sim_time wyjazdu ostatniego robota
            travel_times     = zeros(1, numel(robots));
            finish_recorded  = false(1, numel(robots));

            if enable_viz
                fig = figure('Name','Symulacja Antycypacji','NumberTitle','off', ...
                    'Position',[80, 80, 950, 720]);
                ax = axes('Parent', fig);
                video_writer = [];
                if sim_params.record_video
                    video_writer = VideoWriter(sim_params.video_filename, 'MPEG-4');
                    video_writer.FrameRate = sim_params.video_fps;
                    open(video_writer);
                end
            end

            while sim_time < t_max

                % TASK 1/3 — Kasuj flagi zamrożenia z poprzedniej klatki.
                % Każda klatka zaczyna się od "czystego stanu" kolizyjnego.
                % Jeśli resolveCollisions wykryje zderzenie w tej klatce,
                % Collision Abort (poniżej) przerwie symulację zanim ta
                % linia wykona się ponownie — unfreeze jest więc zabezpieczeniem
                % dla ewentualnych trybów bez natychmiastowego przerwania.
                for k = 1:numel(robots)
                    robots(k).is_frozen_by_collision = false;
                end

                % 1. Obserwacja: każdy robot aktualizuje estymaty intencji sąsiadów
                for k = 1:numel(robots)
                    vis = robots(k).getVisibleRobots(robots, intersection);
                    robots(k).updateIntentEstimates(vis, intersection);
                end

                % 2. Zakleszczenie (tylko EQUAL) i flagi can_proceed
                if AnticipationEngine.isFourWayDeadlock( ...
                        AnticipationEngine.getObservingRobots(robots))
                    had_deadlock = true;
                end
                AnticipationEngine.updateProceedFlags(robots, intersection);

                % 3. Kinematyka: dyskretny stan → sterowanie → integracja
                %    + rejestracja momentu wjazdu pierwszego robota (TASK 3)
                for k = 1:numel(robots)
                    if ~robots(k).is_active, continue; end
                    prev_state = robots(k).discrete_state;
                    robots(k).updateDiscreteState(intersection, sim_time);

                    % TASK 3: zarejestruj czas wjazdu pierwszego robota
                    % Wykrywamy przejście OBSERVING/APPROACHING → ENTERING.
                    if isnan(first_entry_time) && ...
                       ~strcmp(prev_state, Robot.STATE_ENTERING) && ...
                       strcmp(robots(k).discrete_state, Robot.STATE_ENTERING)
                        first_entry_time = sim_time;
                    end

                    % TASK 2: computeControl otrzymuje robots do obliczeń ACC
                    [c1, c2, c3] = robots(k).computeControl(intersection, dt, robots);
                    robots(k).integrate(c1, c2, c3, dt);
                end

                % 4. Fizyczne kolizje OBB — Collision Abort przy stłuczce (TASK 1+3)
                AnticipationEngine.resolveCollisions(robots, intersection);

                % TASK 3 — Collision Abort:
                % Jeśli resolveCollisions ustawiło is_frozen_by_collision na
                % choćby jednym robocie, doszło do fizycznej stłuczki OBB.
                % Symulacja jest w stanie nieodwracalnym — przerywamy natychmiast.
                if any(arrayfun(@(r) r.is_frozen_by_collision, robots))
                    had_collision = true;
                    if enable_viz
                        fprintf(2, ...
                            '\n!!! KOLIZJA FIZYCZNA (OBB) w t = %.2f s — Przerwanie symulacji !!!\n', sim_time);
                    end
                    break;
                end

                % 5. Ukończenie trasy
                for k = 1:numel(robots)
                    if robots(k).isFinished(intersection) && ~finish_recorded(k)
                        travel_times(k)    = sim_time;
                        finish_recorded(k) = true;
                        robots(k).is_active = false;
                        robots(k).v         = 0;
                    end
                end
                if all(finish_recorded)
                    last_exit_time = sim_time;  % TASK 3: czas wyjazdu ostatniego robota
                    break;
                end

                % 6. Wizualizacja (opcjonalna)
                if enable_viz
                    cla(ax);
                    intersection.plotEnvironment(ax);
                    hold(ax, 'on');
                    for k = 1:numel(robots), robots(k).drawPath(ax); end
                    for k = 1:numel(robots), robots(k).drawFOV(ax); end
                    for k = 1:numel(robots), robots(k).drawRobot(ax); end
                    for k = 1:numel(robots)
                        r  = robots(k);
                        if ~r.is_active, continue; end
                        ly = r.y + r.length * 0.6;
                        drive_char = r.drive_type(1);   % 'U' lub 'M'
                        text(ax, r.x, ly, ...
                            sprintf('R%d[%s]|%s|%s', r.id, drive_char, ...
                                    r.getStateLabel(), r.intention), ...
                            'HorizontalAlignment','center','FontSize',7, ...
                            'FontWeight','bold','BackgroundColor',[1 1 1 0.75]);
                        text(ax, r.x, ly+1.0, r.anticipation_text, ...
                            'HorizontalAlignment','center','FontSize',6, ...
                            'Color',[0.1 0.1 0.55]);
                        if r.is_alpha_agent
                            text(ax, r.x, ly-1.0, 'ALPHA', 'Color','r', ...
                                'FontWeight','bold','HorizontalAlignment','center', ...
                                'FontSize',7);
                        end
                    end
                    n_uni = sum(arrayfun(@(r) r.is_active && strcmp(r.drive_type,'UNICYCLE'), robots));
                    n_mec = sum(arrayfun(@(r) r.is_active && strcmp(r.drive_type,'MECANUM'),  robots));
                    title(ax, sprintf('t = %.1f s  |  %dU + %dM  |  [%s]  |  Bezier/Ring arcs', ...
                        sim_time, n_uni, n_mec, intersection.intersection_type));
                    drawnow;
                    if sim_params.record_video && ~isempty(video_writer)
                        writeVideo(video_writer, getframe(fig));
                    end
                end

                sim_time = sim_time + dt;
            end

            if enable_viz && sim_params.record_video && ~isempty(video_writer)
                close(video_writer);
                fprintf('Zapisano wideo: %s\n', sim_params.video_filename);
            end

            finished = all(finish_recorded);

            % TASK 3 — Miarodajny czas przejazdu: last_exit − first_entry.
            % Eliminuje wpływ losowych odległości spawnu na statystyki.
            % Metryka odzwierciedla czas "obsługi skrzyżowania", nie dojazdu.
            % NaN jeśli: kolizja fizyczna, timeout lub żaden robot nie wjechał.
            if finished && ~had_collision && ...
               ~isnan(first_entry_time) && ~isnan(last_exit_time)
                travel_time = last_exit_time - first_entry_time;
            else
                travel_time = NaN;
            end
        end

    end % methods (Static)
end
