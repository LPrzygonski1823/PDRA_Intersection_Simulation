classdef Robot < handle
    %ROBOT Agent autonomiczny poruszający się po wyznaczonych pasach.
    %
    % Obsługuje dwa modele napędu (właściwość drive_type):
    %
    %   'UNICYCLE' — model jednośladu (skid-steering / differentially driven)
    %     Równania stanu:  dx/dt = v·cos(θ),  dy/dt = v·sin(θ),  dθ/dt = ω
    %     Sterowanie:      [ax_cmd, ω_cmd]
    %     Regulator boczny: Stanley Controller
    %       δ = e_ψ + atan2(k·e_cte, v_eff)
    %
    %   'MECANUM' — napęd holonomiczny (koła szwedzkie / omni-wheel)
    %     Robot może poruszać się w dowolnym kierunku bez wcześniejszego
    %     obrotu — prędkości (vx, vy) w układzie GLOBALNYM są niezależne od θ.
    %     Równania stanu:  dx/dt = vx,  dy/dt = vy,  dθ/dt = ω (wyrównanie kursu)
    %     Sterowanie:      [vx_cmd, vy_cmd, ω_cmd]
    %     Regulator:       P-controller holonomiczny (waypoint-following)
    %       vx = v_desired · (tx − x) / ‖(tx−x, ty−y)‖
    %       vy = v_desired · (ty − y) / ‖(tx−x, ty−y)‖
    %       ω  = k_mecanum · e_heading  (wolna rotacja wyrównująca przód)
    %
    % Zasada Nieznanego Środowiska:
    %   Robot przy spawnie otrzymuje wyłącznie ścieżkę podejścia [spawn→stop_line].
    %   Pełna trasa manewru doklejana jest w updateDiscreteState gdy
    %   odległość robota od centrum skrzyżowania < sensor_range.

    properties (Constant)
        STATE_APPROACHING = 'APPROACHING';
        STATE_OBSERVING   = 'OBSERVING';
        STATE_ENTERING    = 'ENTERING';
        STATE_CLEARING    = 'CLEARING';

        INTENT_STRAIGHT = 'STRAIGHT';
        INTENT_LEFT     = 'LEFT';
        INTENT_RIGHT    = 'RIGHT';

        DRIVE_UNICYCLE = 'UNICYCLE';
        DRIVE_MECANUM  = 'MECANUM';

        INTENT_LABELS = {'STRAIGHT', 'LEFT', 'RIGHT'};
        WAYPOINT_TOL  = 1.2;   % Promień przyjęcia waypointu [m]
    end

    properties
        id, entry_id, intention
        x, y, v, theta

        v_max, a_max, omega_max, length, width
        sensor_range, sensor_fov

        drive_type      % 'UNICYCLE' lub 'MECANUM'
        k_stanley       % Wzmocnienie regulatora Stanley'a  (tylko UNICYCLE)
        k_mecanum       % Wzmocnienie wyrównania kursu       (tylko MECANUM)
        ant_params      % Parametry antycypacji Bayesowskiej

        discrete_state
        intent_estimates
        anticipation_text

        stop_line_arrival_time
        is_alpha_agent
        can_proceed

        path_waypoints          % [Nx2] trasa z łukami Beziera
        path_index              % Indeks bieżącego waypointu

        % Zasada Nieznanego Środowiska:
        % false = robot ma tylko ścieżkę podejścia [spawn→stop_line]
        % true  = pełna trasa manewru już doklejona
        has_discovered_intersection

        color

        % TASK 1 — Twarda blokada sprzętowa po kolizji fizycznej OBB.
        % Ustawiana przez AnticipationEngine.resolveCollisions gdy doszło
        % do faktycznego przenikania brył obu robotów. Kasowana na początku
        % każdej klatki symulacji przez runSimulation.
        % Blokuje integrate() — robot nie wykonuje żadnego ruchu w tej klatce.
        is_frozen_by_collision
        is_active
    end

    % =========================================================================
    methods
    % =========================================================================

        function obj = Robot(id, entry_id, intention, x, y, theta, params, path_waypoints)
            obj.id        = id;
            obj.entry_id  = entry_id;
            obj.intention = intention;
            obj.x = x; obj.y = y; obj.v = 0; obj.theta = theta;

            obj.v_max        = params.v_max;
            obj.a_max        = params.a_max;
            obj.omega_max    = params.omega_max;
            obj.length       = params.length;
            obj.width        = params.width;
            obj.sensor_range = params.sensor_range;
            obj.sensor_fov   = params.sensor_fov;
            obj.color        = params.color;
            obj.drive_type   = params.drive_type;
            obj.k_stanley    = params.k_stanley;
            obj.k_mecanum    = params.k_mecanum;
            obj.ant_params   = params.ant_params;

            obj.path_waypoints = path_waypoints;
            obj.path_index     = 2;

            obj.discrete_state           = Robot.STATE_APPROACHING;
            obj.intent_estimates         = containers.Map('KeyType','int32','ValueType','any');
            obj.anticipation_text        = '';
            obj.stop_line_arrival_time   = inf;
            obj.is_alpha_agent           = false;
            obj.can_proceed              = false;
            obj.has_discovered_intersection = false;
            obj.is_frozen_by_collision      = false;
            obj.is_active                   = true;
        end

        % -----------------------------------------------------------------
        function visible = getVisibleRobots(obj, all_robots, ~)
            visible = Robot.empty(0,1);
            if ~obj.is_active, return; end
            for k = 1:numel(all_robots)
                other = all_robots(k);
                if ~other.is_active, continue; end
                if other.id ~= obj.id && obj.isInFieldOfView(other)
                    visible(end+1) = other; %#ok<AGROW>
                end
            end
        end

        function in_fov = isInFieldOfView(obj, other)
            dx = other.x - obj.x; dy = other.y - obj.y;
            dist = hypot(dx, dy);
            if dist > obj.sensor_range || dist < 0.01, in_fov = false; return; end
            bearing = atan2(dy, dx);
            ad = atan2(sin(bearing - obj.theta), cos(bearing - obj.theta));
            in_fov = abs(ad) <= obj.sensor_fov / 2;
        end

        % -----------------------------------------------------------------
        function updateIntentEstimates(obj, visible_robots, intersection)
            obj.anticipation_text = '';
            obj.intent_estimates  = containers.Map('KeyType','int32','ValueType','any');
            parts = {};
            for k = 1:numel(visible_robots)
                other = visible_robots(k);
                probs = AnticipationEngine.inferIntention(other, intersection, obj.ant_params);
                obj.intent_estimates(other.id) = probs;
                [~, mi] = max(probs);
                parts{end+1} = sprintf('R%d->%s', other.id, Robot.INTENT_LABELS{mi}); %#ok<AGROW>
            end
            if isempty(parts)
                obj.anticipation_text = 'Guessing: none';
            else
                obj.anticipation_text = ['Guessing: ', strjoin(parts, ', ')];
            end
        end

        % -----------------------------------------------------------------
        function updateDiscreteState(obj, intersection, sim_time)
            if ~obj.is_active, return; end
            front_x = obj.x + (obj.length/2) * cos(obj.theta);
            front_y = obj.y + (obj.length/2) * sin(obj.theta);
            dist_stop = intersection.distanceToStopLine(front_x, front_y, obj.entry_id);

            switch obj.discrete_state
                case Robot.STATE_APPROACHING

                    % ---- Zasada Nieznanego Środowiska ----
                    % Gdy robot zbliży się do skrzyżowania na odległość
                    % sensor_range, "odkrywa" topologię i doklejana jest
                    % pełna trasa manewru do istniejącej ścieżki podejścia.
                    if ~obj.has_discovered_intersection
                        dist_to_center = hypot(obj.x, obj.y);
                        if dist_to_center < obj.sensor_range
                            obj.discoverManeuverPath(intersection);
                        end
                    end

                    if dist_stop <= 0.15
                        obj.discrete_state = Robot.STATE_OBSERVING;
                        obj.v = 0;
                        if isinf(obj.stop_line_arrival_time)
                            obj.stop_line_arrival_time = sim_time;
                        end
                    end

                case Robot.STATE_OBSERVING
                    if obj.can_proceed
                        obj.discrete_state = Robot.STATE_ENTERING;
                    end

                case Robot.STATE_ENTERING
                    if ~intersection.isInsideIntersection(obj.x, obj.y)
                        obj.discrete_state = Robot.STATE_CLEARING;
                    end

                case Robot.STATE_CLEARING
                    % stan terminalny
            end
        end

        % =================================================================
        %  STEROWANIE — branching na typ napędu
        % =================================================================
        function [cmd1, cmd2, cmd3] = computeControl(obj, intersection, dt, all_robots)
            %COMPUTECONTROL Oblicza wejście sterujące zależne od drive_type.
            %
            % Argumenty:
            %   intersection — obiekt środowiska (geometria, linie stopu)
            %   dt           — krok czasowy [s]
            %   all_robots   — tablica wszystkich robotów w symulacji (do ACC)
            %
            % Zwracane wartości:
            %   UNICYCLE  → [ax_cmd [m/s²],  omega_cmd [rad/s], 0]
            %   MECANUM   → [vx_cmd [m/s],   vy_cmd    [m/s],   omega_cmd [rad/s]]
            %
            if ~obj.is_active
                cmd1 = 0; cmd2 = 0; cmd3 = 0;
                return;
            end

            % TASK 2 — ACC (Adaptive Cruise Control):
            % Aktywne WYŁĄCZNIE w STATE_APPROACHING (kolejkowanie przed linią stopu).
            % W stanach ENTERING/CLEARING robot jest już w skrzyżowaniu — ACC
            % blokowałoby go przez roboty czekające na przeciwnych wlotach
            % (te mieszczą się w stożku 60°, zasięg ~8 m ≈ odległość do linii stopu).
            % Wewnątrz skrzyżowania bezpieczeństwo zapewnia isSafeToProceed + OBB.
            acc_on_approach = strcmp(obj.discrete_state, Robot.STATE_APPROACHING);
            acc_on_roundabout_ring = strcmp(intersection.intersection_type, 'ROUNDABOUT') && ...
                                     strcmp(obj.discrete_state, Robot.STATE_ENTERING);
            if acc_on_approach || acc_on_roundabout_ring
                acc_speed = obj.computeACCSpeed(all_robots, intersection);
            else
                acc_speed = Inf;
            end

            switch obj.drive_type

                % ---------------------------------------------------------
                case Robot.DRIVE_UNICYCLE
                    % Prędkość docelowa = min(prędkość z reguł dyskretnych, limit ACC)
                    target_speed = min(obj.getTargetSpeed(intersection), acc_speed);
                    cmd1 = Robot.saturate((target_speed - obj.v) / dt, obj.a_max);
                    cmd3 = 0;

                    obj.getPathTarget();
                    [px, py, ~, seg_theta] = intersection.nearestPointOnActivePath(obj);

                    dx = obj.x - px;
                    dy = obj.y - py;

                    % Cross-track error (prawo-dodatni):
                    e_cte = dx * sin(seg_theta) - dy * cos(seg_theta);
                    % Heading error:
                    e_psi = atan2(sin(seg_theta - obj.theta), cos(seg_theta - obj.theta));

                    % Stanley: δ = e_ψ + atan2(k·e_cte, v_eff)
                    v_eff = max(obj.v, 0.5);
                    delta = e_psi + atan2(obj.k_stanley * e_cte, v_eff);
                    cmd2 = Robot.saturate(delta / dt, obj.omega_max);

                % ---------------------------------------------------------
                case Robot.DRIVE_MECANUM
                    % Prędkość docelowa = min(prędkość z reguł dyskretnych, limit ACC)
                    target_speed = min(obj.getTargetSpeed(intersection), acc_speed);
                    [tx, ty, ~] = obj.getPathTarget();
                    ex = tx - obj.x;
                    ey = ty - obj.y;
                    dist_to_wp = hypot(ex, ey);

                    if dist_to_wp > 1e-3 && target_speed > 1e-3
                        cmd1 = target_speed * (ex / dist_to_wp);
                        cmd2 = target_speed * (ey / dist_to_wp);
                    else
                        cmd1 = 0;
                        cmd2 = 0;
                    end

                    if dist_to_wp > 0.5 && target_speed > 0.1
                        desired_theta = atan2(ey, ex);
                        heading_err   = atan2(sin(desired_theta - obj.theta), ...
                                               cos(desired_theta - obj.theta));
                        cmd3 = Robot.saturate(obj.k_mecanum * heading_err, obj.omega_max);
                    else
                        cmd3 = 0;
                    end

                otherwise
                    cmd1 = 0; cmd2 = 0; cmd3 = 0;
            end
        end

        % =================================================================
        %  CAŁKOWANIE — branching na typ napędu
        % =================================================================
        function integrate(obj, cmd1, cmd2, cmd3, dt)
            %INTEGRATE Jedyne miejsce aktualizacji stanu kinematycznego.
            %
            % UNICYCLE:  cmd1=ax [m/s²], cmd2=ω [rad/s], cmd3 ignorowane
            % MECANUM:   cmd1=vx [m/s],  cmd2=vy [m/s],  cmd3=ω [rad/s]
            %
            if ~obj.is_active
                obj.v = 0;
                return;
            end

            % TASK 1 — Twarda blokada sprzętowa: jeśli robot był uczestnikiem
            % kolizji fizycznej w tej klatce (flaga ustawiana przez
            % resolveCollisions), nie wykonuje żadnego ruchu i zeruje prędkość.
            % runSimulation przerwie symulację zaraz po resolveCollisions,
            % więc blokada chroni też scenariusz bez Collision Abort.
            if obj.is_frozen_by_collision
                obj.v = 0;
                return;
            end

            switch obj.drive_type

                case Robot.DRIVE_UNICYCLE
                    obj.v     = max(0, min(obj.v_max, obj.v + cmd1 * dt));
                    obj.theta = atan2(sin(obj.theta + cmd2*dt), cos(obj.theta + cmd2*dt));
                    obj.x     = obj.x + obj.v * cos(obj.theta) * dt;
                    obj.y     = obj.y + obj.v * sin(obj.theta) * dt;

                case Robot.DRIVE_MECANUM
                    speed = hypot(cmd1, cmd2);
                    if speed > obj.v_max
                        scale = obj.v_max / speed;
                        cmd1  = cmd1 * scale;
                        cmd2  = cmd2 * scale;
                    end
                    obj.v     = hypot(cmd1, cmd2);
                    obj.x     = obj.x + cmd1 * dt;
                    obj.y     = obj.y + cmd2 * dt;
                    obj.theta = atan2(sin(obj.theta + cmd3*dt), cos(obj.theta + cmd3*dt));

                otherwise
                    % brak ruchu dla nieznanego typu
            end
        end

        % -----------------------------------------------------------------
        function [tx, ty, target_theta] = getPathTarget(obj)
            %GETPATHTARGET Bieżący waypoint i kierunek; aktualizuje path_index.
            wpts = obj.path_waypoints;
            n    = size(wpts, 1);

            if obj.path_index > n
                tx = wpts(n,1); ty = wpts(n,2);
                if n >= 2
                    target_theta = atan2(wpts(n,2)-wpts(n-1,2), wpts(n,1)-wpts(n-1,1));
                else
                    target_theta = obj.theta;
                end
                return;
            end

            tx   = wpts(obj.path_index, 1);
            ty   = wpts(obj.path_index, 2);
            dist = hypot(tx - obj.x, ty - obj.y);

            while dist < Robot.WAYPOINT_TOL && obj.path_index < n
                obj.path_index = obj.path_index + 1;
                tx   = wpts(obj.path_index, 1);
                ty   = wpts(obj.path_index, 2);
                dist = hypot(tx - obj.x, ty - obj.y);
            end

            target_theta = atan2(ty - obj.y, tx - obj.x);
        end

        % -----------------------------------------------------------------
        function snap = saveState(obj)
            snap = struct('x', obj.x, 'y', obj.y, 'v', obj.v, 'theta', obj.theta);
        end

        function restoreState(obj, snap)
            obj.x = snap.x; obj.y = snap.y;
            obj.v = snap.v; obj.theta = snap.theta;
        end

        % -----------------------------------------------------------------
        function corners = getCorners(obj)
            L = obj.length; W = obj.width;
            local = [-L/2,-W/2; L/2,-W/2; L/2,W/2; -L/2,W/2];
            R = [cos(obj.theta),-sin(obj.theta); sin(obj.theta),cos(obj.theta)];
            corners = (R * local')' + [obj.x, obj.y];
        end

        function finished = isFinished(obj, intersection)
            finished = strcmp(obj.discrete_state, Robot.STATE_CLEARING) && ...
                intersection.hasClearedIntersection(obj.x, obj.y, obj.entry_id, obj.intention);
        end

        function lateral = getLateralOffset(obj, intersection)
            lo = intersection.getLaneOffset(obj.entry_id, obj.intention);
            switch obj.entry_id
                case {1, 3}, lateral = obj.y - lo;
                case {2, 4}, lateral = obj.x - lo;
            end
        end

        function state_label = getStateLabel(obj)
            switch obj.discrete_state
                case Robot.STATE_APPROACHING, state_label = 'APPROACH';
                case Robot.STATE_OBSERVING,   state_label = 'WAITING';
                case Robot.STATE_ENTERING,    state_label = 'ENTERING';
                case Robot.STATE_CLEARING,    state_label = 'CLEARING';
                otherwise, state_label = obj.discrete_state;
            end
        end

        % -----------------------------------------------------------------
        %  RYSOWANIE
        % -----------------------------------------------------------------
        function h = drawRobot(obj, ax)
            if nargin < 2, ax = gca; end
            if ~obj.is_active
                h = gobjects(0);
                return;
            end
            c = obj.getCorners();
            if strcmp(obj.drive_type, Robot.DRIVE_MECANUM)
                h = patch(ax, c(:,1), c(:,2), obj.color, ...
                    'EdgeColor', [0.85, 0.40, 0.00], ...
                    'LineWidth', 2.2, 'LineStyle', '-.');
                text(ax, obj.x, obj.y, 'M', ...
                    'HorizontalAlignment', 'center', ...
                    'VerticalAlignment',   'middle', ...
                    'FontSize', 9, 'FontWeight', 'bold', ...
                    'Color', [0.60, 0.20, 0.00]);
            else
                h = patch(ax, c(:,1), c(:,2), obj.color, ...
                    'EdgeColor', 'k', 'LineWidth', 1.2);
            end
        end

        function h = drawFOV(obj, ax)
            if nargin < 2, ax = gca; end
            if ~obj.is_active
                h = gobjects(0);
                return;
            end
            n   = 20;
            ang = linspace(obj.theta - obj.sensor_fov/2, obj.theta + obj.sensor_fov/2, n);
            ax_x = obj.x + obj.sensor_range * cos(ang);
            ax_y = obj.y + obj.sensor_range * sin(ang);
            col  = obj.color*0.5 + [0.15, 0.45, 0.85]*0.5;
            h = patch(ax, [obj.x,ax_x,obj.x], [obj.y,ax_y,obj.y], col, ...
                'FaceAlpha', 0.12, 'EdgeColor', col, 'LineStyle', '--');
        end

        function drawPath(obj, ax)
            if nargin < 2, ax = gca; end
            if ~obj.is_active, return; end
            plot(ax, obj.path_waypoints(:,1), obj.path_waypoints(:,2), ...
                '--', 'Color', obj.color*0.7+0.3, 'LineWidth', 0.8);
        end

    end % methods (public)

    % =========================================================================
    methods (Access = private)
    % =========================================================================

        function v_acc = computeACCSpeed(obj, all_robots, intersection)
            %COMPUTEACCSPEED ACC — Adaptive Cruise Control
            v_acc      = Inf;               
            acc_dist   = obj.length * 2.0;  % Skrócony dystans by nie hamować "na zapas" w łuku
            half_angle = pi / 4;            % Zwężony stożek (45 stopni) idealny do łuków
            
            is_roundabout = strcmp(intersection.intersection_type, 'ROUNDABOUT');
            on_roundabout = @(state) strcmp(state, Robot.STATE_ENTERING) || strcmp(state, Robot.STATE_CLEARING);

            for k = 1:numel(all_robots)
                other = all_robots(k);
                if ~other.is_active || other.id == obj.id, continue; end
                
                % KRYTYCZNA POPRAWKA: Na Rondzie wszyscy są na "jednym pasie".
                % Musimy patrzeć na zderzaki pojazdów z innych wlotów, nawet jak zjeżdżają.
                if is_roundabout
                    both_in_intersection = on_roundabout(obj.discrete_state) && on_roundabout(other.discrete_state);
                    if ~both_in_intersection && (other.entry_id ~= obj.entry_id)
                        continue;
                    end
                else
                    % Na zwykłym skrzyżowaniu patrzymy tylko na auta z naszego wlotu
                    if other.entry_id ~= obj.entry_id, continue; end
                end
                
                dx   = other.x - obj.x;
                dy   = other.y - obj.y;
                dist = hypot(dx, dy);
                if dist > acc_dist + other.length / 2, continue; end
                
                bearing = atan2(dy, dx);
                ad      = atan2(sin(bearing - obj.theta), cos(bearing - obj.theta));
                if abs(ad) <= half_angle
                    v_acc = 0; % Twarde hamowanie przed zderzakiem
                    return;
                end
            end
        end

        function discoverManeuverPath(obj, intersection)
            %DISCOVERMANEUVERPATH Dokleja pełną trasę manewru do ścieżki podejścia.
            %
            % Zasada Nieznanego Środowiska:
            %   Wywoływana raz, gdy odległość od centrum skrzyżowania < sensor_range.
            %   obj.path_waypoints ma wtedy postać [spawn; stop_line] (2 wiersze).
            %   getDynamicManeuverPath zwraca [spawn; stop_line; manewr...; cel].
            %   Doklejamy wyłącznie część [manewr...; cel] (indeksy 3:end),
            %   aby nie zduplikować punktu spawn ani stop_line.

            spawn_pt  = obj.path_waypoints(1, :);
            full_path = intersection.getDynamicManeuverPath( ...
                obj.entry_id, obj.intention, ...
                spawn_pt(1), spawn_pt(2), ...
                intersection.intersection_type);

            if size(full_path, 1) >= 3
                obj.path_waypoints = [obj.path_waypoints; full_path(3:end, :)];
            end

            obj.has_discovered_intersection = true;
        end

        % -----------------------------------------------------------------
        function ts = getTargetSpeed(obj, intersection)
            %GETTARGETSPEED Pożądana prędkość skalarna zależna od stanu dyskretnego.
            switch obj.discrete_state
                case Robot.STATE_APPROACHING
                    front_x = obj.x + (obj.length/2)*cos(obj.theta);
                    front_y = obj.y + (obj.length/2)*sin(obj.theta);
                    dist_stop = intersection.distanceToStopLine( ...
                        front_x, front_y, obj.entry_id);
                    brake_dist = (obj.v^2) / (2 * obj.a_max) + 0.8;
                    if dist_stop < brake_dist && dist_stop > 0.10
                        ts = max(0.4, obj.v_max * 0.12);
                    elseif dist_stop <= 0.10
                        ts = 0;
                    else
                        ts = obj.v_max * 0.80;
                    end

                case Robot.STATE_OBSERVING
                    ts = 0;

                case {Robot.STATE_ENTERING, Robot.STATE_CLEARING}
                    if strcmp(obj.intention, Robot.INTENT_STRAIGHT)
                        ts = obj.v_max * 0.75;
                    else
                        ts = obj.v_max * 0.50;
                    end

                otherwise
                    ts = 0;
            end
        end

    end % methods (private)

    % =========================================================================
    methods (Static)
    % =========================================================================

        function val = saturate(val, limit)
            val = max(-limit, min(limit, val));
        end

        function robots = createFleet(intersection, fleet_params)
            %CREATEFLEET Losowa heterogeniczna flota 4 robotów.
            %
            % Zasada Nieznanego Środowiska:
            %   Każdy robot otrzymuje wyłącznie ścieżkę podejścia
            %   [spawn → stop_line] wygenerowaną przez getApproachPath.
            %   Pełna trasa manewru jest odkrywana lokalnie przez
            %   Robot.discoverManeuverPath w trakcie jazdy.

            if isfield(fleet_params,'rng_seed') && ~isempty(fleet_params.rng_seed)
                rng(fleet_params.rng_seed);
            end

            n          = 4;
            robots     = Robot.empty(0,1);
            entries    = randperm(4);
            intentions = Robot.INTENT_LABELS;
            colors     = [0.20,0.45,0.90; 0.90,0.25,0.20; 0.15,0.75,0.35; 0.95,0.65,0.10];

            intent_perm = intentions(randperm(3));
            while numel(intent_perm) < n
                intent_perm = [intent_perm, intentions{randi(3)}]; %#ok<AGROW>
            end

            n_mecanum  = round(n * fleet_params.mecanum_ratio);
            n_unicycle = n - n_mecanum;
            drive_list = [repmat({Robot.DRIVE_MECANUM},  1, n_mecanum), ...
                          repmat({Robot.DRIVE_UNICYCLE}, 1, n_unicycle)];
            drive_list = drive_list(randperm(n));

            for i = 1:n
                entry     = entries(i);
                intention = intent_perm{i};
                dist = fleet_params.spawn_min_dist + ...
                    rand() * (fleet_params.spawn_max_dist - fleet_params.spawn_min_dist);
                v_max_i = fleet_params.v_max_min + ...
                    rand() * (fleet_params.v_max_max - fleet_params.v_max_min);

                [sx, sy, stheta] = intersection.getSpawnPose(entry, intention, dist);

                % Nieznane Środowisko: tylko ścieżka podejścia przy spawnie
                wpts = intersection.getApproachPath(entry, sx, sy);

                params = struct( ...
                    'v_max',        v_max_i, ...
                    'a_max',        fleet_params.a_max, ...
                    'omega_max',    fleet_params.omega_max, ...
                    'length',       fleet_params.length, ...
                    'width',        fleet_params.width, ...
                    'sensor_range', fleet_params.sensor_range, ...
                    'sensor_fov',   fleet_params.sensor_fov, ...
                    'color',        colors(i,:), ...
                    'drive_type',   drive_list{i}, ...
                    'k_stanley',    fleet_params.k_stanley, ...
                    'k_mecanum',    fleet_params.k_mecanum, ...
                    'ant_params',   fleet_params.ant_params);

                robots(i) = Robot(i, entry, intention, sx, sy, stheta, params, wpts);
            end
        end

    end % methods (static)
end
