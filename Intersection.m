classdef Intersection < handle
    %INTERSECTION Środowisko skrzyżowania z konfigurowalna topologią.
    %
    % Obsługiwane topologie (intersection_type):
    %   'EQUAL'      — klasyczne skrzyżowanie równorzędne (zasada prawej ręki)
    %   'ROUNDABOUT' — rondo; trasy tymczasowo identyczne z EQUAL, docelowo
    %                  krzywa okrężna; wyspa centralna widoczna w plotEnvironment
    %   'PRIORITY'   — droga z pierwszeństwem; trasy jak EQUAL, różne
    %                  reguły pierwszeństwa w AnticipationEngine (przyszły krok)
    %
    % Zasada Nieznanego Środowiska:
    %   Robot przy spawnie otrzymuje tylko getApproachPath (dojazd do linii stopu).
    %   Pełna trasa przez skrzyżowanie generowana jest dopiero przez
    %   getDynamicManeuverPath — wywoływaną przez Robot.updateDiscreteState
    %   gdy robot znajdzie się w zasięgu sensora.
    %
    % Trasy skrętów są gładkimi krzywymi Beziera (G1 continuous).

    properties (Constant)
        NUM_ENTRIES = 4;
        NUM_LANES   = 2;
    end

    properties
        half_size
        lane_width
        road_width
        stop_line_dist
        approach_length
        intersection_type   % 'EQUAL' | 'ROUNDABOUT' | 'PRIORITY'
    end

    methods
        function obj = Intersection(half_size, lane_width, stop_line_dist, ...
                                    approach_length, intersection_type)
            obj.half_size       = half_size;
            obj.lane_width      = lane_width;
            obj.road_width      = 2 * lane_width;
            obj.stop_line_dist  = stop_line_dist;
            obj.approach_length = approach_length;

            if nargin < 5 || isempty(intersection_type)
                obj.intersection_type = 'EQUAL';
            else
                obj.intersection_type = upper(intersection_type);
            end
        end

        % -----------------------------------------------------------------
        %  ŚCIEŻKA PODEJŚCIA — tylko dwa punkty: spawn → linia stopu
        %  Przekazywana robotowi przy spawnie (Nieznane Środowisko).
        % -----------------------------------------------------------------
        function wpts = getApproachPath(obj, entry_id, spawn_x, spawn_y)
            if strcmp(obj.intersection_type, 'ROUNDABOUT')
                R = obj.half_size * 0.75;
                lw = obj.lane_width;
                % Trzymamy się ścisłe PRAWEGO PASA (dla wszystkich 4 wlotów)
                switch entry_id
                    case 1, y_in = -lw/2; x_in = -sqrt(R^2 - y_in^2);
                    case 2, x_in = -lw/2; y_in =  sqrt(R^2 - x_in^2);
                    case 3, y_in =  lw/2; x_in =  sqrt(R^2 - y_in^2);
                    case 4, x_in =  lw/2; y_in = -sqrt(R^2 - x_in^2);
                end
                wpts = [spawn_x, spawn_y; x_in, y_in];
            else
                [stop_coord, ~] = obj.getStopLineInfo(entry_id);
                switch entry_id
                    case {1, 3}   % ruch poziomy E-W
                        wpts = [spawn_x, spawn_y; stop_coord, spawn_y];
                    case {2, 4}   % ruch pionowy N-S
                        wpts = [spawn_x, spawn_y; spawn_x, stop_coord];
                end
            end
        end

        % -----------------------------------------------------------------
        %  TRASA MANEWRU — pełna ścieżka przez/wokół skrzyżowania
        %  Odkrywana lokalnie przez robota w chwili, gdy sensor "widzi"
        %  skrzyżowanie.  Zwraca tę samą strukturę co stary getPathWaypoints.
        % -----------------------------------------------------------------
        function wpts = getDynamicManeuverPath(obj, entry_id, intention, ...
                                               spawn_x, spawn_y, intersection_type)
            %GETDYNAMICMANEUVERPATH Pełna trasa (spawn → manewr → wyjazd).
            %
            % Argumenty:
            %   entry_id          — wlot (1=W, 2=N, 3=E, 4=S)
            %   intention         — 'STRAIGHT' | 'LEFT' | 'RIGHT'
            %   spawn_x, spawn_y  — pozycja startowa (pierwszy waypoint trasy)
            %   intersection_type — 'EQUAL' | 'ROUNDABOUT' | 'PRIORITY'
            %
            % ROUNDABOUT: prawdziwa trajektoria po łuku okrężnym (R = 0.75·half_size),
            %   ruch CCW (lewoskrętny, prawy ruch drogowy PL).
            % PRIORITY:   ta sama geometria ścieżek co EQUAL (inne reguły pierwszeństwa).

            if nargin < 6 || isempty(intersection_type)
                intersection_type = obj.intersection_type;
            end

            switch upper(intersection_type)
                case 'ROUNDABOUT'
                    wpts = obj.buildRoundaboutPath(entry_id, intention, spawn_x, spawn_y);
                otherwise   % 'EQUAL', 'PRIORITY' i nieznane typy
                    wpts = obj.buildEqualPath(entry_id, intention, spawn_x, spawn_y);
            end
        end

        % -----------------------------------------------------------------
        function offset = getLaneOffset(obj, entry_id, intention)
            %GETLANEOFFSET Przesunięcie środka PRAWEGO pasa względem osi drogi [m].
            %#ok<INUSD> intention celowo ignorowana: pas nie zależy od manewru.
            lw = obj.lane_width;
            switch entry_id
                case 1,  offset = -lw / 2;  % Zachód -> Wschód
                case 2,  offset = -lw / 2;  % Północ -> Południe (prawy pas = zachód)
                case 3,  offset =  lw / 2;  % Wschód -> Zachód
                case 4,  offset =  lw / 2;  % Południe -> Północ (prawy pas = wschód)
            end
        end

        function [stop_coord, approach_theta] = getStopLineInfo(obj, entry_id)
            edge = obj.half_size + obj.stop_line_dist;
            switch entry_id
                case 1, stop_coord = -edge;  approach_theta = 0;
                case 2, stop_coord =  edge;  approach_theta = -pi/2;
                case 3, stop_coord =  edge;  approach_theta = pi;
                case 4, stop_coord = -edge;  approach_theta = pi/2;
            end
        end

        function right_entry = getRightEntry(~, entry_id)
            right_entry = mod(entry_id - 2, 4) + 1;
        end

        function inside = isInsideIntersection(obj, x, y)
            inside = abs(x) <= obj.half_size && abs(y) <= obj.half_size;
        end

        function on_road = isOnRoad(obj, x, y)
            rh  = obj.road_width / 2 + 0.3;
            ext = obj.approach_length + obj.half_size + 5;
            on_ew    = abs(y) <= rh && abs(x) <= ext;
            on_ns    = abs(x) <= rh && abs(y) <= ext;
            on_cross = abs(x) <= obj.half_size && abs(y) <= obj.half_size;
            on_road  = on_ew || on_ns || on_cross;
        end

        % -----------------------------------------------------------------
        function constrainToPath(~, ~)
            %CONSTRAINTOPATH [WYŁĄCZONE] Śledzenie toru realizuje Stanley Controller.
        end

        function [px, py, dist, seg_theta] = nearestPointOnPathWithDist(obj, robot)
            wpts = robot.path_waypoints;
            if isempty(wpts)
                px = robot.x; py = robot.y; dist = 0; seg_theta = robot.theta;
                return;
            end
            best_d = inf; px = robot.x; py = robot.y; seg_theta = robot.theta;
            for s = 1:size(wpts,1)-1
                [qx, qy, d] = obj.pointToSegment(robot.x, robot.y, ...
                    wpts(s,1), wpts(s,2), wpts(s+1,1), wpts(s+1,2));
                if d < best_d
                    best_d = d; px = qx; py = qy;
                    seg_theta = atan2(wpts(s+1,2)-wpts(s,2), wpts(s+1,1)-wpts(s,1));
                end
            end
            dist = best_d;
        end

        function [px, py, dist, seg_theta] = nearestPointOnActivePath(obj, robot)
            %NEARESTPOINTONACTIVEPATH Przeszukuje tylko aktywne (nieukończone) segmenty.
            wpts = robot.path_waypoints;
            n    = size(wpts, 1);
            if isempty(wpts) || n < 2
                px = robot.x; py = robot.y; dist = 0; seg_theta = robot.theta;
                return;
            end
            s_start = max(1, robot.path_index - 1);
            s_end   = n - 1;
            best_d  = inf; px = robot.x; py = robot.y; seg_theta = robot.theta;
            for s = s_start:s_end
                [qx, qy, d] = obj.pointToSegment(robot.x, robot.y, ...
                    wpts(s,1), wpts(s,2), wpts(s+1,1), wpts(s+1,2));
                if d < best_d
                    best_d = d; px = qx; py = qy;
                    seg_theta = atan2(wpts(s+1,2)-wpts(s,2), wpts(s+1,1)-wpts(s,1));
                end
            end
            dist = best_d;
        end

        function [qx, qy, dist] = pointToSegment(~, px, py, x1, y1, x2, y2)
            dx = x2 - x1; dy = y2 - y1;
            len2 = dx*dx + dy*dy;
            if len2 < 1e-12
                qx = x1; qy = y1;
                dist = hypot(px-x1, py-y1);
                return;
            end
            t  = max(0, min(1, ((px-x1)*dx + (py-y1)*dy) / len2));
            qx = x1 + t*dx; qy = y1 + t*dy;
            dist = hypot(px-qx, py-qy);
        end

        function cleared = hasClearedIntersection(obj, x, y, entry_id, intention)
            margin = obj.half_size + obj.road_width * 0.8;

            % Dla ronda: kryterium radialnej odległości od centrum (niezależne od
            % kierunku wyjazdu, bo trasy nie pokrywają się z logiką EQUAL).
            if strcmp(obj.intersection_type, 'ROUNDABOUT')
                cleared = hypot(x, y) > margin;
                return;
            end

            rh = obj.road_width / 2 + 0.5;
            switch entry_id
                case 1
                    switch intention
                        case Robot.INTENT_STRAIGHT, cleared = x > margin  && abs(y) <= rh;
                        case Robot.INTENT_LEFT,     cleared = y > margin  && abs(x) <= rh;
                        case Robot.INTENT_RIGHT,    cleared = y < -margin && abs(x) <= rh;
                    end
                case 2
                    switch intention
                        case Robot.INTENT_STRAIGHT, cleared = y < -margin && abs(x) <= rh;
                        case Robot.INTENT_LEFT,     cleared = x > margin  && abs(y) <= rh;
                        case Robot.INTENT_RIGHT,    cleared = x < -margin && abs(y) <= rh;
                    end
                case 3
                    switch intention
                        case Robot.INTENT_STRAIGHT, cleared = x < -margin && abs(y) <= rh;
                        case Robot.INTENT_LEFT,     cleared = y < -margin && abs(x) <= rh;
                        case Robot.INTENT_RIGHT,    cleared = y > margin  && abs(x) <= rh;
                    end
                case 4
                    switch intention
                        case Robot.INTENT_STRAIGHT, cleared = y > margin  && abs(x) <= rh;
                        case Robot.INTENT_LEFT,     cleared = x < -margin && abs(y) <= rh;
                        case Robot.INTENT_RIGHT,    cleared = x > margin  && abs(y) <= rh;
                    end
            end
        end

        function dist = distanceToStopLine(obj, x, y, entry_id)
            [stop_coord, ~] = obj.getStopLineInfo(entry_id);
            switch entry_id
                case 1, dist = stop_coord - x;
                case 2, dist = y - stop_coord;
                case 3, dist = x - stop_coord;
                case 4, dist = stop_coord - y;
            end
        end

        function [x, y, theta] = getSpawnPose(obj, entry_id, intention, dist_from_stop)
            [stop_coord, theta] = obj.getStopLineInfo(entry_id);
            lo = obj.getLaneOffset(entry_id, intention);
            switch entry_id
                case 1, x = stop_coord - dist_from_stop; y = lo;
                case 2, x = lo;                          y = stop_coord + dist_from_stop;
                case 3, x = stop_coord + dist_from_stop; y = lo;
                case 4, x = lo;                          y = stop_coord - dist_from_stop;
            end
        end

        % -----------------------------------------------------------------
        %  RENDEROWANIE — topology-aware
        % -----------------------------------------------------------------
        function plotEnvironment(obj, ax)
            if nargin < 2 || isempty(ax), ax = gca; end
            hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on');
            hs  = obj.half_size;
            lw  = obj.lane_width;
            rh  = obj.road_width / 2;
            ext = obj.approach_length + obj.stop_line_dist + hs + 5;
            sl  = hs + obj.stop_line_dist;

            % Tło i jezdnie (wspólne dla wszystkich topologii)
            set(ax, 'Color', [0.55, 0.55, 0.50]);
            patch(ax, [-ext,ext,ext,-ext], [-rh,-rh,rh,rh],  [0.35,0.35,0.38], 'EdgeColor','none');
            patch(ax, [-rh,-rh,rh,rh],    [-ext,ext,ext,-ext],[0.35,0.35,0.38], 'EdgeColor','none');
            patch(ax, [-hs,hs,hs,-hs],    [-hs,-hs,hs,hs],   [0.42,0.42,0.45], 'EdgeColor','none');

            % Pasy ruchu (2 pasy, podwójna linia środkowa)
            center_sep = 0.10;
            for d = [-center_sep, center_sep]
                plot(ax, [-ext,ext], [d,d], '-', ...
                    'Color', [0.95, 0.85, 0.10], 'LineWidth', 1.6);
                plot(ax, [d,d], [-ext,ext], '-', ...
                    'Color', [0.95, 0.85, 0.10], 'LineWidth', 1.6);
            end
            plot(ax, [-ext,ext], [-rh,-rh], 'w-', 'LineWidth', 1.5);
            plot(ax, [-ext,ext], [ rh, rh], 'w-', 'LineWidth', 1.5);
            plot(ax, [-rh,-rh], [-ext,ext], 'w-', 'LineWidth', 1.5);
            plot(ax, [ rh, rh], [-ext,ext], 'w-', 'LineWidth', 1.5);

            % Kontur płyty skrzyżowania i linie stopu (wspólne)
            plot(ax, [-hs,hs,hs,-hs,-hs], [-hs,-hs,hs,hs,-hs], 'k-', 'LineWidth', 1.5);
            plot(ax, [-sl,-sl], [-rh, rh], 'r-', 'LineWidth', 2.5);
            plot(ax, [ sl, sl], [-rh, rh], 'r-', 'LineWidth', 2.5);
            plot(ax, [-rh, rh], [ sl, sl], 'r-', 'LineWidth', 2.5);
            plot(ax, [-rh, rh], [-sl,-sl], 'r-', 'LineWidth', 2.5);

            % Elementy charakterystyczne dla topologii
            switch obj.intersection_type
                case 'ROUNDABOUT'
                    obj.drawRoundaboutFeatures(ax);

                case 'PRIORITY'
                    % Pogrubione linie stopu na drodze podporządkowanej (N-S)
                    plot(ax, [-rh, rh], [ sl, sl], 'r-', 'LineWidth', 5.0);
                    plot(ax, [-rh, rh], [-sl,-sl], 'r-', 'LineWidth', 5.0);
                    % Cienkie linie stopu na drodze głównej (E-W) — już narysowane
            end

            % Tytuł
            switch obj.intersection_type
                case 'EQUAL',      type_label = 'Skrzyżowanie równorzędne';
                case 'ROUNDABOUT', type_label = 'Rondo';
                case 'PRIORITY',   type_label = 'Droga z pierwszeństwem';
                otherwise,         type_label = obj.intersection_type;
            end
            xlabel(ax,'x [m]'); ylabel(ax,'y [m]');
            title(ax, [type_label, '  (2 pasy, łuki Beziera, Nieznane Środowisko)']);
            xlim(ax, [-ext, ext]);
            ylim(ax, [-ext, ext]);
        end

    end % methods (public)

    % =========================================================================
    methods (Access = private)
    % =========================================================================

        function drawRoundaboutFeatures(obj, ax)
            %DRAWROUNDABOUTFEATURES Rysuje wyspę centralną i pierścień ronda.
            hs       = obj.half_size;
            r_island = hs * 0.70;   % promień wyspy centralnej
            r_ring   = hs;          % zewnętrzna granica pasa okrężnego
            theta_c  = linspace(0, 2*pi, 120);

            % Płyta pasa okrężnego (ten sam asfalt co box skrzyżowania)
            fill(ax, r_ring   * cos(theta_c), r_ring   * sin(theta_c), ...
                [0.42, 0.42, 0.45], 'EdgeColor', 'none');

            % Wyspa centralna — zielona
            fill(ax, r_island * cos(theta_c), r_island * sin(theta_c), ...
                [0.28, 0.52, 0.20], ...
                'EdgeColor', [0.80, 0.92, 0.68], 'LineWidth', 1.8);

            % Linia środkowa pasa okrężnego (przerywana)
            r_mid = (r_island + r_ring) / 2;
            plot(ax, r_mid * cos(theta_c), r_mid * sin(theta_c), ...
                'w--', 'LineWidth', 1.0);

            % Granice pierścienia
            plot(ax, r_ring   * cos(theta_c), r_ring   * sin(theta_c), ...
                'w-', 'LineWidth', 2.0);
            plot(ax, r_island * cos(theta_c), r_island * sin(theta_c), ...
                'w-', 'LineWidth', 1.5);

            % Strzałka kierunku ruchu na rondzie (CCW)
            ang_arr = linspace(pi/6, pi/6 + 1.8*pi, 4);
            for a = ang_arr
                ax_x = r_mid * cos(a);
                ax_y = r_mid * sin(a);
                tang_x = -sin(a);
                tang_y =  cos(a);
                quiver(ax, ax_x, ax_y, tang_x*1.5, tang_y*1.5, 0, ...
                    'Color', [0.9, 0.9, 0.9], 'LineWidth', 1.2, ...
                    'MaxHeadSize', 2.5);
            end
        end

        % -----------------------------------------------------------------
        %  Trasa ROUNDABOUT — gładkie łuki Beziera + łuk okrężny CCW.
        %
        %  Geometria pierścienia: R = half_size * 0.75 (CCW, PL)
        %
        %  Trasa składa się z trzech segmentów G1-smooth:
        %
        %    A) Bezier wjazdowy (N_ENTRY pkt):
        %         stop_line  →  ring_entry
        %         styczna startowa: wektor dojazdu (per wlot)
        %         styczna końcowa:  CCW-styczna okręgu = [-sin(α_in), cos(α_in)]
        %
        %    B) Łuk okrężny CCW (N_ARC pkt):
        %         ring_entry  →  ring_exit
        %         punkty: R·[cos(α), sin(α)], α ∈ [α_in, α_out]
        %
        %    C) Bezier wyjazdowy (N_EXIT pkt):
        %         ring_exit  →  dest
        %         styczna startowa: CCW-styczna okręgu = [-sin(α_out), cos(α_out)]
        %         styczna końcowa:  radialnie na zewnątrz = [cos(α_out), sin(α_out)]
        %
        %  Złożenie (bez duplikacji punktów granicznych):
        %    wpts = [spawn; A(1)=stop_line; A(2:end); B(2:end); C(2:end)]
        %    A(1) = stop_line, A(end) = B(1) = ring_entry,
        %    B(end) = C(1) = ring_exit, C(end) = dest.
        %
        %  discoverManeuverPath dokleja full_path(3:end,:), więc
        %  [1]=spawn i [2]=stop_line nigdy nie są duplikowane.
        % -----------------------------------------------------------------
        function wpts = buildRoundaboutPath(obj, entry_id, intention, spawn_x, spawn_y)
            R = obj.half_size * 0.75;
            lw = obj.lane_width;
            ext = obj.approach_length + obj.half_size + 5;

            % 1. Punkt wejścia na okrąg (idealnie z prawego pasa)
            switch entry_id
                case 1, y_in = -lw/2; x_in = -sqrt(R^2 - y_in^2); alpha_in = atan2(y_in, x_in);
                case 2, x_in = -lw/2; y_in =  sqrt(R^2 - x_in^2); alpha_in = atan2(y_in, x_in);
                case 3, y_in =  lw/2; x_in =  sqrt(R^2 - y_in^2); alpha_in = atan2(y_in, x_in);
                case 4, x_in =  lw/2; y_in = -sqrt(R^2 - x_in^2); alpha_in = atan2(y_in, x_in);
            end

            % 2. Zjazd z okręgu (ustalenie docelowego prawego pasa wylotu)
            if strcmp(intention, Robot.INTENT_STRAIGHT), exit_arm = mod(entry_id + 1, 4) + 1;
            elseif strcmp(intention, Robot.INTENT_RIGHT), exit_arm = mod(entry_id, 4) + 1;
            else, exit_arm = mod(entry_id + 2, 4) + 1; % LEFT
            end

            switch exit_arm
                case 1, y_out =  lw/2; x_out = -sqrt(R^2 - y_out^2); alpha_out = atan2(y_out, x_out); dest_x = -ext; dest_y = y_out;
                case 2, x_out =  lw/2; y_out =  sqrt(R^2 - x_out^2); alpha_out = atan2(y_out, x_out); dest_x = x_out; dest_y = ext;
                case 3, y_out = -lw/2; x_out =  sqrt(R^2 - y_out^2); alpha_out = atan2(y_out, x_out); dest_x = ext; dest_y = y_out;
                case 4, x_out = -lw/2; y_out = -sqrt(R^2 - x_out^2); alpha_out = atan2(y_out, x_out); dest_x = x_out; dest_y = -ext;
            end

            % 3. Zapewnienie ruchu CCW (Counter-Clockwise / Lewoskrętnie)
            if alpha_out <= alpha_in
                alpha_out = alpha_out + 2*pi;
            end

            % 4. Generowanie gęstych, gładkich punktów na obwodzie
            ang = linspace(alpha_in, alpha_out, 30)';
            arc_wpts = [R * cos(ang), R * sin(ang)];

            % 5. Pełna trasa
            wpts = [spawn_x, spawn_y;
                    x_in, y_in;
                    arc_wpts;
                    dest_x, dest_y];
        end

        % -----------------------------------------------------------------
        %  Trasa EQUAL — sześcienne krzywe Beziera dla skrętów.
        %  Używana przez getDynamicManeuverPath dla EQUAL i PRIORITY.
        % -----------------------------------------------------------------
        function wpts = buildEqualPath(obj, entry_id, intention, spawn_x, spawn_y)
            hs     = obj.half_size;
            sl     = hs + obj.stop_line_dist;
            lw     = obj.lane_width;
            ext    = obj.approach_length + sl + 5;
            lo     = obj.getLaneOffset(entry_id, intention);
            N_ARC  = 15;

            switch entry_id

                case 1  % Zachód -> wschód (heading = 0)
                    lat = lo;
                    switch intention
                        case Robot.INTENT_STRAIGHT
                            wpts = [spawn_x, lat; -sl, lat; sl, lat; ext, lat];

                        case Robot.INTENT_LEFT
                            lat_out = lw / 2;  % Wyjazd na Północ: x = +lw/2
                            P0 = [-hs, lat];    d0 = [1, 0];
                            P3 = [lat_out, hs]; d3 = [0, 1];
                            arc = Intersection.bezierArc(P0, P3, d0, d3, N_ARC);
                            wpts = [[spawn_x, lat]; [-sl, lat]; arc; [lat_out, ext]];

                        case Robot.INTENT_RIGHT
                            lat_out = -lw / 2; % Wyjazd na Południe: x = -lw/2
                            P0 = [-hs, lat];     d0 = [1,  0];
                            P3 = [lat_out, -hs]; d3 = [0, -1];
                            arc = Intersection.bezierArc(P0, P3, d0, d3, N_ARC);
                            wpts = [[spawn_x, lat]; [-sl, lat]; arc; [lat_out, -ext]];
                    end

                case 2  % Północ -> południe (heading = -pi/2)
                    lat = lo;
                    switch intention
                        case Robot.INTENT_STRAIGHT
                            wpts = [lat, spawn_y; lat, sl; lat, -sl; lat, -ext];

                        case Robot.INTENT_LEFT
                            lat_out = -lw / 2; % Wyjazd na Wschód: y = -lw/2
                            P0 = [lat, hs];     d0 = [0, -1];
                            P3 = [hs, lat_out]; d3 = [1,  0];
                            arc = Intersection.bezierArc(P0, P3, d0, d3, N_ARC);
                            wpts = [[lat, spawn_y]; [lat, sl]; arc; [ext, lat_out]];

                        case Robot.INTENT_RIGHT
                            lat_out = lw / 2;  % Wyjazd na Zachód: y = +lw/2
                            P0 = [lat, hs];      d0 = [ 0, -1];
                            P3 = [-hs, lat_out]; d3 = [-1,  0];
                            arc = Intersection.bezierArc(P0, P3, d0, d3, N_ARC);
                            wpts = [[lat, spawn_y]; [lat, sl]; arc; [-ext, lat_out]];
                    end

                case 3  % Wschód -> zachód (heading = pi)
                    lat = lo;
                    switch intention
                        case Robot.INTENT_STRAIGHT
                            wpts = [spawn_x, lat; sl, lat; -sl, lat; -ext, lat];

                        case Robot.INTENT_LEFT
                            lat_out = -lw / 2; % Wyjazd na Południe: x = -lw/2
                            P0 = [hs, lat];      d0 = [-1,  0];
                            P3 = [lat_out, -hs]; d3 = [ 0, -1];
                            arc = Intersection.bezierArc(P0, P3, d0, d3, N_ARC);
                            wpts = [[spawn_x, lat]; [sl, lat]; arc; [lat_out, -ext]];

                        case Robot.INTENT_RIGHT
                            lat_out = lw / 2;  % Wyjazd na Północ: x = +lw/2
                            P0 = [hs, lat];     d0 = [-1, 0];
                            P3 = [lat_out, hs]; d3 = [ 0, 1];
                            arc = Intersection.bezierArc(P0, P3, d0, d3, N_ARC);
                            wpts = [[spawn_x, lat]; [sl, lat]; arc; [lat_out, ext]];
                    end

                case 4  % Południe -> północ (heading = pi/2)
                    lat = lo;
                    switch intention
                        case Robot.INTENT_STRAIGHT
                            wpts = [lat, spawn_y; lat, -sl; lat, sl; lat, ext];

                        case Robot.INTENT_LEFT
                            lat_out = lw / 2;  % Wyjazd na Zachód: y = +lw/2
                            P0 = [lat, -hs];    d0 = [ 0, 1];
                            P3 = [-hs, lat_out]; d3 = [-1, 0];
                            arc = Intersection.bezierArc(P0, P3, d0, d3, N_ARC);
                            wpts = [[lat, spawn_y]; [lat, -sl]; arc; [-ext, lat_out]];

                        case Robot.INTENT_RIGHT
                            lat_out = -lw / 2; % Wyjazd na Wschód: y = -lw/2
                            P0 = [lat, -hs];    d0 = [0, 1];
                            P3 = [hs, lat_out]; d3 = [1, 0];
                            arc = Intersection.bezierArc(P0, P3, d0, d3, N_ARC);
                            wpts = [[lat, spawn_y]; [lat, -sl]; arc; [ext, lat_out]];
                    end
            end
        end

    end % methods (private)

    % =========================================================================
    methods (Static)
    % =========================================================================

        function arc_pts = bezierArc(P0, P3, d0, d3, N)
            %BEZIERARC Sześcienna krzywa Beziera z warunkami tangent G1.
            %
            % alpha = |P3-P0|/3 daje płynne łuki śledzone przez Stanley/Mecanum.
            chord = norm(P3 - P0);
            alpha = chord / 3;
            P1 = P0 + alpha * (d0 / norm(d0));
            P2 = P3 - alpha * (d3 / norm(d3));

            t = linspace(0, 1, N)';
            B = (1-t).^3       .* P0 + ...
                3*(1-t).^2.*t  .* P1 + ...
                3*(1-t).*t.^2  .* P2 + ...
                t.^3           .* P3;
            arc_pts = B;
        end

    end % methods (static)
end
