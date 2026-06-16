%% MAIN_SIMULATION - Symulacja wieloagentowa skrzyżowania z antycypacją
%
% Heterogeniczna flota: roboty UNICYCLE (Stanley Controller) i MECANUM (holonomiczne).
% 3 pasy na kierunek, trasy Beziera, kolizje OBB, Bayesowska antycypacja intencji.
% Każde uruchomienie = inny scenariusz (rng shuffle).

clear; clc; close all;

rng('shuffle');   % nowa konfiguracja przy każdym uruchomieniu

%% ===================== PARAMETRY SYMULACJI (EDYTOWALNE) =====================

params.dt      = 0.1;
params.t_max   = 120.0;
params.intersection_type = 'ROUNDABOUT';  % 'EQUAL' | 'ROUNDABOUT' | 'PRIORITY'

% Geometria: lane_width = szerokość JEDNEGO pasa (łącznie 3 pasy na ramię)
params.half_size       = 7.0;
params.lane_width      = 3.5;    % [m] jeden pas; droga = 3 * lane_width
params.stop_line_dist  = 1.5;
params.approach_length = 22.0;

% Parametry dynamiki robotów
params.v_max_min   = 3.5;
params.v_max_max   = 3.5;
params.a_max       = 4.0;
params.omega_max   = 1.5;
params.length      = 3.2;
params.width       = 1.7;

% Sensor
params.sensor_range = 20.0;
params.sensor_fov   = deg2rad(90);

% Rozmieszczenie startowe
params.spawn_min_dist = 8;
params.spawn_max_dist = 25.0;
params.rng_seed       = [];    % puste = pełna losowość (shuffle powyżej)

% Nagrywanie wideo
params.record_video    = true;
params.video_filename  = 'intersection_simulation.mp4';
params.video_fps       = 10;

% -------------------------------------------------------------------------
% ZADANIE 5: Parametry antycypacji Bayesowskiej
% Prowadzący może zmieniać WSZYSTKIE progi i wagi tutaj, bez wchodzenia
% do klas Robot / AnticipationEngine.
% -------------------------------------------------------------------------

% Prior bazowy (równomierne)
params.ant_params.p_base_straight = 0.33;
params.ant_params.p_base_left     = 0.33;
params.ant_params.p_base_right    = 0.34;

% Progi prędkości do wnioskowania z tempa jazdy
params.ant_params.v_ratio_high    = 0.65; % szybki ruch -> większe P_straight
params.ant_params.v_ratio_low     = 0.45; % wolny ruch  -> wzmacnia sygnał z pozycji

% Próg pozycji bocznej: jeśli |lat_norm| > lat_lane_thresh -> zmiana pasa
params.ant_params.lat_lane_thresh = 0.35; % ułamek lane_width

% Wagi aktualizacji Bayesowskiej
params.ant_params.k_straight_fast = 0.70; % P_straight gdy szybka jazda
params.ant_params.k_left_lat      = 0.65; % P_left gdy robot w lewym pasie
params.ant_params.k_right_lat     = 0.60; % P_right gdy robot w prawym pasie

% Pewność dla intencji już ujawnionych (wewnątrz skrzyżowania)
params.ant_params.p_known_straight = 0.85;
params.ant_params.p_known_turn     = 0.85;

% Wzmocnienie regulatora Stanley'a (śledzenie pasa, tylko UNICYCLE)
% Większy k_stanley = ostrzejszy powrót na tor; za duży = oscylacje
params.k_stanley = 1.5;

% -------------------------------------------------------------------------
% Parametry napędu holonomicznego MECANUM
% -------------------------------------------------------------------------

% Udział robotów MECANUM w flocie (0.0 = tylko Unicycle, 1.0 = tylko Mecanum)
params.mecanum_ratio = 0.50;   % 50 % Mecanum, 50 % Unicycle

% Wzmocnienie P-regulatora wyrównującego kurs z kierunkiem jazdy [1/s]
% Wyższy k_mecanum = szybsze wyrównanie kursu z trajektorią
params.k_mecanum = 1.5;

%% ===================== INICJALIZACJA ======================================

fprintf('=== Symulacja skrzyżowania — flota heterogeniczna (U+M) ===\n');
fprintf('Krok: %.2f s | Mecanum: %.0f%% | seed: losowy\n\n', ...
    params.dt, params.mecanum_ratio * 100);

intersection = Intersection( ...
    params.half_size, params.lane_width, ...
    params.stop_line_dist, params.approach_length, ...
    params.intersection_type);

fleet_params = struct( ...
    'v_max_min',      params.v_max_min, ...
    'v_max_max',      params.v_max_max, ...
    'a_max',          params.a_max, ...
    'omega_max',      params.omega_max, ...
    'length',         params.length, ...
    'width',          params.width, ...
    'sensor_range',   params.sensor_range, ...
    'sensor_fov',     params.sensor_fov, ...
    'spawn_min_dist', params.spawn_min_dist, ...
    'spawn_max_dist', params.spawn_max_dist, ...
    'rng_seed',       params.rng_seed, ...
    'k_stanley',      params.k_stanley, ...      % Regulator Stanley (UNICYCLE)
    'k_mecanum',      params.k_mecanum, ...      % Wyrównanie kursu (MECANUM)
    'mecanum_ratio',  params.mecanum_ratio, ...  % Udział pojazdów Mecanum
    'ant_params',     params.ant_params);        % Parametry antycypacji Bayesa

sim_params = struct( ...
    'dt',             params.dt, ...
    't_max',          params.t_max, ...
    'record_video',   params.record_video, ...
    'video_filename', params.video_filename, ...
    'video_fps',      params.video_fps);

%% ===================== URUCHOMIENIE =========================================

[finished, travel_time, had_deadlock, had_collision] = ...
    AnticipationEngine.runSimulation(intersection, fleet_params, sim_params, true);

%% ===================== PODSUMOWANIE =========================================

fprintf('\n--- Wyniki ---\n');
if had_collision
    % TASK 1+3: stłuczka OBB — symulacja przerwana przez Collision Abort
    fprintf('Status:    KOLIZJA FIZYCZNA (OBB)\n');
elseif finished
    % TASK 3: czas mierzony od pierwszego wjazdu do ostatniego wyjazdu
    fprintf('Status:    OK | Czas wjazd→wyjazd: %.1f s\n', travel_time);
else
    fprintf('Status:    TIMEOUT (%.0f s)\n', params.t_max);
end
fprintf('Deadlock:  %s\n', string(had_deadlock));
fprintf('Kolizja:   %s\n', string(had_collision));
if params.record_video
    fprintf('Wideo:     %s\n', params.video_filename);
end
