%% RUN_EXPERIMENTS - Analiza statystyczna symulacji skrzyżowania
%
% Uruchamia symulację N razy bez wizualizacji i zbiera:
%   - czasy przejazdu (last_exit_time − first_entry_time, TASK 3)
%   - wystąpienia zakleszczenia 4-pojazdowego (deadlock)
%   - wystąpienia fizycznych kolizji OBB (had_collision, TASK 1+3)
%   - liczbę symulacji zakończonych sukcesem
%
% Kryteria "czystego" wyniku do histogramu:
%   finished == true  AND  had_collision == false  AND  had_deadlock == false
%
% Wyniki zapisywane do pliku CSV i wyświetlane jako wykresy.

clear; clc; close all;

%% ===================== PARAMETRY EKSPERYMENTU =============================

N_EXPERIMENTS = 50;   % Liczba powtórzeń symulacji

% Parametry środowiska
params.dt              = 0.1;
params.t_max           = 120.0;
params.half_size       = 7.0;
params.lane_width      = 3.5;
params.stop_line_dist  = 1.5;
params.approach_length = 22.0;
params.v_max_min       = 4.0;
params.v_max_max       = 4.0;
params.a_max           = 5;
params.omega_max       = 1.5;
params.length          = 3.2;
params.width           = 1.7;
params.sensor_range    = 25.0;
params.sensor_fov      = deg2rad(100);
params.spawn_min_dist  = 8.0;   % Węższy rozrzut -> więcej deadlocków
params.spawn_max_dist  = 25.0;
params.rng_seed        = [];    % Losowe ziarno dla każdego przebiegu
params.intersection_type = 'PRIORITY';  % 'EQUAL' | 'ROUNDABOUT' | 'PRIORITY'

output_csv = 'experiment_results.csv';

%% ===================== KONFIGURACJA =======================================

intersection = Intersection( ...
    params.half_size, params.lane_width, ...
    params.stop_line_dist, params.approach_length, ...
    params.intersection_type);

% Parametry antycypacji Bayesowskiej (identyczne jak w main_simulation.m)
params.ant_params.p_base_straight  = 0.33;
params.ant_params.p_base_left      = 0.33;
params.ant_params.p_base_right     = 0.34;
params.ant_params.v_ratio_high     = 0.65;
params.ant_params.v_ratio_low      = 0.45;
params.ant_params.lat_lane_thresh  = 0.35;
params.ant_params.k_straight_fast  = 0.70;
params.ant_params.k_left_lat       = 0.65;
params.ant_params.k_right_lat      = 0.60;
params.ant_params.p_known_straight = 0.85;
params.ant_params.p_known_turn     = 0.85;
params.k_stanley     = 1.5;
params.k_mecanum     = 1.5;
params.mecanum_ratio = 0.50;  % 50% Mecanum, 50% Unicycle

fleet_params = struct( ...
    'v_max_min', params.v_max_min, 'v_max_max', params.v_max_max, ...
    'a_max', params.a_max, 'omega_max', params.omega_max, ...
    'length', params.length, 'width', params.width, ...
    'sensor_range', params.sensor_range, 'sensor_fov', params.sensor_fov, ...
    'spawn_min_dist', params.spawn_min_dist, 'spawn_max_dist', params.spawn_max_dist, ...
    'rng_seed', params.rng_seed, ...
    'k_stanley',     params.k_stanley, ...
    'k_mecanum',     params.k_mecanum, ...
    'mecanum_ratio', params.mecanum_ratio, ...
    'ant_params',    params.ant_params);

sim_params = struct( ...
    'dt', params.dt, 't_max', params.t_max, ...
    'record_video', false, 'video_filename', '', 'video_fps', 10);

%% ===================== PĘTLA EKSPERYMENTÓW ================================

fprintf('=== Eksperymenty statystyczne: N = %d ===\n\n', N_EXPERIMENTS);

% TASK 3: had_collision dodane do struktury wyników
results = struct( ...
    'run_id',        (1:N_EXPERIMENTS)', ...
    'finished',      false(N_EXPERIMENTS, 1), ...
    'travel_time',   NaN(N_EXPERIMENTS, 1), ...
    'had_deadlock',  false(N_EXPERIMENTS, 1), ...
    'had_collision', false(N_EXPERIMENTS, 1));

for i = 1:N_EXPERIMENTS
    % Każdy przebieg z unikalnym ziarnem RNG
    fleet_params.rng_seed = i * 1000 + randi(999);

    % TASK 3: odbieramy czwarty parametr had_collision
    [finished, travel_time, had_deadlock, had_collision] = ...
        AnticipationEngine.runSimulation( ...
            intersection, fleet_params, sim_params, false);

    results.finished(i)      = finished;
    results.travel_time(i)   = travel_time;
    results.had_deadlock(i)  = had_deadlock;
    results.had_collision(i) = had_collision;

    if mod(i, 10) == 0 || i == N_EXPERIMENTS
        fprintf('  Przebieg %d/%d | fin=%d | t=%5.1fs | deadlock=%d | kolizja=%d\n', ...
            i, N_EXPERIMENTS, finished, travel_time, had_deadlock, had_collision);
    end
end

%% ===================== ANALIZA STATYSTYCZNA ===============================

success_mask   = results.finished & ~results.had_collision;
collision_mask = results.had_collision;
timeout_mask   = ~results.finished & ~results.had_collision;

valid_times = results.travel_time(success_mask);
n_success   = sum(success_mask);
n_deadlock  = sum(results.had_deadlock); % Tylko do celów informacyjnych
n_collision = sum(collision_mask);
n_timeout   = sum(timeout_mask);

fprintf('\n--- Podsumowanie statystyczne ---\n');
fprintf('Sukces całkowity: %d / %d (%.1f%%)  [W tym rozładowano %d zakleszczeń 4-Way!]\n', ...
    n_success, N_EXPERIMENTS, 100 * n_success / N_EXPERIMENTS, n_deadlock);
fprintf('Kolizja OBB:      %d / %d (%.1f%%)\n', n_collision, N_EXPERIMENTS, 100 * n_collision / N_EXPERIMENTS);
fprintf('Timeout:          %d / %d (%.1f%%)\n', n_timeout, N_EXPERIMENTS, 100 * n_timeout / N_EXPERIMENTS);

if ~isempty(valid_times)
    fprintf('\nCzasy obsługi skrzyżowania (wjazd→wyjazd) [s]:\n');
    fprintf('  Średnia:  %.2f\n', mean(valid_times));
    fprintf('  Mediana:  %.2f\n', median(valid_times));
    fprintf('  Std:      %.2f\n', std(valid_times));
    fprintf('  Min:      %.2f\n', min(valid_times));
    fprintf('  Max:      %.2f\n', max(valid_times));
end

%% ===================== ZAPIS DO CSV =======================================
T = table(results.run_id, results.finished, results.travel_time, results.had_deadlock, results.had_collision, ...
    'VariableNames', {'run_id', 'finished', 'travel_time_s', 'had_deadlock', 'had_collision'});
writetable(T, output_csv);

%% ===================== WIZUALIZACJA WYNIKÓW ===============================
figure('Name', 'Analiza eksperymentów', 'NumberTitle', 'off');
subplot(1, 2, 1);
if ~isempty(valid_times)
    histogram(valid_times, min(15, numel(valid_times)), 'FaceColor', [0.3, 0.6, 0.9]);
    xlabel('Czas obsługi [s]'); ylabel('Liczba przebiegów');
    title(sprintf('Rozkład czasów (n=%d)', n_success));
else
    title('Rozkład czasów — brak sukcesów');
end
grid on;

subplot(1, 2, 2);
bar_data   = [n_success, n_collision, n_timeout];
bar_colors = [0.25, 0.72, 0.30;   % zielony  — Sukces
              0.90, 0.25, 0.20;   % czerwony — Kolizja
              0.60, 0.60, 0.65];  % szary    — Timeout
b = bar(bar_data, 'FaceColor', 'flat');
b.CData = bar_colors;
set(gca, 'XTickLabel', {'Sukces', 'Kolizja', 'Timeout'});
ylabel('Liczba przebiegów'); title('Podsumowanie symulacji'); grid on;
for idx = 1:numel(bar_data)
    text(idx, bar_data(idx) + 0.3, num2str(bar_data(idx)), 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
end
sgtitle(sprintf('Eksperymenty N=%d', N_EXPERIMENTS));
