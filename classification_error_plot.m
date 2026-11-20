%% Parameter landscape: manually marked AP/ML classification error
% Run sweep_calibration_window.m first. Each gray dot is one tested
% parameter combination. The blue star is the selected equal-duty setting.

clear; clc;
projectDir = fileparts(mfilename('fullpath'));
outputDir = fullfile(projectDir, 'outputs', 'manual_label_parameter_landscape');
T = readtable(fullfile(outputDir, 'parameter_sweep_results.csv'));

% Classification error
apError = 100 - T.labeled_ap_balanced_accuracy_pct;
mlError = 100 - T.labeled_ml_balanced_accuracy_pct;

% Place full-trial calibration at the right of the numeric window durations.
x = T.calibration_window_s;
x(x == 0) = 9;
rng(1); % repeatable horizontal jitter so overlapping combinations are visible
xJittered = x + 0.14 * (2 * rand(height(T), 1) - 1);

% User-selected symmetric controller configuration.
isSelected = T.calibration_window_s == 7 & ...
    T.lp_cut_hz == 3 & T.kp == 1.0 & T.kd == 0.50 & ...
    T.ap_target_duty == 0.35 & T.ml_target_duty == 0.35 & ...
    T.hyst_frac == 0.45;

figure('Color', 'w', 'Position', [80, 80, 1100, 520]);
tiledlayout(1, 2, 'TileSpacing', 'compact');

nexttile; hold on;
scatter(xJittered, apError, 14, [0.68 0.68 0.68], 'filled', ...
    'MarkerFaceAlpha', 0.30, 'DisplayName', 'Tested combinations');
scatter(x(isSelected), apError(isSelected), 130, [0.10 0.35 0.90], '*', ...
    'LineWidth', 1.8, 'DisplayName', 'Selected combination');
grid on; ylim([0, 100]); xlim([4.5, 9.5]);
xticks([5, 6, 7, 8, 9]); xticklabels({'5 s', '6 s', '7 s', '8 s', 'Full'});
xlabel('Calibration window after baseline'); ylabel('Classification error (%)');
title('AP flexion/extension'); legend('Location', 'northwest');

nexttile; hold on;
scatter(xJittered, mlError, 14, [0.68 0.68 0.68], 'filled', ...
    'MarkerFaceAlpha', 0.30, 'DisplayName', 'Tested combinations');
scatter(x(isSelected), mlError(isSelected), 130, [0.10 0.35 0.90], '*', ...
    'LineWidth', 1.8, 'DisplayName', 'Selected combination');
grid on; ylim([0, 100]); xlim([4.5, 9.5]);
xticks([5, 6, 7, 8, 9]); xticklabels({'5 s', '6 s', '7 s', '8 s', 'Full'});
xlabel('Calibration window after baseline'); ylabel('Classification error (%)');
title('ML lateral bending'); legend('Location', 'northwest');

exportgraphics(gcf, fullfile(outputDir, 'parameter_landscape_manual_label_error.png'), 'Resolution', 220);
