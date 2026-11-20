%% Manual-label parameter sweep for the vibrotactile PD controller
% -------------------------------------------------------------------------
% WHAT THIS CODE DOES
% 1. Loads N-pose, flexion/extension, and lateral-bending trials.
% 2. Uses your manually marked plateaus as the desired cue-ON periods.
% 3. Tests every requested controller-parameter combination.
% 4. Scores each combination using AP/ML classification error and N-pose
%    false cues.
% 5. Saves every result plus the top 20 settings to the output folder.
%
% QUICK START
% - Edit only the "USER SETTINGS" section below.
% - Run this entire file.
% - Open outputs/manual_label_parameter_landscape/top_20_ranked_candidates.csv.
%
% TERMINOLOGY
% fc       = low-pass cutoff frequency (Hz)
% Kp, Kd   = proportional and derivative gains
% duty     = fraction of calibration PD samples expected to activate a cue
% h        = hysteresis fraction; higher values reduce rapid cue switching
% Wcal     = calibration duration after the 2-second baseline (0 = full trial)
%
% IMPORTANT: the controller uses a causal filter(), not filtfilt(), so its
% timing behaviour is representative of the real-time Python controller.

clear; clc;

%% 1) FILE LOCATIONS — normally no edits needed
projectDir = fileparts(mfilename('fullpath'));
dataDir = fullfile(projectDir, 'Sample Joint Angle Data', '1 Segment Model');

files.npose = fullfile(dataDir, 'P01_20260806_NPose_T01_1Seg_TrunkAngles.xlsx');
files.flexext = fullfile(dataDir, 'P01_20260806_TrunkFlexExt_T01_1Seg_TrunkAngles.xlsx');
files.latbend = fullfile(dataDir, 'P01_20260806_LatBend_T01_1Seg_TrunkAngles.xlsx');

% Evaluation trials default to the calibration trials, matching the Python
% sweep's tuning_same_trials mode.  Replace with held-out trial paths to
% perform validation instead.
evaluation.flexext = files.flexext;
evaluation.latbend = files.latbend;
% Manually marked AP movement intervals.  These labels replace the automatic
% 2-degree movement-onset heuristic when scoring the AP trial.
labelsFileAP = fullfile(projectDir, 'Sample Joint Angle Data', 'Marked 1 Segment Model', ...
    'P01_20260806_TrunkFlexExt_T01_1Seg_TrunkAngles_movement_labels.csv');
labelsFileML = fullfile(projectDir, 'Sample Joint Angle Data', 'Marked 1 Segment Model', ...
    'P01_20260806_LatBend_T01_1Seg_TrunkAngles_movement_labels.csv');

%% 2) FIXED CONTROLLER SETTINGS — normally no edits needed
cfg.lp_order = 4;
cfg.baseline_s = 2.0;
cfg.pd_min_intensity = 0.20;
cfg.pd_saturation_percentile = 95;
cfg.short_event_s = 0.20;
cfg.movement_onset_deg = 2.0;

%% 3) USER SETTINGS — change these arrays to change the sweep
% Put one number in an array to hold that setting fixed.
% Example: sweep.kd_values = 0.50;
sweep.cutoffs_hz = [3, 5, 7];
sweep.kp_values = [0.5, 1.0, 1.5];
sweep.kd_values = [0.25, 0.50, 0.75];
sweep.ap_target_duties = [0.15, 0.25, 0.35];
sweep.ml_target_duties = [0.15, 0.25, 0.35];
sweep.hysteresis_values = [0, 0.15, 0.30, 0.45];
sweep.calibration_windows_s = [5, 6, 7, 8, 0];
% windows shorter than 5 s are invalid because it may not include the entire positive and negative movement 

outputDir = fullfile(projectDir, 'outputs', 'manual_label_parameter_landscape');
if ~isfolder(outputDir)
    mkdir(outputDir);
end

%% 4) LOAD TRIALS AND MANUAL LABELS
[nposeTime, nposeAP, nposeML, nposeFs] = loadAngles(files.npose);
[flexTime, flexAP, flexML, flexFs] = loadAngles(evaluation.flexext);
[latTime, latAP, latML, latFs] = loadAngles(evaluation.latbend);
manualLabelsAP = loadManualLabels(labelsFileAP, flexTime, "AP");
manualLabelsML = loadManualLabels(labelsFileML, latTime, "ML");
% Cache all calibration workbooks once.  The sweep changes controller
% settings, not source data; avoiding repeated readtable calls is much faster.
[calFlexTime, calFlexAP, calFlexML, calFlexFs] = loadAngles(files.flexext);
[calLatTime, calLatAP, calLatML, calLatFs] = loadAngles(files.latbend);
calibration.npose = struct('time_s', nposeTime, 'ap', nposeAP, 'ml', nposeML, 'fs', nposeFs);
calibration.flexext = struct('time_s', calFlexTime, 'ap', calFlexAP, 'ml', calFlexML, 'fs', calFlexFs);
calibration.latbend = struct('time_s', calLatTime, 'ap', calLatAP, 'ml', calLatML, 'fs', calLatFs);

%% 5) BUILD THE PARAMETER COMBINATION TABLE
[cutoff, kp, kd, apDuty, mlDuty, hysteresis, calibrationWindow] = ndgrid( ...
    sweep.cutoffs_hz, sweep.kp_values, sweep.kd_values, ...
    sweep.ap_target_duties, sweep.ml_target_duties, ...
    sweep.hysteresis_values, sweep.calibration_windows_s);
combinations = [cutoff(:), kp(:), kd(:), apDuty(:), mlDuty(:), hysteresis(:), calibrationWindow(:)];
resultRows = repmat(emptyResultRow(), size(combinations, 1), 1);

%% 6) CALIBRATE, SIMULATE, AND SCORE EACH COMBINATION
fprintf('Testing %d parameter combinations...\n', size(combinations, 1));
for row = 1:size(combinations, 1)
    cfg.lp_cut_hz = combinations(row, 1);
    cfg.kp = combinations(row, 2);
    cfg.kd = combinations(row, 3);
    cfg.ap_target_duty = combinations(row, 4);
    cfg.ml_target_duty = combinations(row, 5);
    cfg.hyst_frac = combinations(row, 6);
    cfg.calibration_window_s = combinations(row, 7);
    try
        thresholds = calibrateThresholds(calibration, cfg);
        flexResult = simulateTrial(flexTime, flexAP, flexML, flexFs, cfg, thresholds);
        latResult = simulateTrial(latTime, latAP, latML, latFs, cfg, thresholds);
        nposeResult = simulateTrial(nposeTime, nposeAP, nposeML, nposeFs, cfg, thresholds);
        resultRows(row) = makeResultRow(cfg, thresholds, flexResult, latResult, nposeResult, ...
            flexFs, latFs, flexTime, manualLabelsAP, latTime, manualLabelsML);
    catch ME
        % A short calibration window can lack one movement direction.
        % Leave this row empty; it is removed before ranking below.
    end
end

%% 7) COMPUTE MANUAL-LABEL SCORES AND RANK SETTINGS
results = struct2table(resultRows);
results = results(isfinite(results.labeled_ap_balanced_accuracy_pct), :);
% Ranking priorities: prevent false cues, then chatter, missed movement cues,
% latency, directional selectivity, and finally distance from target duty.
results.worst_axis_short_events_per_min = max(results.ap_short_events_per_min, results.ml_short_events_per_min);
results.total_missed_movement_cues = results.ap_missed_movement_cues + results.ml_missed_movement_cues;
results.labeled_ap_total_error_pct = 100 - results.labeled_ap_balanced_accuracy_pct;
results.labeled_ml_total_error_pct = 100 - results.labeled_ml_balanced_accuracy_pct;
results.labeled_total_missed_interval_pct = results.labeled_ap_missed_interval_pct + results.labeled_ml_missed_interval_pct;
results.labeled_total_false_cue_pct = results.labeled_ap_false_cue_pct + results.labeled_ml_false_cue_pct;
results.labeled_worst_balanced_accuracy_pct = min(results.labeled_ap_balanced_accuracy_pct, results.labeled_ml_balanced_accuracy_pct);
results.worst_axis_mean_cue_latency_s = max(replaceNaNWithInf(results.ap_mean_cue_latency_s), replaceNaNWithInf(results.ml_mean_cue_latency_s));
results.worst_axis_selectivity_pct = min(results.ap_target_selectivity_pct, results.ml_target_selectivity_pct);
results.duty_target_error_pct = abs(results.ap_target_axis_duty_pct - 100 * results.ap_target_duty) + ...
    abs(results.ml_target_axis_duty_pct - 100 * results.ml_target_duty);
results = sortrows(results, ...
    {'npose_false_cue_duty_pct', 'worst_axis_short_events_per_min', ...
     'labeled_total_missed_interval_pct', 'labeled_total_false_cue_pct', ...
     'labeled_worst_balanced_accuracy_pct', 'duty_target_error_pct'}, ...
    {'ascend', 'ascend', 'ascend', 'ascend', 'descend', 'ascend'});
results.rank = (1:height(results))';
results = sortrows(results, ...
    {'lp_cut_hz', 'kp', 'kd', 'ap_target_duty', 'ml_target_duty', 'hyst_frac', 'calibration_window_s'});
writetable(results, fullfile(outputDir, 'parameter_sweep_results.csv'));
rankedResults = sortrows(results, 'rank');
writetable(rankedResults(1:min(20, height(rankedResults)), :), ...
    fullfile(outputDir, 'top_20_ranked_candidates.csv'));
save(fullfile(outputDir, 'parameter_sweep_results.mat'), 'results', 'sweep', 'files');
%% 8) REPORT WHERE RESULTS WERE SAVED
fprintf('Saved %d marked-trial parameter combinations to:\n%s\n', height(results), outputDir);
fprintf('Best candidate: fc=%.1f Hz, Kp=%.2f, Kd=%.2f, AP duty=%.0f%%, ML duty=%.0f%%, h=%.2f, Wcal=%.1f s\n', ...
    rankedResults.lp_cut_hz(1), rankedResults.kp(1), rankedResults.kd(1), ...
    100 * rankedResults.ap_target_duty(1), 100 * rankedResults.ml_target_duty(1), ...
    rankedResults.hyst_frac(1), rankedResults.calibration_window_s(1));

% The main beginner workflow ends here. The code below contains earlier
% experimental plotting blocks kept for reference; it does not run.
return

function [time_s, apRaw, mlRaw, fs] = loadAngles(filePath)
    data = readtable(filePath);
    required = {'Time_s', 'Trunk_Flex_Ext_deg', 'Trunk_LatBend_deg'};
    assert(all(ismember(required, data.Properties.VariableNames)), ...
        'Workbook %s is missing one or more required columns.', filePath);
    time_s = data.Time_s;
    apRaw = data.Trunk_Flex_Ext_deg;
    mlRaw = data.Trunk_LatBend_deg;
    dt = diff(time_s);
    assert(all(dt > 0) && all(abs(dt - median(dt)) < 1e-8), ...
        'Time_s must have a regular, strictly increasing interval.');
    fs = 1 / median(dt);
end

function cfgOut = configFromResult(cfgIn, row)
    cfgOut = cfgIn;
    cfgOut.lp_cut_hz = row.lp_cut_hz;
    cfgOut.kp = row.kp;
    cfgOut.kd = row.kd;
    cfgOut.ap_target_duty = row.ap_target_duty;
    cfgOut.ml_target_duty = row.ml_target_duty;
    cfgOut.hyst_frac = row.hyst_frac;
    cfgOut.calibration_window_s = row.calibration_window_s;
end

function samples = plateauMetricSamples(state, time_s, labels)
    % Per-plateau samples support mean +/- SD error bars. Off samples are
    % formed from the contiguous unmarked intervals between plateaus.
    active = abs(state) > 0;
    desiredOn = false(size(time_s));
    onRecall = zeros(height(labels), 1);
    for i = 1:height(labels)
        inPlateau = time_s >= labels.start_s(i) & time_s <= labels.end_s(i);
        desiredOn = desiredOn | inPlateau;
        onRecall(i) = 100 * mean(active(inPlateau));
    end
    changes = diff([false; ~desiredOn; false]);
    starts = find(changes == 1); stops = find(changes == -1) - 1;
    offSpecificity = zeros(numel(starts), 1);
    for i = 1:numel(starts)
        offSpecificity(i) = 100 * mean(~active(starts(i):stops(i)));
    end
    samples = struct('onRecall', onRecall, 'offSpecificity', offSpecificity);
end

function errors = plateauErrors(state, time_s, labels)
    % Each marked plateau has desired unit-step state 1. Error is the
    % fraction of that plateau for which its axis cue is OFF.
    active = abs(state) > 0;
    errors = zeros(height(labels), 1);
    for i = 1:height(labels)
        inPlateau = time_s >= labels.start_s(i) & time_s <= labels.end_s(i);
        errors(i) = 100 * mean(~active(inPlateau));
    end
end

function labels = loadManualLabels(filePath, trialTime, expectedChannel)
    assert(isfile(filePath), 'Manual-label CSV was not found: %s', filePath);
    labels = readtable(filePath, 'TextType', 'string');
    required = {'start_s', 'end_s', 'channel', 'direction'};
    assert(all(ismember(required, labels.Properties.VariableNames)), ...
        'Manual-label CSV must contain: %s', strjoin(required, ', '));
    labels = labels(labels.end_s > labels.start_s & ismember(labels.channel, expectedChannel) & ...
        ismember(labels.direction, [-1, 1]), :);
    assert(~isempty(labels), 'No valid %s labels were found in %s.', expectedChannel, filePath);
    assert(all(labels.start_s >= trialTime(1) & labels.end_s <= trialTime(end)), ...
        'At least one manual label lies outside the AP evaluation trial time range.');
end

function thresholds = calibrateThresholds(calibration, cfg)
    [apNoise, mlNoise] = pdControls(calibration.npose, cfg);
    [apFlex, ~] = pdControls(calibration.flexext, cfg);
    [~, mlLat] = pdControls(calibration.latbend, cfg);

    apNoise = calibrationBuffer(apNoise, calibration.npose.fs, cfg.calibration_window_s, 'N-pose');
    mlNoise = calibrationBuffer(mlNoise, calibration.npose.fs, cfg.calibration_window_s, 'N-pose');
    apFlex = calibrationBuffer(apFlex, calibration.flexext.fs, cfg.calibration_window_s, 'Flexion/extension');
    mlLat = calibrationBuffer(mlLat, calibration.latbend.fs, cfg.calibration_window_s, 'Lateral bending');

    apNoiseFloor = prctile(abs(apNoise), 99);
    mlNoiseFloor = prctile(abs(mlNoise), 99);
    [thresholds.ap_pos_threshold, thresholds.ap_neg_threshold] = signedThresholds( ...
        apFlex, 100 * (1 - cfg.ap_target_duty), apNoiseFloor, 'AP calibration');
    [thresholds.ml_pos_threshold, thresholds.ml_neg_threshold] = signedThresholds( ...
        mlLat, 100 * (1 - cfg.ml_target_duty), mlNoiseFloor, 'ML calibration');
    [thresholds.ap_pos_saturation, thresholds.ap_neg_saturation] = saturationLimits( ...
        apFlex, thresholds.ap_pos_threshold, thresholds.ap_neg_threshold, cfg.pd_saturation_percentile);
    [thresholds.ml_pos_saturation, thresholds.ml_neg_saturation] = saturationLimits( ...
        mlLat, thresholds.ml_pos_threshold, thresholds.ml_neg_threshold, cfg.pd_saturation_percentile);
end

function [apU, mlU] = pdControls(data, cfg)
    apRaw = data.ap;
    mlRaw = data.ml;
    fs = data.fs;
    n0 = round(cfg.baseline_s * fs);
    [b, a] = butter(cfg.lp_order, cfg.lp_cut_hz / (fs / 2), 'low');
    apAngle = filter(b, a, apRaw - mean(apRaw(1:n0)));
    mlAngle = filter(b, a, mlRaw - mean(mlRaw(1:n0)));
    apVelocity = [0; diff(apAngle)] * fs;
    mlVelocity = [0; diff(mlAngle)] * fs;
    apU = cfg.kp * apAngle + cfg.kd * apVelocity;
    mlU = cfg.kp * mlAngle + cfg.kd * mlVelocity;
    apU = apU(n0 + 1:end);
    mlU = mlU(n0 + 1:end);
end

function values = calibrationBuffer(signal, fs, window_s, label)
    if window_s <= 0
        values = signal;
        return;
    end
    sampleCount = round(window_s * fs);
    assert(sampleCount >= 2 && numel(signal) >= sampleCount, ...
        '%s calibration window is invalid or longer than the available data.', label);
    values = signal(1:sampleCount);
end

function [positiveThreshold, negativeThreshold] = signedThresholds(signal, percentile, noiseFloor, label)
    positive = signal(signal > 0);
    negativeMagnitude = -signal(signal < 0);
    assert(~isempty(positive) && ~isempty(negativeMagnitude), ...
        '%s must contain both positive and negative PD values.', label);
    positiveThreshold = max(prctile(positive, percentile), noiseFloor);
    negativeThreshold = -max(prctile(negativeMagnitude, percentile), noiseFloor);
end

function [positiveSaturation, negativeSaturation] = saturationLimits(signal, positiveOn, negativeOn, percentile)
    positive = signal(signal > 0);
    negativeMagnitude = -signal(signal < 0);
    assert(~isempty(positive) && ~isempty(negativeMagnitude), ...
        'Calibration data must contain both positive and negative PD values.');
    positiveSaturation = max(prctile(positive, percentile), 1.01 * positiveOn);
    negativeSaturation = max(prctile(negativeMagnitude, percentile), 1.01 * abs(negativeOn));
end

function result = simulateTrial(time_s, apRaw, mlRaw, fs, cfg, thresholds)
    n0 = round(cfg.baseline_s * fs);
    [b, a] = butter(cfg.lp_order, cfg.lp_cut_hz / (fs / 2), 'low');
    apAngle = filter(b, a, apRaw - mean(apRaw(1:n0)));
    mlAngle = filter(b, a, mlRaw - mean(mlRaw(1:n0)));
    apVelocity = [0; diff(apAngle)] * fs;
    mlVelocity = [0; diff(mlAngle)] * fs;
    apControl = cfg.kp * apAngle + cfg.kd * apVelocity;
    mlControl = cfg.kp * mlAngle + cfg.kd * mlVelocity;
    apState = hysteresisState(apControl, thresholds.ap_pos_threshold, thresholds.ap_neg_threshold, n0, cfg.hyst_frac);
    mlState = hysteresisState(mlControl, thresholds.ml_pos_threshold, thresholds.ml_neg_threshold, n0, cfg.hyst_frac);
    apMagnitude = pdIntensity(apControl, apState, thresholds.ap_pos_threshold, thresholds.ap_neg_threshold, ...
        thresholds.ap_pos_saturation, thresholds.ap_neg_saturation, cfg.pd_min_intensity);
    mlMagnitude = pdIntensity(mlControl, mlState, thresholds.ml_pos_threshold, thresholds.ml_neg_threshold, ...
        thresholds.ml_pos_saturation, thresholds.ml_neg_saturation, cfg.pd_min_intensity);
    apCommand = sign(apState) .* apMagnitude;
    mlCommand = sign(mlState) .* mlMagnitude;
    apCommand(1:n0) = 0; mlCommand(1:n0) = 0;
    tactors = directionalChannels(apCommand, mlCommand);
    result = struct('baseline_count', n0, 'ap_angle', apAngle, 'ml_angle', mlAngle, ...
        'ap_control', apControl, 'ml_control', mlControl, ...
        'ap_state', apState, 'ml_state', mlState, 'tactors', tactors);
end

function state = hysteresisState(u, posOn, negOn, n0, hysteresisFraction)
    posOff = posOn * (1 - hysteresisFraction);
    negOff = negOn * (1 - hysteresisFraction);
    state = zeros(size(u));
    for i = n0 + 1:numel(u)
        if state(i - 1) == 1
            if u(i) >= posOff, state(i) = 1; elseif u(i) <= negOn, state(i) = -1; end
        elseif state(i - 1) == -1
            if u(i) <= negOff, state(i) = -1; elseif u(i) >= posOn, state(i) = 1; end
        else
            if u(i) >= posOn, state(i) = 1; elseif u(i) <= negOn, state(i) = -1; end
        end
    end
end

function intensity = pdIntensity(u, state, posOn, negOn, posSaturation, negSaturation, minimumIntensity)
    intensity = zeros(size(u));
    positive = state == 1;
    negative = state == -1;
    posError = min(max((u(positive) - posOn) / (posSaturation - posOn), 0), 1);
    negError = min(max(((-u(negative)) - abs(negOn)) / (negSaturation - abs(negOn)), 0), 1);
    intensity(positive) = minimumIntensity + (1 - minimumIntensity) * posError;
    intensity(negative) = minimumIntensity + (1 - minimumIntensity) * negError;
end

function tactors = directionalChannels(apCommand, mlCommand)
    apPositive = max(apCommand, 0); apNegative = max(-apCommand, 0);
    mlPositive = max(mlCommand, 0); mlNegative = max(-mlCommand, 0);
    tactors = [max(apPositive, mlNegative), max(apPositive, mlPositive), ...
               max(apNegative, mlNegative), max(apNegative, mlPositive)];
end

function metrics = cueQualityMetrics(result, fs, expectedAxis, shortEvent_s, movementOnset_deg)
    start = result.baseline_count + 1;
    apActiveFull = abs(result.ap_state) > 0;
    mlActiveFull = abs(result.ml_state) > 0;
    apActive = apActiveFull(start:end);
    mlActive = mlActiveFull(start:end);
    anyCue = any(result.tactors(start:end, :) > 0, 2);

    if strcmp(expectedAxis, 'ap')
        targetActive = apActive;
        offAxisActive = mlActive;
        targetActiveFull = apActiveFull;
        targetAngle = result.ap_angle;
    else
        targetActive = mlActive;
        offAxisActive = apActive;
        targetActiveFull = mlActiveFull;
        targetAngle = result.ml_angle;
    end

    durations = onDurations(anyCue, fs);
    totalTime_s = numel(anyCue) / fs;
    targetOnly = targetActive & ~offAxisActive;
    anyAxisActive = targetActive | offAxisActive;
    if any(anyAxisActive)
        selectivity = 100 * sum(targetOnly) / sum(anyAxisActive);
    else
        selectivity = 0;
    end
    latency = cueLatencyMetrics(targetActiveFull, targetAngle, result.baseline_count, fs, movementOnset_deg);
    metrics = struct( ...
        'cue_duty_pct', 100 * mean(anyCue), ...
        'cue_events', risingEvents(anyCue), ...
        'short_events_per_min', 60 * sum(durations < shortEvent_s) / totalTime_s, ...
        'target_axis_duty_pct', 100 * mean(targetActive), ...
        'off_axis_duty_pct', 100 * mean(offAxisActive), ...
        'target_selectivity_pct', selectivity, ...
        'missed_movement_cues', latency.missed_movement_cues, ...
        'mean_cue_latency_s', latency.mean_cue_latency_s);
end

function count = risingEvents(signal)
    count = sum(diff([false; logical(signal(:))]) == 1);
end

function durations_s = onDurations(signal, fs)
    changes = diff([false; logical(signal(:)); false]);
    starts = find(changes == 1);
    stops = find(changes == -1);
    durations_s = (stops - starts) / fs;
end

function onsets = movementOnsets(angle, baselineCount, onset_deg)
    neutral = median(angle(1:baselineCount));
    moved = abs(angle - neutral) >= onset_deg;
    moved(1:baselineCount) = false;
    onsets = find(diff([false; moved]) == 1);
end

function metrics = cueLatencyMetrics(targetActive, angle, baselineCount, fs, onset_deg)
    onsets = movementOnsets(angle, baselineCount, onset_deg);
    latencies = [];
    missed = 0;
    for i = 1:numel(onsets)
        if i < numel(onsets)
            stop = onsets(i + 1) - 1;
        else
            stop = numel(targetActive);
        end
        cueIndex = find(targetActive(onsets(i):stop), 1, 'first');
        if isempty(cueIndex)
            missed = missed + 1;
        else
            latencies(end + 1, 1) = (cueIndex - 1) / fs; %#ok<AGROW>
        end
    end
    if isempty(latencies)
        meanLatency = NaN;
    else
        meanLatency = mean(latencies);
    end
    metrics = struct('missed_movement_cues', missed, 'mean_cue_latency_s', meanLatency);
end

function values = replaceNaNWithInf(values)
    values(isnan(values)) = Inf;
end

function plotWindowMetric(data, windows, kdValues, metricName, panelTitle, yLabel, showLegend)
    colours = lines(numel(kdValues));
    hold on;
    for d = 1:numel(kdValues)
        medianValues = nan(size(windows));
        lowerError = nan(size(windows));
        upperError = nan(size(windows));
        for w = 1:numel(windows)
            values = data{data.kd == kdValues(d) & data.calibration_window_s == windows(w), metricName};
            values = values(isfinite(values));
            if isempty(values), continue; end
            quartiles = prctile(values, [25, 50, 75]);
            lowerError(w) = quartiles(2) - quartiles(1);
            medianValues(w) = quartiles(2);
            upperError(w) = quartiles(3) - quartiles(2);
        end
        errorbar(windows, medianValues, lowerError, upperError, '-o', ...
            'Color', colours(d, :), 'MarkerFaceColor', colours(d, :), ...
            'LineWidth', 1.3, 'DisplayName', sprintf('K_d = %.2f', kdValues(d)));
    end
    grid on; xlabel('Calibration window after baseline (s)'); ylabel(yLabel); title(panelTitle);
    if showLegend, legend('Location', 'best'); end
end

function row = makeResultRow(cfg, thresholds, flexResult, latResult, nposeResult, flexFs, latFs, ...
    flexTime, manualLabelsAP, latTime, manualLabelsML)
    row = emptyResultRow();
    row.lp_cut_hz = cfg.lp_cut_hz;
    row.kp = cfg.kp;
    row.kd = cfg.kd;
    row.ap_target_duty = cfg.ap_target_duty;
    row.ml_target_duty = cfg.ml_target_duty;
    row.hyst_frac = cfg.hyst_frac;
    row.calibration_window_s = cfg.calibration_window_s;
    fields = fieldnames(thresholds);
    for i = 1:numel(fields), row.(fields{i}) = thresholds.(fields{i}); end
    apMetrics = cueQualityMetrics(flexResult, flexFs, 'ap', cfg.short_event_s, cfg.movement_onset_deg);
    mlMetrics = cueQualityMetrics(latResult, latFs, 'ml', cfg.short_event_s, cfg.movement_onset_deg);
    labeledAP = labeledCueMetrics(flexResult.ap_state, flexTime, manualLabelsAP);
    labeledML = labeledCueMetrics(latResult.ml_state, latTime, manualLabelsML);
    metricNames = fieldnames(apMetrics);
    for i = 1:numel(metricNames)
        row.(['ap_' metricNames{i}]) = apMetrics.(metricNames{i});
        row.(['ml_' metricNames{i}]) = mlMetrics.(metricNames{i});
    end
    row.flex_any_cue_duty_pct = apMetrics.cue_duty_pct;
    row.lat_any_cue_duty_pct = mlMetrics.cue_duty_pct;
    row.labeled_ap_intervals = labeledAP.intervals;
    row.labeled_ap_cue_on_recall_pct = labeledAP.cueOnRecallPct;
    row.labeled_ap_cue_off_specificity_pct = labeledAP.cueOffSpecificityPct;
    row.labeled_ap_balanced_accuracy_pct = labeledAP.balancedAccuracyPct;
    row.labeled_ap_false_cue_pct = labeledAP.falseCuePct;
    row.labeled_ap_missed_interval_pct = labeledAP.missedIntervalPct;
    row.labeled_ml_intervals = labeledML.intervals;
    row.labeled_ml_cue_on_recall_pct = labeledML.cueOnRecallPct;
    row.labeled_ml_cue_off_specificity_pct = labeledML.cueOffSpecificityPct;
    row.labeled_ml_balanced_accuracy_pct = labeledML.balancedAccuracyPct;
    row.labeled_ml_false_cue_pct = labeledML.falseCuePct;
    row.labeled_ml_missed_interval_pct = labeledML.missedIntervalPct;
    nposeCue = any(nposeResult.tactors(nposeResult.baseline_count + 1:end, :) > 0, 2);
    row.npose_false_cue_duty_pct = 100 * mean(nposeCue);
    row.npose_false_cue_events = sum(diff([false; nposeCue]) == 1);
end

function metrics = labeledCueMetrics(state, time_s, labels)
    % Unit-step target: marked plateaus mean cue ON; every other sample in
    % this trial means cue OFF. Label direction is intentionally ignored.
    desiredOn = false(size(time_s));
    missedIntervals = 0;
    for i = 1:height(labels)
        inInterval = time_s >= labels.start_s(i) & time_s <= labels.end_s(i);
        desiredOn = desiredOn | inInterval;
        if ~any(abs(state(inInterval)) > 0)
            missedIntervals = missedIntervals + 1;
        end
    end
    predictedOn = abs(state) > 0;
    cueOnRecall = 100 * mean(predictedOn(desiredOn));
    cueOffSpecificity = 100 * mean(~predictedOn(~desiredOn));
    falseCue = 100 * mean(predictedOn(~desiredOn));
    metrics = struct( ...
        'intervals', height(labels), ...
        'cueOnRecallPct', cueOnRecall, ...
        'cueOffSpecificityPct', cueOffSpecificity, ...
        'balancedAccuracyPct', (cueOnRecall + cueOffSpecificity) / 2, ...
        'falseCuePct', falseCue, ...
        'missedIntervalPct', 100 * missedIntervals / height(labels));
end

function row = emptyResultRow()
    row = struct('lp_cut_hz', NaN, 'kp', NaN, 'kd', NaN, ...
        'ap_target_duty', NaN, 'ml_target_duty', NaN, 'hyst_frac', NaN, ...
        'calibration_window_s', NaN, ...
        'ap_pos_threshold', NaN, 'ap_neg_threshold', NaN, ...
        'ml_pos_threshold', NaN, 'ml_neg_threshold', NaN, ...
        'ap_pos_saturation', NaN, 'ap_neg_saturation', NaN, ...
        'ml_pos_saturation', NaN, 'ml_neg_saturation', NaN, ...
        'flex_any_cue_duty_pct', NaN, 'lat_any_cue_duty_pct', NaN, ...
        'labeled_ap_intervals', NaN, 'labeled_ap_cue_on_recall_pct', NaN, ...
        'labeled_ap_cue_off_specificity_pct', NaN, 'labeled_ap_balanced_accuracy_pct', NaN, ...
        'labeled_ap_false_cue_pct', NaN, ...
        'labeled_ap_missed_interval_pct', NaN, ...
        'labeled_ml_intervals', NaN, 'labeled_ml_cue_on_recall_pct', NaN, ...
        'labeled_ml_cue_off_specificity_pct', NaN, 'labeled_ml_balanced_accuracy_pct', NaN, ...
        'labeled_ml_false_cue_pct', NaN, ...
        'labeled_ml_missed_interval_pct', NaN, ...
        'npose_false_cue_duty_pct', NaN, 'npose_false_cue_events', NaN, ...
        'ap_cue_duty_pct', NaN, 'ml_cue_duty_pct', NaN, ...
        'ap_cue_events', NaN, 'ml_cue_events', NaN, ...
        'ap_short_events_per_min', NaN, 'ml_short_events_per_min', NaN, ...
        'ap_target_axis_duty_pct', NaN, 'ml_target_axis_duty_pct', NaN, ...
        'ap_off_axis_duty_pct', NaN, 'ml_off_axis_duty_pct', NaN, ...
        'ap_target_selectivity_pct', NaN, 'ml_target_selectivity_pct', NaN, ...
        'ap_missed_movement_cues', NaN, 'ml_missed_movement_cues', NaN, ...
        'ap_mean_cue_latency_s', NaN, 'ml_mean_cue_latency_s', NaN);
end
