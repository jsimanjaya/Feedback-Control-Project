function label_movements_interactively(inputFile)
%LABEL_MOVEMENTS_INTERACTIVELY Manually label trunk-movement intervals.
%   label_movements_interactively(FILE) opens a scrub-and-label interface
%   for a trunk-angle Excel file. Click "Mark start" or "Mark end", then
%   click either trace at the desired time. Select the axis and direction,
%   add the interval, and save it as a CSV.
%
%   The saved table contains start_s, end_s, channel, and direction. It can
%   be used as ground truth for controller parameter comparisons.

if nargin < 1 || strlength(string(inputFile)) == 0
    [fileName, folder] = uigetfile({'*.xlsx;*.csv', 'Angle data (*.xlsx, *.csv)'}, ...
        'Choose a trunk-angle trial');
    if isequal(fileName, 0)
        return;
    end
    inputFile = fullfile(folder, fileName);
end

inputFile = char(inputFile);
T = readtable(inputFile);
required = {'Time_s', 'Trunk_Flex_Ext_deg', 'Trunk_LatBend_deg'};
missing = required(~ismember(required, T.Properties.VariableNames));
if ~isempty(missing)
    error('Input file must contain: %s', strjoin(required, ', '));
end

time = T.Time_s(:);
ap = T.Trunk_Flex_Ext_deg(:);
ml = T.Trunk_LatBend_deg(:);
valid = isfinite(time) & isfinite(ap) & isfinite(ml);
time = time(valid); ap = ap(valid); ml = ml(valid);
if numel(time) < 2
    error('The input trial does not contain enough valid samples.');
end

labels = table(zeros(0, 1), zeros(0, 1), strings(0, 1), zeros(0, 1), ...
    'VariableNames', {'start_s', 'end_s', 'channel', 'direction'});
pendingStart = NaN;
pendingEnd = NaN;
clickMode = "";
viewDuration = min(10, time(end) - time(1));

fig = uifigure('Name', 'Manual movement labels', 'Position', [70 70 1320 780]);
mainGrid = uigridlayout(fig, [3 1]);
mainGrid.RowHeight = {'1x', 44, 178};
mainGrid.Padding = [12 12 12 12];

plotGrid = uigridlayout(mainGrid, [2 1]);
plotGrid.Layout.Row = 1;
plotGrid.RowHeight = {'1x', '1x'};
plotGrid.Padding = [0 0 0 0];
axAP = uiaxes(plotGrid); axAP.Layout.Row = 1;
axML = uiaxes(plotGrid); axML.Layout.Row = 2;
plot(axAP, time, ap, 'k-', 'LineWidth', 1.0, 'HitTest', 'off');
plot(axML, time, ml, 'Color', [0.2 0.2 0.2], 'LineWidth', 1.0, 'HitTest', 'off');
grid(axAP, 'on'); grid(axML, 'on');
yline(axAP, 0, ':', 'Color', [0.45 0.45 0.45], 'HitTest', 'off');
yline(axML, 0, ':', 'Color', [0.45 0.45 0.45], 'HitTest', 'off');
title(axAP, 'AP flexion / extension — click after selecting a marker button');
title(axML, 'ML lateral bending — click after selecting a marker button');
ylabel(axAP, 'Angle (deg)'); ylabel(axML, 'Angle (deg)'); xlabel(axML, 'Time (s)');
axAP.ButtonDownFcn = @axesClicked;
axML.ButtonDownFcn = @axesClicked;

scrollGrid = uigridlayout(mainGrid, [1 3]);
scrollGrid.Layout.Row = 2;
scrollGrid.ColumnWidth = {100, '1x', 150};
uilabel(scrollGrid, 'Text', 'Scrub time');
maxStart = max(time(1), time(end) - viewDuration);
scroll = uislider(scrollGrid, 'Limits', [time(1), maxStart], 'Value', time(1), ...
    'ValueChangingFcn', @scrollChanged, 'ValueChangedFcn', @scrollChanged);
windowField = uieditfield(scrollGrid, 'numeric', 'Value', viewDuration, ...
    'Limits', [0.5, max(0.5, time(end)-time(1))], 'ValueChangedFcn', @windowChanged);
windowField.Tooltip = 'Visible window duration in seconds';

controlGrid = uigridlayout(mainGrid, [3 7]);
controlGrid.Layout.Row = 3;
controlGrid.RowHeight = {30, 26, '1x'};
controlGrid.ColumnWidth = {110, 110, 125, 100, 100, 110, '1x'};
startButton = uibutton(controlGrid, 'Text', 'Mark start', 'ButtonPushedFcn', @markStart);
endButton = uibutton(controlGrid, 'Text', 'Mark end', 'ButtonPushedFcn', @markEnd);
channelDrop = uidropdown(controlGrid, 'Items', {'AP', 'ML'}, 'Value', 'AP');
directionDrop = uidropdown(controlGrid, 'Items', {'+1', '-1'}, 'Value', '+1');
addButton = uibutton(controlGrid, 'Text', 'Add interval', 'ButtonPushedFcn', @addInterval);
deleteButton = uibutton(controlGrid, 'Text', 'Delete last', 'ButtonPushedFcn', @deleteLast);
saveButton = uibutton(controlGrid, 'Text', 'Save labels CSV', 'ButtonPushedFcn', @saveLabels);
status = uilabel(controlGrid, 'Text', 'Choose a marker button, then click on either trace.', 'FontWeight', 'bold');
status.Layout.Row = 2; status.Layout.Column = [1 7];

labelTable = uitable(controlGrid, 'Data', labels, 'ColumnEditable', [true true true true]);
labelTable.Layout.Row = 3; labelTable.Layout.Column = [1 7];

updateView();

    function markStart(~, ~)
        clickMode = "start";
        status.Text = 'Click the desired movement START on either graph.';
    end

    function markEnd(~, ~)
        clickMode = "end";
        status.Text = 'Click the desired movement END on either graph.';
    end

    function axesClicked(source, ~)
        if clickMode == ""
            status.Text = 'First click Mark start or Mark end.';
            return;
        end
        clickedTime = source.CurrentPoint(1, 1);
        clickedTime = min(max(clickedTime, time(1)), time(end));
        if clickMode == "start"
            pendingStart = clickedTime;
            status.Text = sprintf('Start = %.3f s. Now mark the end.', pendingStart);
        else
            pendingEnd = clickedTime;
            status.Text = sprintf('End = %.3f s. Choose channel/direction and add the interval.', pendingEnd);
        end
        clickMode = "";
        drawMarkers();
    end

    function addInterval(~, ~)
        if ~isfinite(pendingStart) || ~isfinite(pendingEnd)
            uialert(fig, 'Mark both a start and an end before adding an interval.', 'Incomplete interval');
            return;
        end
        startS = min(pendingStart, pendingEnd);
        endS = max(pendingStart, pendingEnd);
        labels = [labels; {startS, endS, string(channelDrop.Value), str2double(directionDrop.Value)}];
        labelTable.Data = labels;
        pendingStart = NaN; pendingEnd = NaN;
        status.Text = sprintf('Added %s direction %s: %.3f to %.3f s.', ...
            channelDrop.Value, directionDrop.Value, startS, endS);
        drawMarkers();
    end

    function deleteLast(~, ~)
        if height(labels) == 0
            return;
        end
        labels(end, :) = [];
        labelTable.Data = labels;
        status.Text = 'Removed the most recently added interval.';
    end

    function saveLabels(~, ~)
        [folder, base, ~] = fileparts(inputFile);
        defaultName = fullfile(folder, sprintf('%s_movement_labels.csv', base));
        [fileName, saveFolder] = uiputfile('*.csv', 'Save movement labels', defaultName);
        if isequal(fileName, 0)
            return;
        end
        writetable(labels, fullfile(saveFolder, fileName));
        status.Text = sprintf('Saved %d intervals to %s.', height(labels), fullfile(saveFolder, fileName));
    end

    function scrollChanged(~, event)
        scroll.Value = event.Value;
        updateView();
    end

    function windowChanged(~, ~)
        viewDuration = min(windowField.Value, time(end) - time(1));
        maxStart = max(time(1), time(end) - viewDuration);
        scroll.Limits = [time(1), maxStart];
        scroll.Value = min(scroll.Value, maxStart);
        updateView();
    end

    function updateView()
        left = scroll.Value;
        right = min(left + viewDuration, time(end));
        xlim(axAP, [left right]);
        xlim(axML, [left right]);
        drawMarkers();
    end

    function drawMarkers()
        delete(findall(axAP, 'Tag', 'manualMarker'));
        delete(findall(axML, 'Tag', 'manualMarker'));
        if isfinite(pendingStart)
            xline(axAP, pendingStart, '--g', 'Start', 'Tag', 'manualMarker', 'HitTest', 'off');
            xline(axML, pendingStart, '--g', 'Start', 'Tag', 'manualMarker', 'HitTest', 'off');
        end
        if isfinite(pendingEnd)
            xline(axAP, pendingEnd, '--r', 'End', 'Tag', 'manualMarker', 'HitTest', 'off');
            xline(axML, pendingEnd, '--r', 'End', 'Tag', 'manualMarker', 'HitTest', 'off');
        end
    end
end
