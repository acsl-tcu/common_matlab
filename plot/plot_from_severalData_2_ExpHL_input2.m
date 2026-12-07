function figures = plot_from_severalData_2_ExpHL_input_nom_comp(files)
% 保存ログからRoll, Pitch, Yawのnominalとcompensatedを描画する。
% 各ファイルにつき1枚の図（6系列）を作成する。
% 補償入力 delta_u_edmd は読み込まない。
% 凡例順：nominal, compensated（各方向）

if nargin < 1 || isempty(files)
    [names, folder] = uigetfile('*.mat', ...
        'ログを選択（複数選択可）', ...
        'MultiSelect', 'on');

    if isequal(names, 0)
        figures = gobjects(0, 1);
        return;
    end

    files = fullfile(folder, string(names));
end

figures = gobjects(0, 1);

%% 描画設定

% 読み込む項目：nominal, compensated
paths = ["controller.result.u_nom", ...
         "controller.result.input"];

componentIndices = [2, 3, 4];
axisNames = ["roll", "pitch", "yaw"];

% Roll：青、Pitch：オレンジ、Yaw：緑
axisColors = [
    0.0000, 0.4470, 0.7410;
    0.8353, 0.3686, 0.0000;
    0.0000, 0.5608, 0.5137
    ];

% nominal：破線、compensated：実線
lineStyles = {':', '-'};
lineWidths = [1.5, 2.0];

%% ファイルごとの処理

for file = reshape(string(files), 1, [])

    saved = load(file, 'log');

    assert(isfield(saved, 'log') && isfield(saved.log, 'Data'), ...
        'log.Dataが見つかりません: %s', file);

    data = saved.log.Data;

    assert(isfield(data, 'agent') && ~isempty(data.agent), ...
        'agent 1のデータがありません: %s', file);

    sampleCount = numel(data.t);

    if isfield(saved.log, 'k')
        sampleCount = min(sampleCount, saved.log.k);
    end

    time = data.t(1:sampleCount);
    time = time(:);

    phase = data.phase(1:sampleCount);
    phase = phase(:);

    flightIds = find(isfinite(time) & phase == double('f'));

    if isempty(flightIds)
        warning('PlotLog:Empty', ...
            '飛行フェーズのデータがありません: %s', file);
        continue;
    end

    % 最長の連続飛行区間を使用する
    segmentEdges = [1; find(diff(flightIds) > 1) + 1; ...
        numel(flightIds) + 1];

    [~, longestSegment] = max(diff(segmentEdges));

    flightIds = flightIds( ...
        segmentEdges(longestSegment): ...
        segmentEdges(longestSegment + 1) - 1);

    agent = data.agent(1);

    [~, baseName] = fileparts(file);

    %% データの読み込み

    allValues = cell(numel(componentIndices), numel(paths));

    for axisIndex = 1:numel(componentIndices)

        for pathIndex = 1:numel(paths)

            allValues{axisIndex, pathIndex} = read_component( ...
                agent, paths(pathIndex), ...
                flightIds, componentIndices(axisIndex));

        end
    end

    %% Roll、Pitch、Yawの6系列を重ね描き

    fig = figure('Color', 'w', ...
        'Name', baseName + " / ExpHL Roll + Pitch + Yaw", ...
        'NumberTitle', 'off');

    ax = axes(fig);

    hold(ax, 'on');
    grid(ax, 'on');
    box(ax, 'on');

    for axisIndex = 1:numel(componentIndices)

        axisName = axisNames(axisIndex);

        legendNames = [
            "\tau_{" + axisName + ",nom}", ...
            "\tau_{" + axisName + "}"
            ];

        for pathIndex = 1:numel(paths)

            plot(ax, time(flightIds), ...
                allValues{axisIndex, pathIndex}, ...
                lineStyles{pathIndex}, ...
                'Color', axisColors(axisIndex, :), ...
                'LineWidth', lineWidths(pathIndex), ...
                'DisplayName', legendNames(pathIndex));

        end
    end

    xlabel(ax, 'Time [s]');
    ylabel(ax, 'Torque [Nm]');

    legend(ax, 'show', ...
        'Interpreter', 'tex', ...
        'Location', 'northeast', ...
        'NumColumns', 2, ...
        'Orientation', 'horizontal');

    if numel(unique(time(flightIds))) > 1
        xlim(ax, [time(flightIds(1)), ...
            time(flightIds(end))]);
    end

    figures(end + 1, 1) = fig; %#ok<AGROW>

end % ファイルごとのforループ終了

end % メイン関数終了


%% 保存データの読み取り関数

function component = read_component(agent, path, sampleIds, componentIndex)

fields = split(path, '.');
component = nan(numel(sampleIds), 1);

for sampleIndex = 1:numel(sampleIds)

    value = agent;

    for fieldIndex = 1:numel(fields)

        assert(isfield(value, fields(fieldIndex)), ...
            '保存項目がありません: %s', path);

        value = value.(fields(fieldIndex));

        if iscell(value)

            assert(numel(value) >= sampleIds(sampleIndex), ...
                '記録長が足りません: %s', path);

            value = value{sampleIds(sampleIndex)};

        end

        if isempty(value)
            break;
        end

    end

    if isempty(value)
        continue;
    end

    assert(isnumeric(value) && isreal(value) && ...
        isvector(value) && numel(value) >= componentIndex, ...
        '第%d成分を読み取れません: %s', ...
        componentIndex, path);

    component(sampleIndex) = double(value(componentIndex));

end

assert(any(isfinite(component)), ...
    '有効なデータがありません: %s', path);

end % read_component関数終了