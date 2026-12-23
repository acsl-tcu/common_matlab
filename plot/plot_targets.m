function plot_targets(logger, filename, settings)
% settings.target の各ターゲットをプロットして，必要なら保存する
% 呼び出し元: plot_from_saved_result.m
% target に cell配列を渡すと重ね書き: {"p","estimator.result.state.pL"}
%   重ね書きの凡例: "result." より後ろのフィールド名 + (線の番号) + (属性)
% sensor.p / sensor.pL / sensor.pT は sensor.result.output の列を実データとして読む
% controller.result.theatx / theaty は記録がなければ estimator.result.state.pT から atan2d で求める

settings.phase = norm_phase(settings.phase);

targets = settings.target;
if ~iscell(targets)
    targets = cellstr(string(targets));   % string配列で書かれていてもcellに直す
end

for i = 1:numel(targets)
    fcolor = settings.fcolor;
    tgt = targets{i};
    ylab = "";     % 前のターゲットの値を引き継がない

    if iscell(tgt)
        % ========== 複数フィールドを1つのfigureに重ねてプロットする ==========
        % 例: tgt = {"p", "estimator.result.state.pL"}
        % 1つ目: 実線 '-', 2つ目: 破線 '--', 3つ目以降: ':' '-.'
        parts = string(tgt);
        tmp = settings.attribute;

        % 縦軸ラベル (settings.overlay_ylabel があればそれを使う。なければ空)
        if isfield(settings, 'overlay_ylabel')
            ylab = settings.overlay_ylabel;
        else
            ylab = "";
        end

        field_atts = cell(1, numel(parts));
        for pIdx = 1:numel(parts)
            if is_sensor_output(parts(pIdx)) || is_theat(parts(pIdx))
                field_atts{pIdx} = "s";               % 属性を聞かない (sensor.*, theatx/theaty)
            else
                field_atts{pIdx} = select_attribute(parts(pIdx), tmp);
            end
        end

        tstr = strjoin(parts, '_');   % ファイル名・識別用
        tstr = strrep(tstr, '.', '');
        att  = strjoin(cellfun(@char, field_atts, 'UniformOutput', false), '');

        % ---- データを先にまとめて取得 (フィールド x 属性) ----
        D = {};  Dpart = [];  Dchar = strings(0);
        for pIdx = 1:numel(parts)
            chars = string(split(field_atts{pIdx}, ""));
            chars(chars == "") = [];
            if isempty(chars), chars = ""; end          % 属性なしのフィールド対策
            for cIdx = 1:numel(chars)
                D{end+1} = get_target_data(logger, parts(pIdx), chars(cIdx), settings); %#ok<AGROW>
                Dpart(end+1) = pIdx;        %#ok<AGROW>
                Dchar(end+1) = chars(cIdx); %#ok<AGROW>
            end
        end

        % ---- 全部の線の本数ぶん別の色を用意し、通し番号で割り当てる ----
        n_lines  = sum(cellfun(@(d) size(d,2), D));
        cols_all = distinguishable_colors_simple(n_lines);

        figure(i); clf
        hold on
        legend_entries = {};
        linestyles = {'-', '--', ':', '-.'};
        cidx_total = 0;
        for k = 1:numel(D)
            data = D{k};
            ls = linestyles{min(Dpart(k), numel(linestyles))};
            t  = get_phase_time(logger, settings.phase, size(data,1));

            % 凡例名: "result." より後ろ (なければ全体)。_ は LaTeX 用にエスケープ
            fname = char(parts(Dpart(k)));
            ridx  = strfind(fname, 'result.');
            if ~isempty(ridx), fname = fname(ridx(1) + length('result.') : end); end
            fname = strrep(fname, '_', '\_');
            att_txt = "";
            if strlength(Dchar(k)) > 0 && ~is_sensor_output(parts(Dpart(k))) && ~is_theat(parts(Dpart(k)))
                att_txt = " (" + Dchar(k) + ")";        % 属性を選んだ場合は e/s/r を併記
            end

            for axIdx = 1:size(data, 2)
                cidx_total = cidx_total + 1;
                plot(t, data(:,axIdx), 'Color', cols_all(cidx_total,:), ...
                    'LineStyle', ls, 'LineWidth', settings.linewidth)
                if size(data,2) == 1
                    legend_entries{end+1} = string(fname) + att_txt; %#ok<AGROW>
                else
                    legend_entries{end+1} = string(fname) + "(" + axIdx + ")" + att_txt; %#ok<AGROW>
                end
            end
        end
        hold off
        grid on

        fig = gcf;
        ax = gca;
        set(ax.YLabel, 'String', ylab, 'Interpreter','latex', 'FontSize', settings.fontsize)
        set(ax.XLabel, 'String', '$t$ [s]', 'Interpreter','latex', 'FontSize', settings.fontsize)
        set(ax.XAxis, 'FontSize', settings.fontsize - 2)    % 目盛りの文字 (logger.plot と同じ)
        set(ax.YAxis, 'FontSize', settings.fontsize - 2)
        legend(legend_entries, 'Interpreter','latex', 'FontSize', settings.legend_fontsize)

        y_min = min(cellfun(@(d) min(d(:),[],'omitnan'), D));
        y_max = max(cellfun(@(d) max(d(:),[],'omitnan'), D));
        if isfinite(y_min) && isfinite(y_max)
            if y_min == y_max, y_max = y_max + 0.000000001; end
            ylim([y_min y_max])
        end

    elseif is_sensor_output(string(tgt))
        % ========== sensor.p / sensor.pL / sensor.pT (sensor.result.output の実データ) ==========
        tstr = string(tgt);
        figure(i); clf
        data = get_target_data(logger, tstr, "s", settings);
        t    = get_phase_time(logger, settings.phase, size(data,1));
        plot(t, data, 'LineWidth', settings.linewidth)
        grid on
        fig = gcf;
        ax  = gca;
        set(ax.XLabel, 'String', '$t$ [s]', 'Interpreter','latex', 'FontSize', settings.fontsize)
        set(ax.YLabel, 'String', strrep(char(tstr), '_', '\_'), 'Interpreter','latex', 'FontSize', settings.fontsize)
        set(ax.XAxis, 'FontSize', settings.fontsize - 2)
        set(ax.YAxis, 'FontSize', settings.fontsize - 2)
        legend({'$x$','$y$','$z$'}, 'Interpreter','latex', 'FontSize', settings.legend_fontsize)
        tstr = strrep(tstr, '.', '');

    elseif is_theat(string(tgt))
        % ========== theatx / theaty (記録がなければ pT から atan2d で求める) ==========
        tstr = string(tgt);
        figure(i); clf
        [data, src] = get_theat_data(logger, tstr, settings);
        t = get_phase_time(logger, settings.phase, size(data,1));
        plot(t, data, 'LineWidth', settings.linewidth)
        grid on
        fig = gcf;
        ax  = gca;
        if tstr == "controller.result.theatx"
            ylab = "$\theta_x$ [deg]";
        else
            ylab = "$\theta_y$ [deg]";
        end
        set(ax.XLabel, 'String', '$t$ [s]', 'Interpreter','latex', 'FontSize', settings.fontsize)
        set(ax.YLabel, 'String', ylab, 'Interpreter','latex', 'FontSize', settings.fontsize)
        set(ax.XAxis, 'FontSize', settings.fontsize - 2)
        set(ax.YAxis, 'FontSize', settings.fontsize - 2)
        legend(src, 'Interpreter','none', 'FontSize', settings.legend_fontsize)

    else
        % ========== 単一フィールド用の処理 ==========
        tstr = string(tgt);
        switch tstr
            case "p"
                ylab = "Position [m]";
                att = select_attribute(tstr, settings.attribute);
            case "q"
                ylab = "Angle [rad]";
                tmp = settings.attribute;
                tmp(3) = [];
                att = select_attribute(tstr, tmp);
            case "v"
                ylab = "Velocity [m/s]";
                tmp = settings.attribute;
                tmp(2) = [];
                att = select_attribute(tstr, tmp);
            case "w"
                ylab = "Angular velocity [rad/s]";
                tmp = settings.attribute;
                tmp(2:3) = [];
                att = select_attribute(tstr, tmp);
            case "input"
                ylab = "Controller input [N],[Nm]";
                att = "";
            case "inner_input"
                ylab = "Transmitter input [N],[Nm]";
                att = "";
            case "inner_input1:4"
                ylab = "Transmitter input [N], [Nm]";
                att = "";
            case "p1-p2"
                xlab = "$x$ [m]";
                ylab = "$y$ [m]";
                fcolor = 0;
                att = select_attribute(tstr, settings.attribute);
            case "p1-p2-p3"
                xlab = "$x$ [m]";
                ylab = "$y$ [m]";
                zlab = "$z$ [m]";
                fcolor = 0;
                att = select_attribute(tstr, settings.attribute);
            case "controller.result.xd1:3"
                ylab = "Reference position $x_d$ [m]";
                att = "";

            otherwise
                if contains(tstr, 'input')   % 知らない"input"用
                    if contains(tstr, '2:4'), ylab = "Torque input [Nm]";
                    else                    , ylab = "Input [N] [Nm]"; end
                    att = "";
                else
                    ylab = tstr;
                    att = select_attribute(tstr, settings.attribute);
                end
        end
        logger.plot({settings.agent_id, tstr, att}, ...
            'fig_num',i, 'color',fcolor, "phase",settings.phase, ...
            'FontSize',settings.fontsize, 'Linewidth',settings.linewidth)

        fig = gcf;
        ax = gca;

        chars = string(split(att, ""));
        chars(chars == "") = [];
        switch tstr
            case "p1-p2"
                set(ax.XLabel, 'String', xlab, 'Interpreter','latex')
                set(ax.YLabel, 'String', ylab, 'Interpreter','latex')
                est_data = logger.data(1,"p","e","phase",settings.phase);
                ref_data = logger.data(1,"p","r","phase",settings.phase);
                data = [est_data;ref_data];
                xlim([min(data(:,1)) max(data(:,1))])
                ylim([min(data(:,2)) max(data(:,2))])
            case "p1-p2-p3"
                set(ax.XLabel, 'String', xlab, 'Interpreter','latex')
                set(ax.YLabel, 'String', ylab, 'Interpreter','latex')
                set(ax.ZLabel, 'String', zlab, 'Interpreter','latex')
                est_data = logger.data(1,"p","e","phase",settings.phase);
                ref_data = logger.data(1,"p","r","phase",settings.phase);
                data = [est_data;ref_data];
                xlim([min(data(:,1)) max(data(:,1))])
                ylim([min(data(:,2)) max(data(:,2))])
                zlim([min(data(:,3)) max(data(:,3))])
            case "inner_input1:4"
                set(ax.YLabel, 'String', ylab, 'Interpreter','latex')
                plegend = set_legend(tstr, chars);
                set(ax.Legend, 'String', plegend, 'Interpreter','latex');
                data = logger.data(1,tstr,"","phase",settings.phase);
                y_min=0; y_max=0;
                for j=1:size(data,2)
                    if y_min>min(data(:,j)), y_min=min(data(:,j)); end
                    if y_max<max(data(:,j)), y_max=max(data(:,j)); end
                end
                ylim([y_min y_max])
            case "p"
                set(ax.YLabel, 'String', ylab, 'Interpreter','latex')
                plegend = set_legend(tstr, chars);
                set(ax.Legend, 'String', plegend, 'Interpreter','latex');
                est_data = logger.data(1,tstr,"e","phase",settings.phase);
                ref_data = logger.data(1,tstr,"r","phase",settings.phase);
                data = [est_data;ref_data];
                y_min=0; y_max=0;
                for j=1:size(est_data,2)
                    if y_min>min(data(:,j)), y_min=min(data(:,j)); end
                    if y_max<max(data(:,j)), y_max=max(data(:,j)); end
                end
                ylim([y_min y_max])

            case "controller.result.xd1:3"
                set(ax.YLabel, 'String', ylab, 'Interpreter','latex')
                cr = logger.Data.agent(settings.agent_id).controller.result;
                N  = numel(cr);
                xd = zeros(N,3);
                for k = 1:N
                    xd(k,:) = cr{k}.xd(1:3).';
                end
                t = logger.Data.t(1:N);
                plot(ax, t, xd(:,1), t, xd(:,2), t, xd(:,3), 'LineWidth', settings.linewidth)
                grid(ax,'on')
                legend(ax, {'$x_d$','$y_d$','$z_d$'}, 'Interpreter','latex', 'FontSize', settings.legend_fontsize)
                ylim(ax, [-1.5 1.5])

            otherwise
                if contains(tstr, '2:4')
                    set(ax.YLabel, 'String', ylab, 'Interpreter','latex')
                    plegend = set_legend(tstr, chars);
                    set(ax.Legend, 'String', plegend, 'Interpreter','latex');
                    h = findobj(ax, 'Type', 'line');
                    set(h(1), 'Color', [0.4940, 0.1840, 0.5560])
                    set(h(2), 'Color', [0.9290, 0.6940, 0.1250])
                    set(h(3), 'Color', [0.8500, 0.3250, 0.0980])
                    data = logger.data(1,tstr,"e","phase",settings.phase);
                    y_min=0; y_max=0;
                    for j=1:size(data,2)
                        if y_min>min(data(:,j)), y_min=min(data(:,j)); end
                        if y_max<max(data(:,j)), y_max=max(data(:,j)); end
                    end
                    if y_min==y_max, y_max=y_max+1; end
                    ylim([y_min y_max])
                else
                    set(ax.YLabel, 'String', ylab, 'Interpreter','latex')
                    plegend = set_legend(tstr, chars);
                    set(ax.Legend, 'String', plegend, 'Interpreter','latex');
                    if att == ""
                        data = logger.data(1,tstr,"","phase",settings.phase);
                    else
                        data = logger.data(1,tstr,att,"phase",settings.phase);
                    end
                    y_min=0; y_max=0;
                    for j=1:size(data,2)
                        if y_min>min(data(:,j)), y_min=min(data(:,j)); end
                        if y_max<max(data(:,j)), y_max=max(data(:,j)); end
                    end
                    if y_min==y_max, y_max=y_max+0.000000001; end
                    ylim([y_min y_max])
                end
        end
    end

    % ========== 共通フッター（タイトル・凡例位置・列数・保存） ==========
    if settings.ftitle == 0
        set(ax.Title, 'String', [])
    end
    if ~isempty(ax.Legend)
        nLeg = numel(ax.Legend.String);
        set(ax.Legend, 'Location','southeast', 'FontSize',settings.legend_fontsize, ...
            'NumColumns', 1 + (nLeg > settings.legend_ncol_th));   % 4より多いときだけ2列
    end

    figname_att = erase(char(tstr), ':');
    start_idx = strfind(figname_att, 'result.');
    if ~isempty(start_idx)
        figname_att = figname_att(start_idx(1) + length('result.') : end);
    end
    save_fig(fig, settings, filename, figname_att);
end
end


%% Local functions

function tf = is_sensor_output(name)
% sensor.result.output の列を実データとして読むターゲット名かどうか
tf = any(string(name) == ["sensor.p", "sensor.pL", "sensor.pT"]);
end

function tf = is_theat(name)
% theatx / theaty のターゲット名かどうか
tf = any(string(name) == ["controller.result.theatx", "controller.result.theaty"]);
end

function data = get_target_data(logger, name, att, settings)
% 通常は logger.data をそのまま使う。
% "sensor.p" / "sensor.pL" / "sensor.pT" は sensor.result.output の列を実データとして読む。
%   sensor.p  : 1〜3列 (ドローン位置)
%   sensor.pL : 7〜9列 (牽引物位置)
%   sensor.pT : 10〜12列 (紐の向き, 単位ベクトル)
% "controller.result.theatx/theaty" は記録がなければ pT から求める (get_theat_data)
name = string(name);
if is_theat(name)
    data = get_theat_data(logger, name, settings);
    return
end
cols = [];
switch name
    case "sensor.p",  cols = 1:3;
    case "sensor.pL", cols = 7:9;
    case "sensor.pT", cols = 10:12;
end
if isempty(cols)
    data = logger.data(1, name, att, "phase", settings.phase);
else
    so   = logger.data(1, "sensor.result.output", "s", "phase", settings.phase);
    data = so(:, cols);
end
end

function [ang, src] = get_theat_data(logger, name, settings)
% theatx / theaty の角度 [deg] を返す。
%   記録がある点: 記録値 (settings.theat_unit が "rad" なら deg に変換)
%   記録がない点 (NaN, またはフィールドなし): estimator.result.state.pT から
%       theatx = atan2d(pT(1), -pT(3)),  theaty = atan2d(pT(2), -pT(3))
%   src: 凡例用の文字列 (記録値 / pT から計算 / 記録値+pTで補完)
name = string(name);
fld  = erase(name, "controller.result.");          % "theatx" or "theaty"
if fld == "theatx", comp = 1; else, comp = 2; end

cr = logger.Data.agent(settings.agent_id).controller.result;
n  = find(~cellfun(@isempty, cr), 1, 'last');
rec = nan(n,1);
for k = 1:n
    if isfield(cr{k}, fld) && ~isempty(cr{k}.(fld)), rec(k) = cr{k}.(fld)(1); end
end
if isfield(settings, 'theat_unit') && string(settings.theat_unit) == "rad"
    rec = rad2deg(rec);
end

% 記録がない点を pT から求める
miss = isnan(rec);
ang  = rec;
if any(miss)
    pT = nan(n,3);
    er = logger.Data.agent(settings.agent_id).estimator.result;
    for k = 1:min(n, numel(er))
        if ~isempty(er{k}) && isfield(er{k}, 'state') ...
                && isprop(er{k}.state, 'pT') && ~isempty(er{k}.state.pT)
            pT(k,:) = er{k}.state.pT(:).';
        end
    end
    calc = atan2d(pT(:,comp), -pT(:,3));
    ang(miss) = calc(miss);
end

% phase 区間(空回しの先頭4つは除く)に切り出す
mask = false(n,1);
if isempty(settings.phase)
    mask(:) = true;
else
    ph  = char(logger.Data.phase(1:n));
    ids = ismember(ph(:), char(settings.phase));
    i1  = find(ids(5:end), 1);
    i2  = find(ids(5:end), 1, 'last');
    if ~isempty(i1), mask(4+i1 : 4+i2) = true; end
end
ang = ang(mask);

% 凡例の元データの種類
if all(miss)
    src = fld + " (from pT)";
elseif any(miss)
    src = fld + " (log + pT)";
else
    src = fld + " (log)";
end
end

function save_fig(fig, settings, filename, figname_att)
% settings.fsave に従って図を保存する (0なら保存しない)
if settings.fsave < 1 || settings.fsave > 5, return; end
if ~exist(settings.savefolder, 'dir'), mkdir(settings.savefolder); end
exts = {'.fig','.png','.jpg','.pdf','.eps'};
if isfield(settings, 'savename') && (ischar(settings.savename) || isstring(settings.savename))
    base = char(settings.savename);
else
    base = erase(char(filename), '.mat');
end
str = [char(settings.savefolder), '\', base, '_', figname_att, exts{settings.fsave}];
if settings.fsave == 1
    savefig(fig, str);
else
    exportgraphics(fig, str);
end
end

function phase = norm_phase(phase)
% 空文字・空配列のphaseは [] (全区間) にそろえる
if isempty(phase) || all(strlength(string(phase)) == 0)
    phase = [];
end
end

function cols = distinguishable_colors_simple(n)
% n 本の線に別々の色を返す。7色までは MATLAB 標準の lines を使い、
% それを超える場合は HSV で色相を等間隔に振る。
if n <= 7
    cols = lines(max(n, 1));
else
    h = linspace(0, 1, n + 1).';  h(end) = [];
    cols = hsv2rgb([h, 0.75*ones(n,1), 0.85*ones(n,1)]);
end
end

function t = get_phase_time(logger, phase, N)
% LOGGERクラス内部(C_Logger_Plot.get_data_range)と同じロジックで
% phaseに対応する正しい時刻範囲を取得する
if nargin < 3
    N = [];
end

if isempty(phase)
    dataRange = 1:length(logger.Data.t);
else
    phaseString = char(phase);
    ids = contains(string(char(logger.Data.phase)), string(phaseString(:)));
    dataRange = 4 + find(ids(5:end), 1):4 + find(ids(5:end), 1, 'last'); % 空回しの4つ分を除く
end

t = logger.Data.t(dataRange);
t = t(:);

% 念のため、取得したデータ数と一致するか確認
if ~isempty(N) && numel(t) ~= N
    warning('get_phase_time:mismatch', ...
        'phase="%s"から計算した時刻の数(%d)がデータ数(%d)と一致しません。先頭からの切り出しにフォールバックします。', ...
        string(phase), numel(t), N);
    t = logger.Data.t(1:N);
end
end

function att = select_attribute(target, attribute)
text = cell(1, 4);
text{1} = ['\n<キーボードで「', char(target), '」用の値の種類を入力>\n'];
text{2} = ['   {', char(strjoin(attribute, "")), '}が使えます  '];
if length(attribute) == 4
    text{3} = ['例）', char(attribute(1)), ', ', [char(attribute(1)), char(attribute(2))], ...
        ', ', [char(attribute(1)), char(attribute(2)), char(attribute(3))],...
        ', ', [char(attribute(1)), char(attribute(2)), char(attribute(3)), char(attribute(4))],'\n'];
elseif length(attribute) == 3
    text{3} = ['例）', char(attribute(1)), ', ', [char(attribute(1)), char(attribute(2))], ...
        ', ', [char(attribute(1)), char(attribute(2)), char(attribute(3))], '\n'];
elseif length(attribute) == 2
    text{3} = ['例）', char(attribute(1)), ', ', [char(attribute(1)), char(attribute(2))], '\n'];
else
    text{3} = ['例）', char(attribute(1)), '\n'];
end
text{4} = 'Input attribute: ';
fprintf([text{1:3}])
while true
    att = string(input([text{4}], 's'));
    chars = string(split(att, ""));
    chars(chars == "") = [];
    if all(ismember(chars, attribute))
        break;
    else
        fprintf('!!!%s is incorrect!!! ', att)
    end
end
end

function lgd = set_legend(target, chars)
% 単一フィールド用の凡例 (重ね書きでは使わない)
att_map = containers.Map({'e', 's', 'r', 'p'},...
    {'est.', 'sen.', 'ref.', 'true'});
legend_num = numel(chars) * 3;
lgd = cell(1, legend_num);
switch target
    case "p"
        for i=1:numel(chars)
            lgd{3*i-2} = "$x$ " + att_map(chars(i));
            lgd{3*i-1} = "$y$ " + att_map(chars(i));
            lgd{3*i}   = "$z$ " + att_map(chars(i));
        end
    case "v"
        for i=1:numel(chars)
            lgd{3*i-2} = "$v_x$ " + att_map(chars(i));
            lgd{3*i-1} = "$v_y$ " + att_map(chars(i));
            lgd{3*i}   = "$v_z$ " + att_map(chars(i));
        end
    case "q"
        for i=1:numel(chars)
            lgd{3*i-2} = "$\theta_{roll}$ " + att_map(chars(i));
            lgd{3*i-1} = "$\theta_{pitch}$ " + att_map(chars(i));
            lgd{3*i}   = "$\theta_{yaw}$ " + att_map(chars(i));
        end
    case "w"
        for i=1:numel(chars)
            lgd{3*i-2} = "$\omega_{roll}$ " + att_map(chars(i));
            lgd{3*i-1} = "$\omega_{pitch}$ " + att_map(chars(i));
            lgd{3*i}   = "$\omega_{yaw}$ " + att_map(chars(i));
        end
    case "input"
        lgd{1} = "$u_{thrust}$";
        lgd{2} = "$u_{roll}$";
        lgd{3} = "$u_{pitch}$";
        lgd{4} = "$u_{yaw}$";
    case "input2:4"
        lgd{1} = "$u_{roll}$";
        lgd{2} = "$u_{pitch}$";
        lgd{3} = "$u_{yaw}$";
    case "inner_input1:4"
        lgd{1} = "$u_{roll}$";
        lgd{2} = "$u_{pitch}$";
        lgd{3} = "$u_{thrust}$";
        lgd{4} = "$u_{yaw}$";
    otherwise
        for i=1:legend_num, lgd{i} = string(i); end % 例外が入ってきたら適当に入れる
end
end