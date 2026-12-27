function motm_make_slide_plots(dataDir, outDir)
%MOTM_MAKE_SLIDE_PLOTS  larger-font variants of the acceleration comparison, the K4 vF=0.3 acceleration trace and the compute-time comparison
%   for projected slides (same data and style as motm_make_plots, no long in-figure titles). Output: figures/slayt/*.png
    if nargin < 1, dataDir = fullfile(getenv('HOME'), 'omron_ws', 'progress_report', 'data'); end
    if nargin < 2, outDir = fullfile(dataDir, '..', 'figures', 'slayt'); end
    if ~isfolder(outDir), mkdir(outDir); end
    S = motm_plot_style(); S.fs = 15; T = readtable(fullfile(dataDir, 'phase4_first_eval.csv'));
    ctl = S.ctrl(1:5); n = 5; vfs = [0.2 0.3 0.4];
    get = @(c, v, col) T.(col)(strcmp(T.controller, c) & abs(T.vF - v) < 1e-9);
    % ---- acceleration ----
    f = fig(1200, 330); tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    scol = [0.70 0.80 0.92; 0.30 0.52 0.78; 0.07 0.20 0.45];
    for k = 1:3
        ax = nexttile(tl); hold(ax, 'on'); A = zeros(n, 3);
        for i = 1:n, A(i, :) = [get(ctl{i}, vfs(k), 'acc_mean'), get(ctl{i}, vfs(k), 'acc_p95'), get(ctl{i}, vfs(k), 'acc_max')]; end
        b = bar(ax, A, 'grouped');
        for s = 1:3, b(s).FaceColor = scol(s, :); b(s).EdgeColor = 'none'; end
        yline(ax, 2, '--', 'Color', [0.6 0 0], 'LineWidth', 1.8, 'DisplayName', '2 m/s² hedef');
        dn = {'ortalama', 'p95', 'maksimum'}; for s = 1:3, b(s).DisplayName = dn{s}; end
        S.apply(ax); set(ax, 'XTick', 1:n, 'XTickLabel', {'K1', 'K2', 'K3', 'K4', 'K5'}, 'FontSize', 15); ylim(ax, [0 24]);
        for i = 1:n, text(ax, b(3).XEndPoints(i), A(i, 3), sprintf('%.1f', A(i, 3)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 13); end
        title(ax, sprintf('v_F = %.1f m/s', vfs(k)), 'FontWeight', 'normal', 'FontSize', 16);
        if k == 1, ylabel(ax, '|a| [m/s²]', 'FontSize', 15); legend(ax, 'Location', 'northwest', 'Box', 'off', 'FontSize', 13); end
    end
    save(f, fullfile(outDir, 'ivme_karsilastirma.png'));
    % ---- compute time ----
    f = fig(1200, 430); tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    for k = 1:3
        ax = nexttile(tl); hold(ax, 'on'); C = zeros(n, 2);
        for i = 1:n, C(i, :) = [get(ctl{i}, vfs(k), 'compute_ms_mean'), get(ctl{i}, vfs(k), 'compute_ms_p95')]; end
        b = bar(ax, C, 'grouped'); b(1).FaceColor = [0.55 0.75 0.55]; b(2).FaceColor = [0.12 0.45 0.20]; b(1).EdgeColor = 'none'; b(2).EdgeColor = 'none';
        yline(ax, 20, '--', 'Color', [0.6 0 0], 'LineWidth', 1.8, 'DisplayName', '20 ms kontrol periyodu');
        b(1).DisplayName = 'ortalama'; b(2).DisplayName = 'p95';
        S.apply(ax); set(ax, 'XTick', 1:n, 'XTickLabel', {'K1', 'K2', 'K3', 'K4', 'K5'}, 'FontSize', 16); ylim(ax, [0 26]);
        for i = 1:n, text(ax, b(2).XEndPoints(i), C(i, 2), sprintf('%.1f', C(i, 2)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 14); end
        title(ax, sprintf('v_F = %.1f m/s', vfs(k)), 'FontWeight', 'normal', 'FontSize', 17);
        if k == 1, ylabel(ax, 'Hesap süresi [ms]', 'FontSize', 16); legend(ax, 'Location', 'northeast', 'Box', 'off', 'FontSize', 14); end
    end
    save(f, fullfile(outDir, 'hesap_suresi_karsilastirma.png'));
    % ---- K4, vF = 0.3: acceleration vs time ----
    D = readtable(fullfile(dataDir, 'streams', 'E_k4_mpc_0.3.csv')); ci = 4;
    sel = D.phase >= 2 & D.phase <= 5; ts = D.t(sel); phs = D.phase(sel); a = D.acc_norm; p95 = prctile(a(sel), 95);
    f = fig(1000, 330); ax = axes(f); hold(ax, 'on');
    plot(ax, ts, a(sel), 'Color', S.col(ci, :), 'LineWidth', 1.8);
    S.apply(ax); set(ax, 'FontSize', 15); xlabel(ax, 'Zaman t [s]', 'FontSize', 15); ylabel(ax, 'TCP ivmesi |a| [m/s²]', 'FontSize', 15); xlim(ax, [ts(1) ts(end)]);
    yline(ax, 2, '--', '2 m/s²', 'Color', [0.6 0 0], 'LineWidth', 1.8, 'LabelHorizontalAlignment', 'left', 'FontSize', 14);
    [amax, im] = max(a(sel)); plot(ax, ts(im), amax, 'v', 'Color', 'k', 'MarkerFaceColor', 'k', 'MarkerSize', 8);
    text(ax, ts(im), amax, sprintf('max = %.1f m/s²  ', amax), 'FontSize', 14, 'VerticalAlignment', 'middle', 'HorizontalAlignment', 'right');
    ylim(ax, [0 amax * 1.2]);
    motm_phase_shade(ax, ts, phs, S, false);
    % phase names (bigger, only wide phases)
    idx = [1; find(diff(phs(:)) ~= 0) + 1; numel(ts) + 1];
    for i = 1:numel(idx) - 1
        p = phs(idx(i)); t0 = ts(idx(i)); t1 = ts(min(idx(i + 1), numel(ts)));
        if t1 - t0 > 0.8, text(ax, (t0 + t1) / 2, amax * 1.2, S.phaseName{p + 1}, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', 'FontSize', 13, 'Color', [0.3 0.3 0.3]); end
    end
    save(f, fullfile(outDir, 'k4_0.3_ivme_zaman.png'));
    fprintf('slide plots written to %s\n', outDir);
end
function f = fig(w, h)
    f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 w h]);
    try, theme(f, 'light'); catch, end
    f.Color = 'w';
end
function save(f, path)
    exportgraphics(f, path, 'Resolution', 200); close(f);
end
