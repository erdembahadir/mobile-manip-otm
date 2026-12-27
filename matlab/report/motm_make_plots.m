function motm_make_plots(dataDir, figDir)
%MOTM_MAKE_PLOTS  report plots from progress_report/data (phase4_first_eval.csv + streams/*.csv). Turkish axis labels, one style.
%   per controller and vF: TCP-hedef hatasi (faz golgeli), eklem hizlari, TCP ivmesi (faz golgeli)
%   comparison: kavrama hatasi, ivme (mean/p95/max, 2 m/s^2 hedef cizgisi), kontrolcu hesap suresi (mean/p95)
    if nargin < 1, dataDir = fullfile(getenv('HOME'), 'omron_ws', 'progress_report', 'data'); end
    if nargin < 2, figDir = fullfile(dataDir, '..', 'figures'); end
    S = motm_plot_style(); T = readtable(fullfile(dataDir, 'phase4_first_eval.csv'));
    set(0, 'DefaultFigureVisible', 'off');
    pc = fullfile(figDir, 'per_controller'); if ~isfolder(pc), mkdir(pc); end
    vfs = [0.2 0.3 0.4];
    for ci = 1:5
        for v = vfs
            tag = sprintf('E_%s_%.1f', S.ctrl{ci}, v);
            D = readtable(fullfile(dataDir, 'streams', [tag '.csv']));
            perController(D, S, ci, v, pc);
        end
    end
    comparison(T, S, vfs, figDir);
    fprintf('plots written to %s\n', figDir);
end

function perController(D, S, ci, v, outDir)
    t = D.t; ph = D.phase; name = S.labelPlain{ci};
    tcp = [D.tcp_x D.tcp_y D.tcp_z]; obj = [D.obj_x D.obj_y D.obj_z]; tgt = [D.target_x D.target_y D.target_z];
    err = nan(size(t));
    m = ph == 2 | ph == 3; err(m) = vecnorm(tcp(m, :) - obj(m, :), 2, 2) * 1e3;
    m = ph == 4 | ph == 5; err(m) = vecnorm(tcp(m, :) - tgt(m, :), 2, 2) * 1e3;
    sel = ph >= 2 & ph <= 5; ts = t(sel); phs = ph(sel);
    f = fig(900, 360);
    ax = axes(f); semilogy(ax, ts, max(err(sel), 1e-2), 'Color', S.col(ci, :), 'LineWidth', 1.4); hold(ax, 'on');
    S.apply(ax); xlabel(ax, 'Zaman t [s]'); ylabel(ax, 'TCP–hedef hatası [mm]');
    ylim(ax, [1e-1 5e3]); xlim(ax, [ts(1) ts(end)]);
    yline(ax, 10, '--', 'Kavrama toleransı 10 mm', 'Color', [0.6 0 0], 'LabelHorizontalAlignment', 'left', 'FontSize', 8);
    title(ax, sprintf('%s, v_F = %.1f m/s: TCP–hedef hatası (REACH/GRASP: küp, CARRY/PLACE: tepsi)', name, v), 'FontWeight', 'normal', 'FontSize', 10);
    motm_phase_shade(ax, ts, phs, S);
    save(f, fullfile(outDir, sprintf('%s_%.1f_hata.png', S.ctrl{ci}, v)));

    f = fig(900, 360); ax = axes(f); hold(ax, 'on');
    qd = [D.qd1 D.qd2 D.qd3 D.qd4 D.qd5 D.qd6];
    c6 = lines(6);
    for j = 1:6, plot(ax, ts, qd(sel, j), 'Color', c6(j, :), 'LineWidth', 1.0); end
    S.apply(ax); xlabel(ax, 'Zaman t [s]'); ylabel(ax, 'Eklem hızı  q̇  [rad/s]'); xlim(ax, [ts(1) ts(end)]);
    legend(ax, {'q̇_1', 'q̇_2', 'q̇_3', 'q̇_4', 'q̇_5', 'q̇_6'}, 'Location', 'eastoutside', 'Box', 'off');
    title(ax, sprintf('%s, v_F = %.1f m/s: eklem hızları (ölçülen)', name, v), 'FontWeight', 'normal', 'FontSize', 10);
    motm_phase_shade(ax, ts, phs, S);
    save(f, fullfile(outDir, sprintf('%s_%.1f_eklem_hizlari.png', S.ctrl{ci}, v)));

    f = fig(900, 360); ax = axes(f); hold(ax, 'on');
    a = D.acc_norm; p95 = prctile(a(sel), 95);
    plot(ax, ts, a(sel), 'Color', S.col(ci, :), 'LineWidth', 1.2);
    S.apply(ax); xlabel(ax, 'Zaman t [s]'); ylabel(ax, 'TCP ivmesi |a| [m/s²]'); xlim(ax, [ts(1) ts(end)]);
    yline(ax, 2, '--', 'Öneri hedefi 2 m/s²', 'Color', [0.6 0 0], 'LabelHorizontalAlignment', 'left', 'FontSize', 8);
    yline(ax, p95, ':', sprintf('p95 = %.2f', p95), 'Color', [0.2 0.2 0.2], 'LabelHorizontalAlignment', 'right', 'FontSize', 8);
    [amax, im] = max(a(sel));
    plot(ax, ts(im), amax, 'v', 'Color', 'k', 'MarkerFaceColor', 'k', 'MarkerSize', 5);
    ha = 'left'; if ts(im) > mean(ts([1 end])), ha = 'right'; end
    text(ax, ts(im), amax, sprintf('  max = %.1f m/s² (t = %.2f s)  ', amax, ts(im)), 'FontSize', 8, 'VerticalAlignment', 'bottom', 'HorizontalAlignment', ha);
    ylim(ax, [0 max(amax * 1.15, 2.5)]);
    title(ax, sprintf('%s, v_F = %.1f m/s: TCP ivmesi (odom çerçevesi, Savitzky–Golay 0.18 s)', name, v), 'FontWeight', 'normal', 'FontSize', 10);
    motm_phase_shade(ax, ts, phs, S);
    save(f, fullfile(outDir, sprintf('%s_%.1f_ivme.png', S.ctrl{ci}, v)));
end

function comparison(T, S, vfs, figDir)
    ctl = S.ctrl(1:5); n = numel(ctl);
    get = @(c, v, col) T.(col)(strcmp(T.controller, c) & abs(T.vF - v) < 1e-9);
    % ---- grasp error ----
    f = fig(900, 400); ax = axes(f); hold(ax, 'on'); B = zeros(n, 3);
    for i = 1:n, for k = 1:3, B(i, k) = get(ctl{i}, vfs(k), 'grasp_err_decision_mm'); end, end
    b = bar(ax, B, 'grouped'); vcol = [0.75 0.85 0.95; 0.35 0.60 0.85; 0.08 0.30 0.60];
    for k = 1:3, b(k).FaceColor = vcol(k, :); b(k).EdgeColor = 'none'; end
    yline(ax, 10, '--', 'Tolerans 10 mm', 'Color', [0.6 0 0], 'LabelHorizontalAlignment', 'left', 'FontSize', 8);
    S.apply(ax); set(ax, 'XTick', 1:n, 'XTickLabel', S.labelPlain(1:n)); ylabel(ax, 'Kavrama kararındaki TCP–küp hatası [mm]');
    legend(ax, arrayfun(@(v) sprintf('v_F = %.1f m/s', v), vfs, 'UniformOutput', false), 'Location', 'northeast', 'Box', 'off');
    for k = 1:3, for i = 1:n, text(ax, b(k).XEndPoints(i), B(i, k), sprintf('%.1f', B(i, k)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 7); end, end
    ylim(ax, [0 11.5]); title(ax, 'Kavrama hatası: kontrolcü ve v_F karşılaştırması (statik küp, gürültüsüz)', 'FontWeight', 'normal', 'FontSize', 10);
    save(f, fullfile(figDir, 'karsilastirma_kavrama_hatasi.png'));

    % ---- acceleration: mean / p95 / max, one panel per vF ----
    f = fig(1200, 400); tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    scol = [0.70 0.80 0.92; 0.30 0.52 0.78; 0.07 0.20 0.45];
    for k = 1:3
        ax = nexttile(tl); hold(ax, 'on'); A = zeros(n, 3);
        for i = 1:n
            A(i, :) = [get(ctl{i}, vfs(k), 'acc_mean'), get(ctl{i}, vfs(k), 'acc_p95'), get(ctl{i}, vfs(k), 'acc_max')];
        end
        b = bar(ax, A, 'grouped');
        for s = 1:3, b(s).FaceColor = scol(s, :); b(s).EdgeColor = 'none'; end
        yline(ax, 2, '--', 'Color', [0.6 0 0], 'LineWidth', 1.2, 'DisplayName', '2 m/s² hedef');
        dn = {'ortalama', 'p95', 'maksimum'}; for s = 1:3, b(s).DisplayName = dn{s}; end
        S.apply(ax); set(ax, 'XTick', 1:n, 'XTickLabel', {'K1', 'K2', 'K3', 'K4', 'K5'}); ylim(ax, [0 22]);
        for s = 1:3, for i = 1:n, text(ax, b(s).XEndPoints(i), A(i, s), sprintf('%.1f', A(i, s)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 6.5); end, end
        title(ax, sprintf('v_F = %.1f m/s', vfs(k)), 'FontWeight', 'normal', 'FontSize', 10);
        if k == 1, ylabel(ax, 'TCP ivmesi |a| [m/s²]'); legend(ax, 'Location', 'northwest', 'Box', 'off'); end
    end
    title(tl, 'TCP ivmesi (REACH–PLACE): ortalama, 95. yüzdelik ve maksimum — maksimumlar hedef anahtarlamalarındaki kısa geçişlerdir', 'FontSize', 10);
    save(f, fullfile(figDir, 'karsilastirma_ivme.png'));

    % ---- compute time: mean / p95 ----
    f = fig(1200, 400); tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    for k = 1:3
        ax = nexttile(tl); hold(ax, 'on'); C = zeros(n, 2);
        for i = 1:n, C(i, :) = [get(ctl{i}, vfs(k), 'compute_ms_mean'), get(ctl{i}, vfs(k), 'compute_ms_p95')]; end
        b = bar(ax, C, 'grouped'); b(1).FaceColor = [0.55 0.75 0.55]; b(2).FaceColor = [0.12 0.45 0.20]; b(1).EdgeColor = 'none'; b(2).EdgeColor = 'none';
        yline(ax, 20, '--', 'Color', [0.6 0 0], 'DisplayName', '20 ms kontrol periyodu');
        b(1).DisplayName = 'ortalama'; b(2).DisplayName = 'p95';
        S.apply(ax); set(ax, 'XTick', 1:n, 'XTickLabel', {'K1', 'K2', 'K3', 'K4', 'K5'}); ylim(ax, [0 24]);
        for s = 1:2, for i = 1:n, text(ax, b(s).XEndPoints(i), C(i, s), sprintf('%.1f', C(i, s)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 7); end, end
        title(ax, sprintf('v_F = %.1f m/s', vfs(k)), 'FontWeight', 'normal', 'FontSize', 10);
        if k == 1, ylabel(ax, 'Kontrolcü hesap süresi [ms]'); legend(ax, 'Location', 'northeast', 'Box', 'off'); end
    end
    title(tl, 'Kontrolcü hesap süresi (durum alındı → komut hazır); ilk çağrı ısınması (maks. ≈150 ms) dahil değildir', 'FontSize', 10);
    save(f, fullfile(figDir, 'karsilastirma_hesap_suresi.png'));
end

function f = fig(w, h)
    f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 w h]);
    try, theme(f, 'light'); catch, end
    f.Color = 'w';
end
function save(f, path)
    exportgraphics(f, path, 'Resolution', 200); close(f);
end
