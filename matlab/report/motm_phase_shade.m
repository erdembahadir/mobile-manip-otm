function motm_phase_shade(ax, t, phase, S, showLabels)
%MOTM_PHASE_SHADE  background bands per task phase (REACH .. PLACE) on the axes ax.
    if nargin < 5, showLabels = true; end
    hold(ax, 'on'); yl = ylim(ax);
    idx = [1; find(diff(phase(:)) ~= 0) + 1; numel(t) + 1];
    for i = 1:numel(idx) - 1
        p = phase(idx(i)); if p < 1 || p > 5, continue, end
        t0 = t(idx(i)); t1 = t(min(idx(i + 1), numel(t)));
        patch(ax, [t0 t1 t1 t0], [yl(1) yl(1) yl(2) yl(2)], S.phaseCol(p + 1, :), 'EdgeColor', 'none', 'FaceAlpha', 1, 'HandleVisibility', 'off');
        if showLabels && p >= 2, text(ax, (t0 + t1) / 2, yl(2), S.phaseName{p + 1}, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', ...
            'FontSize', 8, 'Color', [0.35 0.35 0.35], 'Clipping', 'on'); end
    end
    set(ax, 'Layer', 'top'); ylim(ax, yl);
    ch = ax.Children; isP = arrayfun(@(h) isa(h, 'matlab.graphics.primitive.Patch'), ch);
    ax.Children = [ch(~isP); ch(isP)];          % patches last in the list = drawn at the back
end
