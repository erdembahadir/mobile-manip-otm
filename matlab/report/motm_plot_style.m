function S = motm_plot_style()
%MOTM_PLOT_STYLE  one style for all report plots (Turkish axis labels, English technical terms). Returns colours/names; call apply(ax) per axes.
    S.ctrl  = {'k1_pid', 'k2_pinv', 'k3_qp', 'k4_mpc', 'k5_smc', 'k_ref'};
    S.label = {'K1 PID', 'K2 Pseudo-inverse', 'K3 QP', 'K4 MPC', 'K5 SMC', 'k\_ref (referans)'};
    S.labelPlain = {'K1 PID', 'K2 Pseudo-inverse', 'K3 QP', 'K4 MPC', 'K5 SMC', 'k_ref (referans)'};
    S.col = [0.12 0.47 0.71; 0.85 0.33 0.10; 0.17 0.63 0.17; 0.58 0.40 0.74; 0.89 0.47 0.76; 0.45 0.45 0.45];
    S.phaseName = {'IDLE', 'APPROACH', 'REACH', 'GRASP', 'CARRY', 'PLACE', 'DONE', 'FAIL'};
    S.phaseCol  = [1 1 1; 0.93 0.93 0.93; 0.85 0.92 1; 1 0.90 0.80; 0.88 0.97 0.88; 0.95 0.88 0.97; 1 1 1; 1 0.8 0.8];
    S.font = 'Helvetica'; S.fs = 10;
    S.apply = @apply;
    function apply(ax)
        set(ax, 'FontName', S.font, 'FontSize', S.fs, 'Box', 'off', 'LineWidth', 0.8, 'TickDir', 'out', 'XGrid', 'on', 'YGrid', 'on', ...
            'GridAlpha', 0.15, 'Layer', 'top');
    end
end
