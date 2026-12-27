function P = k3_params()
%K3_PARAMS  K3 reactive QP (FIRST version, not tuned).
    P = motm_params_common();
    P.w_omega = 5.0;       % pull of omega toward the line-following value
    P.w_q = 0.01;          % joint velocity regularisation
    P.w_slack = 1.0e3;     % slack weight (task rows should be met almost exactly)
    P.k_m = 0.5;           % manipulability-gradient gain
end
