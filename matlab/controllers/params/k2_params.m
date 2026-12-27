function P = k2_params()
%K2_PARAMS  K2 whole-body pseudo-inverse + null space (FIRST version, not tuned).
    P = motm_params_common();
    P.kc = 0.5;       % null-space joint-centering gain [1/s] (toward q_ready)
end
