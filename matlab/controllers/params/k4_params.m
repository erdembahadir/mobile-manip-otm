function P = k4_params()
%K4_PARAMS  K4 linear MPC (FIRST version, not tuned).
    P = motm_params_common();
    P.N = 10;                        % horizon steps (0.2 s)
    P.q_pos = 400;  P.q_rot = 100;   % stage cost on the position [m^2] / orientation [rad^2] error
    P.q_term = 5;                    % terminal weight factor
    P.r_omega = 5.0; P.r_q = 0.01;   % input cost (omega about the line-following value, joint velocities)
    P.s_omega = 1.0; P.s_q = 0.05;   % input-rate cost
    P.n_hist = 5;  P.v_obj_dead = 1e-3;   % object velocity: LS slope over the last n_hist perceived positions, dead zone [m/s]
end
