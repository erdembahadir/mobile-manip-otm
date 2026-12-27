function P = k1_params()
%K1_PARAMS  K1 decoupled PID (FIRST version, not tuned). Starts from motm_params_common.
    P = motm_params_common();
    P.ki_y = 0.05;  P.i_y_max = 0.5;     % base: integral of the lateral error [rad/(m s)], anti-windup bound [m s]
    P.kd_h = 0.05;                        % base: derivative of the heading error
    P.ki_pos = 0.5; P.i_p_max = 0.05;    % arm: integral gain, anti-windup bound [m s]
    P.kd_pos = 0.05; P.d_alpha = 0.8;    % arm: derivative gain and its low-pass coefficient
end
