function P = k5_params()
%K5_PARAMS  K5 kinematic sliding mode (FIRST version, not tuned).
    P = motm_params_common();
    P.kc = 0.5;                       % null-space joint centering (as K2)
    P.lambda = 2.0;                   % surface: s = e + lambda * int(e)  [1/s]
    P.lambda_e = 3.0;                 % equivalent-control term on e [1/s]
    P.K_pos = 0.3; P.K_rot = 0.3;     % switching gains [m/s], [rad/s]
    P.phi_pos = 0.05; P.phi_rot = 0.1;% boundary-layer thickness (m / rad)
    P.int_max = 0.01;                 % anti-windup bound of int(e) [m s, rad s]
    P.int_zone_pos = 0.05; P.int_zone_rot = 0.3;   % integrate only inside this error zone (conditional integration)
end
