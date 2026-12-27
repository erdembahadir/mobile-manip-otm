function P = motm_params_common()
%MOTM_PARAMS_COMMON  Parameters SHARED by all reference/K1..K5 controllers (the task layer): path, target sequence, orientation, clamps.
%   (Per-controller parameters live in <controller>_params.m, which starts from this struct.)
    P.y_path       = 0.0;      % m (odom): the line the base follows
    P.lift         = 0.12;     % m above the object / drop pose before descending
    P.reach_switch = 0.85;     % m: CARRY switches from the lifted hold to the drop pose when it is this close (horizontal, arm base)
    P.off_x        = 0.0;      % m: TEST ONLY, aim offset on the object (the Python controller reads it from the task manager)
    P.k_y          = 1.0;      % heading reference per lateral error [rad/m]
    P.k_h          = 2.0;      % omega per heading error [1/s]
    P.theta_max    = 0.25;     % rad: limit of the heading reference
    P.kp_pos       = 4.0;      % 1/s  TCP position error gain
    P.kp_rot       = 3.0;      % 1/s  orientation error gain
    P.lam          = 0.06;     % DLS damping
    P.vmax         = 0.9;      % rad/s joint rate limit (counted when it clamps)
    P.q_ready_gain = 3.0;      % 1/s  arm goes to the ready pose in IDLE/APPROACH
    P.jl_margin    = 0.01;     % rad: joint-limit clamp margin inside the (limit - 0.02) soft limits
    P.soft_limit   = 0.02;     % rad: soft limit = URDF limit -/+ this
    P.R_down       = [0 1 0; 1 0 0; 0 0 -1];     % gripper pointing down, finger-opening axis along +y (columns = [0 1 0], [1 0 0], [0 0 -1])
    P.omega_max    = 0.8;      % rad/s base yaw-rate bound where omega is an optimisation variable (K2..K5)
    P.damper_rho_i = 0.35;     % rad: velocity dampers start this far from a soft joint limit (K3, K4 bounds)
    P.damper_rho_s = 0.03;     % rad: ... and reach zero velocity this far from it
    P.damper_xi    = 1.0;      % 1/s damper gain
    P.Ts           = 0.02;     % s control period
    P.q_ready      = motm_ready_pose();          % from platform_params.yaml
end
