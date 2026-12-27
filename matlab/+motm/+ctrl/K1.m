classdef K1 < motm.ctrl.Base
%MOTM.CTRL.K1  K1 - decoupled PID. Base: PID on lateral + heading error (line following). Arm: Cartesian PID on the TCP position error + P on the
%   orientation error, mapped to joint velocities by the ARM-ONLY damped Jacobian pseudo-inverse. Base motion enters the arm only as a feed-forward
%   (measured base v, omega) - the two subsystems never share a decision variable (decoupled architecture).
    properties (Access = private)
        iy, eh_prev, ip, ep_prev, dp_f, mode_prev
    end
    methods (Access = protected)
        function setupLaw(obj)
            obj.iy = 0; obj.eh_prev = 0; obj.ip = zeros(3, 1); obj.ep_prev = zeros(3, 1); obj.dp_f = zeros(3, 1); obj.mode_prev = 'ready';
        end
        function [omega, qd] = law(obj, s, C, ph)
            P = obj.P; Ts = P.Ts;
            % ---- base: PID (heading reference from the lateral error) ----
            e_y = P.y_path - s.base_y;
            obj.iy = min(max(obj.iy + e_y * Ts, -P.i_y_max), P.i_y_max);
            th_d = min(max(P.k_y * e_y + P.ki_y * obj.iy, -P.theta_max), P.theta_max);
            e_h = th_d - s.base_theta;
            d_h = (e_h - obj.eh_prev) / Ts; obj.eh_prev = e_h;
            omega = P.k_h * e_h + P.kd_h * d_h;
            [handled, ~, qd] = obj.commonModes(s, C, ph);
            if ph >= 6, omega = 0; end
            if handled, obj.ip = zeros(3, 1); obj.dp_f = zeros(3, 1); obj.mode_prev = C.mode; obj.ep_prev = C.e_p; return, end
            % ---- arm: Cartesian PID ----
            if ~strcmp(obj.mode_prev, 'track'), obj.ip = zeros(3, 1); obj.dp_f = zeros(3, 1); obj.ep_prev = C.e_p; end
            obj.mode_prev = 'track';
            obj.ip = max(min(obj.ip + C.e_p * Ts, P.i_p_max), -P.i_p_max);
            d_raw = (C.e_p - obj.ep_prev) / Ts; obj.ep_prev = C.e_p;
            obj.dp_f = P.d_alpha * obj.dp_f + (1 - P.d_alpha) * d_raw;                 % low-pass filtered derivative
            r = C.tcp_o - [s.base_x; s.base_y; 0];
            v_base = s.base_v * [cos(s.base_theta); sin(s.base_theta); 0] + s.base_omega * cross([0; 0; 1], r);
            v_ff = C.R_oa' * (-v_base); w_ff = C.R_oa' * [0; 0; -s.base_omega];
            twist = [P.kp_pos * C.e_p + P.ki_pos * obj.ip + P.kd_pos * obj.dp_f + v_ff; P.kp_rot * C.e_r + w_ff];
            qd = obj.dls(C.J, twist);
            obj.stats.min_manipulability = min(obj.stats.min_manipulability, sqrt(abs(det(C.J * C.J'))));
        end
    end
end
