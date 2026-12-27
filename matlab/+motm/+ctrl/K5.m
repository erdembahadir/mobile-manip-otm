classdef K5 < motm.ctrl.K2
%MOTM.CTRL.K5  K5 - sliding mode control at the KINEMATIC level (the arm interface is velocity, so torque-level SMC does not apply here).
%   Task-space sliding surface s = e + lambda * int(e);  xd_cmd = lambda*e + K*sat(s/phi)   (then s_dot = -K sat(s/phi): the boundary layer phi
%   removes chattering); mapped through the whole-body DLS of K2 (same Jr, Jv, null space).  The target is static in odom (xd = 0).
    properties (Access = private)
        ie, mode_prev
    end
    methods (Access = protected)
        function setupLaw(obj)
            obj.ie = zeros(6, 1); obj.mode_prev = 'ready';
        end
        function afterCommon(obj)
            obj.ie = zeros(6, 1); obj.mode_prev = 'other';
        end
        function xd = taskTwist(obj, ~, C)
            P = obj.P;
            if ~strcmp(obj.mode_prev, 'track'), obj.ie = zeros(6, 1); end
            obj.mode_prev = 'track';
            e = [C.e_p; C.e_r];
            if norm(e(1:3)) < P.int_zone_pos && norm(e(4:6)) < P.int_zone_rot     % conditional integration (anti-windup): only close to the target
                obj.ie = max(min(obj.ie + e * P.Ts, P.int_max), -P.int_max);
            else
                obj.ie = 0.9 * obj.ie;
            end
            sl = e + P.lambda * obj.ie;
            gain = [P.K_pos * ones(3, 1); P.K_rot * ones(3, 1)];
            phi = [P.phi_pos * ones(3, 1); P.phi_rot * ones(3, 1)];
            xd = P.lambda_e * e + gain .* min(max(sl ./ phi, -1), 1);
        end
    end
end
