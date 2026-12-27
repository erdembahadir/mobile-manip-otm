classdef K2 < motm.ctrl.Base
%MOTM.CTRL.K2  K2 - whole-body pseudo-inverse with null-space term. Decision variables zeta = [omega; qd1..qd6]; v = vF is a KNOWN feed-forward:
%       zeta = Jr^+ (xd_cmd - Jv*vF) + (I - Jr^+ Jr) z ,   Jr = [Jw J] (6x7, TCP twist per unit [omega, qd]),   Jr^+ damped (DLS) near singularities.
%   xd_cmd = [Kp e_p; Kr e_r] (target static in odom). Null space (1-D): z = [omega_line_following; kc*(q_ready - q)] = joint centering (NOT the
%   manipulability gradient - that one is used in K3). K5 reuses the mapping and replaces xd_cmd.
    methods (Access = protected)
        function xd = taskTwist(obj, s, C) %#ok<INUSL>
            xd = [obj.P.kp_pos * C.e_p; obj.P.kp_rot * C.e_r];
        end
        function [omega, qd] = law(obj, s, C, ph)
            P = obj.P;
            [handled, omega, qd] = obj.commonModes(s, C, ph);
            if handled, obj.afterCommon(); return, end
            xd = obj.taskTwist(s, C);
            [omega, qd] = obj.wholeBody(s, C, xd);
        end
        function afterCommon(~), end
        function [omega, qd] = wholeBody(obj, s, C, xd)
            P = obj.P;
            Jr = [C.Jw, C.J];
            rhs = xd - C.Jv * s.vF;
            Jp = Jr' / (Jr * Jr' + P.lam ^ 2 * eye(6));
            z = [obj.lineFollowing(s); P.kc * (P.q_ready - C.q)];
            zeta = Jp * rhs + (eye(7) - Jp * Jr) * z;
            omega = min(max(zeta(1), -P.omega_max), P.omega_max); qd = zeta(2:7);
            obj.stats.min_manipulability = min(obj.stats.min_manipulability, sqrt(abs(det(C.J * C.J'))));
        end
    end
end
