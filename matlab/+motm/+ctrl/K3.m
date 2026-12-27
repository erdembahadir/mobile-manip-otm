classdef K3 < motm.ctrl.Base
%MOTM.CTRL.K3  K3 - reactive QP (Haviland/NEO style), one QP per step.
%   variables  zeta = [omega; qd1..qd6; slack(6)]
%   minimise   1/2 zeta' Q zeta + c' zeta :  Q = diag(w_omega, w_q*I6, w_s*I6),  c = [-w_omega*omega_line; -k_m*grad(manipulability); 0]
%              (omega is pulled toward the line-following value; the arm maximises manipulability; the slack is weighted heavily)
%   subject to Jr*[omega; qd] + slack = xd_cmd - Jv*vF           (xd_cmd = [Kp e_p; Kr e_r]; v = vF is a known feed-forward)
%              velocity bounds, with velocity dampers near the soft joint limits;  |omega| <= omega_max
%   solver: quadprog (Optimization Toolbox, interior-point-convex). Infeasible/failed QP -> the K2-type DLS solution for that step (counted).
    properties (Access = private)
        opts
    end
    methods (Access = protected)
        function setupLaw(obj)
            obj.opts = optimoptions('quadprog', 'Display', 'off');
            obj.stats.qp_fail = 0; obj.stats.qp_iter_max = 0;
        end
        function [omega, qd] = law(obj, s, C, ph)
            P = obj.P;
            [handled, omega, qd] = obj.commonModes(s, C, ph);
            if handled, return, end
            xd = [P.kp_pos * C.e_p; P.kp_rot * C.e_r];
            Jr = [C.Jw, C.J]; rhs = xd - C.Jv * s.vF;
            g = obj.manipGrad(C.q, C.J);
            Q = diag([P.w_omega; P.w_q * ones(6, 1); P.w_slack * ones(6, 1)]);
            c = [-P.w_omega * obj.lineFollowing(s); -P.k_m * g; zeros(6, 1)];
            [lb, ub] = obj.velBounds(C.q);
            lbz = [-P.omega_max; lb; -inf(6, 1)]; ubz = [P.omega_max; ub; inf(6, 1)];
            [z, ~, flag, out] = quadprog(Q, c, [], [], [Jr, eye(6)], rhs, lbz, ubz, [], obj.opts);
            if flag <= 0 || isempty(z)
                obj.stats.qp_fail = obj.stats.qp_fail + 1;
                Jp = Jr' / (Jr * Jr' + P.lam ^ 2 * eye(6)); zz = Jp * rhs; omega = min(max(zz(1), -P.omega_max), P.omega_max); qd = zz(2:7);
            else
                omega = z(1); qd = z(2:7);
                obj.stats.qp_iter_max = max(obj.stats.qp_iter_max, out.iterations);
            end
            obj.stats.min_manipulability = min(obj.stats.min_manipulability, sqrt(abs(det(C.J * C.J'))));
        end
    end
end
