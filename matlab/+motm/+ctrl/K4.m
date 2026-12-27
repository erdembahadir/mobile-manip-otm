classdef K4 < motm.ctrl.Base
%MOTM.CTRL.K4  K4 - linear (LTV) model predictive control, horizon N (0.2 s at N = 10), one QP per step.
%   model:   e(j+1) = e(j) + Ts*( xd_t - Jr*zeta(j) - Jv*vF ),   e = [position; orientation error] of the TCP in the arm frame, zeta = [omega; qd],
%            Jr/Jv relinearised (recomputed from q) at every step and held over the horizon; xd_t = object velocity (constant velocity, fitted to the
%            last M perceived object positions; 0 for the target tray / a static cube).
%   cost:    sum_j e(j)'Qe e(j) (terminal 5x) + (zeta-zeta_ref)'R(zeta-zeta_ref) + (zeta(j)-zeta(j-1))'S(zeta(j)-zeta(j-1)),  zeta_ref = [omega_line; 0]
%   bounds:  joint / base velocity bounds with velocity dampers near the soft limits.  quadprog; failure -> K2-type DLS for that step (counted).
    properties (Access = private)
        opts, zprev, hist, nhist
    end
    methods (Access = protected)
        function setupLaw(obj)
            obj.opts = optimoptions('quadprog', 'Display', 'off');
            obj.zprev = zeros(7, 1); obj.hist = zeros(3, obj.P.n_hist); obj.nhist = 0;
            obj.stats.qp_fail = 0; obj.stats.qp_iter_max = 0;
        end
        function [omega, qd] = law(obj, s, C, ph)
            P = obj.P; N = P.N; Ts = P.Ts;
            % object velocity estimate (odom) from the recent perceived positions (only meaningful while the target is the object)
            obj.hist = [obj.hist(:, 2:end), C.obj_p]; obj.nhist = min(obj.nhist + 1, P.n_hist);
            v_obj = zeros(3, 1);
            if obj.nhist >= P.n_hist
                tt = (-(P.n_hist - 1):0) * Ts; tt = tt - mean(tt);
                v_obj = (obj.hist * tt') / (tt * tt');
                if norm(v_obj) < P.v_obj_dead, v_obj = zeros(3, 1); end
            end
            [handled, omega, qd] = obj.commonModes(s, C, ph);
            if handled, obj.zprev = [omega; qd]; return, end
            Jr = [C.Jw, C.J];
            xdt = zeros(6, 1);
            if ph == 2 || ph == 3, xdt(1:3) = C.R_oa' * v_obj; end
            drift = Ts * (xdt - C.Jv * s.vF);                    % per-step change of e that does not depend on zeta
            e0 = [C.e_p; C.e_r];
            nz = 7 * N;
            Gam = zeros(6 * N, nz); E0 = zeros(6 * N, 1);
            for k = 1:N
                E0(6*k-5:6*k) = e0 + k * drift;
                for j = 1:k, Gam(6*k-5:6*k, 7*j-6:7*j) = Jr; end
            end
            Qe = kron(eye(N), diag([P.q_pos * ones(1, 3), P.q_rot * ones(1, 3)])); Qe(end-5:end, end-5:end) = P.q_term * Qe(end-5:end, end-5:end);
            R1 = diag([P.r_omega; P.r_q * ones(6, 1)]); Rb = kron(eye(N), R1);
            zref = repmat([obj.lineFollowing(s); zeros(6, 1)], N, 1);
            D = eye(nz) - [zeros(7, nz); eye(nz - 7), zeros(nz - 7, 7)];          % (D z)_j = zeta_j - zeta_{j-1}, zeta_{-1} handled in the linear term
            Sb = kron(eye(N), diag([P.s_omega; P.s_q * ones(6, 1)]));
            E1 = [eye(7); zeros(nz - 7, 7)];
            H = 2 * (Ts ^ 2 * (Gam' * Qe * Gam) + Rb + D' * Sb * D);
            f = -2 * Ts * (Gam' * Qe * E0) - 2 * Rb * zref - 2 * D' * Sb * E1 * obj.zprev;
            H = (H + H') / 2;
            [lb, ub] = obj.velBounds(C.q);
            lbz = repmat([-P.omega_max; lb], N, 1); ubz = repmat([P.omega_max; ub], N, 1);
            [z, ~, flag, out] = quadprog(H, f, [], [], [], [], lbz, ubz, [], obj.opts);
            if flag <= 0 || isempty(z)
                obj.stats.qp_fail = obj.stats.qp_fail + 1;
                xd = [P.kp_pos * C.e_p; P.kp_rot * C.e_r]; rhs = xd - C.Jv * s.vF;
                Jp = Jr' / (Jr * Jr' + P.lam ^ 2 * eye(6)); zz = Jp * rhs;
                omega = min(max(zz(1), -P.omega_max), P.omega_max); qd = zz(2:7);
            else
                omega = z(1); qd = z(2:7);
                obj.stats.qp_iter_max = max(obj.stats.qp_iter_max, out.iterations);
            end
            obj.zprev = [omega; qd];
            obj.stats.min_manipulability = min(obj.stats.min_manipulability, sqrt(abs(det(C.J * C.J'))));
        end
    end
end
