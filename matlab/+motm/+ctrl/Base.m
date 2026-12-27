classdef Base < matlab.System
%MOTM.CTRL.BASE  Shared layer of the reference controller and K1..K5 (MATLAB System block in INTERPRETED execution).
%
%   Why a MATLAB System block (not a MATLAB Function block): FK and the Jacobian come from the imported rigidBodyTree (Step 5), whose
%   importrobot/getTransform/geometricJacobian objects are not code-generation friendly, and K3/K4 call quadprog; the harness is a simulation-only
%   interpreted one anyway. The System object also keeps the controller memory (hold pose, integrators, previous command) between steps.
%
%   SHARED (identical for all controllers):  state unpacking, kinematics (Kine), the task layer = target sequence (REACH/GRASP: object with the
%   descent; CARRY: lifted hold, then drop pose; PLACE), gripper-down orientation, the arm-frame error terms, line-following omega default,
%   the base-motion terms Jv/Jw, the clamps (soft joint limits, joint rate limit) and their counters, and the stop after DONE/FAIL.
%   CONTROLLER-SPECIFIC: the method law() of the subclass (it returns omega and the arm joint velocities).
%   Every controller has its own parameter function (ParamFn) that starts from motm_params_common().
    properties (Nontunable)
        ParamFn = 'k_ref_params'
        Stage = 'all'      % 'all' = one monolithic block; 'kine' | 'ref' | 'law' | 'clamp' = the stages of the staged controller models (see below)
    end
    properties (Access = protected)
        P            % parameters
        K            % motm.ctrl.Kine
        I            % state index struct
        hold_ab      % lifted hold point in the arm-base frame (CARRY), [] = none
        stats        % counters
        k_prev = -1
    end
    methods (Access = protected)
        function setupImpl(obj)
            obj.P = feval(obj.ParamFn);
            ov = getenv('MOTM_PARAM_OVERRIDE');             % TEST/DEMO ONLY, e.g. 'off_x=0.02' (rejected-grasp clip): name=value;name=value
            if ~isempty(ov)
                for kv = strsplit(ov, ';')
                    nv = strsplit(strtrim(kv{1}), '=');
                    if numel(nv) == 2, obj.P.(strtrim(nv{1})) = str2double(nv{2}); end
                end
            end
            obj.K = motm.ctrl.Kine(obj.P.soft_limit);
            L = motm_interface_layout();
            obj.I = L.state.idx; obj.hold_ab = [];
            obj.stats = struct('min_manipulability', 1e9, 'joint_limit_clamps', 0, 'rate_clamps', 0, 'steps', 0, 'law_fallbacks', 0, 'max_tcp_err_grasp_mm', 0);
            obj.setupLaw();
        end
        function setupLaw(~), end                        % subclasses: allocate their own memory
        function resetImpl(obj)
            obj.hold_ab = []; obj.k_prev = -1;
        end
        function releaseImpl(obj)
            try
                obj.pushStats();
            catch
            end
        end
        function pushStats(obj)
        %PUSHSTATS  each stage only owns some counters; merge them into motm.Link.ctrlStats (picked up by motm_run_episode)
            switch obj.Stage
                case 'all',   f = fieldnames(obj.stats)';
                case 'ref',   f = {'max_tcp_err_grasp_mm'};
                case 'law',   f = setdiff(fieldnames(obj.stats)', {'joint_limit_clamps', 'rate_clamps', 'steps', 'max_tcp_err_grasp_mm'});
                case 'clamp', f = {'joint_limit_clamps', 'rate_clamps', 'steps'};
                otherwise,    return
            end
            lk = motm.Link.instance(); S = lk.ctrlStats; if isempty(S), S = struct(); end
            for i = 1:numel(f), S.(f{i}) = obj.stats.(f{i}); end
            lk.ctrlStats = S;
        end

        % ---- staged controller models: Kinematics -> Reference/Error -> Control law -> Saturation/Clamps (one System block each, same arithmetic) ----
        function n = getNumInputsImpl(obj)
            switch obj.Stage, case 'law', n = 8; case 'ref', n = 5; case 'clamp', n = 4; otherwise, n = 1; end
        end
        function n = getNumOutputsImpl(obj)
            switch obj.Stage, case 'kine', n = 7; case 'ref', n = 3; case 'law', n = 2; otherwise, n = 1; end
        end
        function varargout = getOutputSizeImpl(obj)
            switch obj.Stage
                case 'kine', varargout = {[6 1], [6 6], [6 2], [3 1], [3 3], [4 4], [3 1]};
                case 'ref',  varargout = {[6 1], [1 1], [3 1]};
                case 'law',  varargout = {[1 1], [6 1]};
                case 'clamp', varargout = {[8 1]};
                otherwise,   varargout = {[8 1]};
            end
        end
        function varargout = getOutputDataTypeImpl(obj)
            varargout = repmat({'double'}, 1, obj.getNumOutputsImpl());
        end
        function varargout = isOutputComplexImpl(obj)
            varargout = repmat({false}, 1, obj.getNumOutputsImpl());
        end
        function varargout = isOutputFixedSizeImpl(obj)
            varargout = repmat({true}, 1, obj.getNumOutputsImpl());
        end
        function varargout = stepImpl(obj, varargin)
            switch obj.Stage
                case 'all',   varargout{1} = obj.stepAll(varargin{1});
                case 'kine',  [varargout{1:7}] = obj.stepKine(varargin{1});
                case 'ref',   [varargout{1:3}] = obj.stepRef(varargin{:});
                case 'law',   [varargout{1:2}] = obj.stepLaw(varargin{:});
                case 'clamp', varargout{1} = obj.stepClamp(varargin{:});
            end
        end
        function [q, J, Jb, p_ab, R_ab, T_oa, tcp_o] = stepKine(obj, sv)
            s = obj.unpack(double(sv(:)));
            Kn = obj.kineStage(s);
            q = Kn.q; J = Kn.J; Jb = [Kn.Jv, Kn.Jw]; p_ab = Kn.p_ab; R_ab = Kn.R_ab; T_oa = Kn.T_oa; tcp_o = Kn.tcp_o;
        end
        function [e, mode, p_t] = stepRef(obj, sv, p_ab, R_ab, T_oa, tcp_o)
            s = obj.unpack(double(sv(:))); ph = round(s.phase);
            Kn = struct('T_oa', T_oa, 'R_oa', T_oa(1:3, 1:3), 'p_ab', p_ab, 'R_ab', R_ab, 'tcp_o', tcp_o);
            R = obj.refStage(s, ph, Kn);
            e = [R.e_p; R.e_r]; p_t = R.p_t;
            mode = 0; if strcmp(R.mode, 'hold'), mode = 1; elseif strcmp(R.mode, 'track'), mode = 2; end
            obj.pushStats();
        end
        function [omega, qd] = stepLaw(obj, sv, q, J, Jb, tcp_o, T_oa, e, mode)
            s = obj.unpack(double(sv(:))); ph = round(s.phase);
            names = {'ready', 'hold', 'track'};
            C = struct('q', q, 'J', J, 'Jv', Jb(:, 1), 'Jw', Jb(:, 2), 'tcp_o', tcp_o, 'T_oa', T_oa, 'R_oa', T_oa(1:3, 1:3), ...
                'e_p', e(1:3), 'e_r', e(4:6), 'mode', names{round(mode) + 1}, 'obj_p', [s.obj_x; s.obj_y; s.obj_z]);
            [omega, qd] = obj.law(s, C, ph);
            obj.pushStats();
        end
        function cmd = stepClamp(obj, sv, q, omega, qd)
            s = obj.unpack(double(sv(:))); ph = round(s.phase);
            v = s.vF;
            if ph >= 6, v = 0; end
            if ph >= 6, omega = 0; end
            [qd, ~] = obj.clamps(q, qd);
            obj.stats.steps = round(s.k);
            obj.pushStats();
            cmd = [v; omega; qd(:)];
        end
        function [qd, n] = clamps(obj, q, qd)
            P = obj.P; lo = obj.K.lo; hi = obj.K.hi; n = 0;
            for i = 1:6
                if (q(i) <= lo(i) + P.jl_margin && qd(i) < 0) || (q(i) >= hi(i) - P.jl_margin && qd(i) > 0)
                    qd(i) = 0; obj.stats.joint_limit_clamps = obj.stats.joint_limit_clamps + 1;
                end
            end
            mx = max(abs(qd));
            if mx > P.vmax, qd = qd * P.vmax / mx; obj.stats.rate_clamps = obj.stats.rate_clamps + 1; end
        end

        function cmd = stepAll(obj, sv)
            sv = double(sv(:)); I = obj.I; P = obj.P;
            s = obj.unpack(sv);
            ph = round(s.phase);
            C = obj.context(s, ph);                      % kinematics + task layer
            v = s.vF;
            if ph >= 6, v = 0; end                       % DONE / FAIL: stop
            [omega, qd] = obj.law(s, C, ph);
            if ph >= 6, omega = 0; end
            % ---- clamps (counted), identical for all controllers ----
            q = C.q; lo = obj.K.lo; hi = obj.K.hi;
            for i = 1:6
                if (q(i) <= lo(i) + P.jl_margin && qd(i) < 0) || (q(i) >= hi(i) - P.jl_margin && qd(i) > 0)
                    qd(i) = 0; obj.stats.joint_limit_clamps = obj.stats.joint_limit_clamps + 1;
                end
            end
            mx = max(abs(qd));
            if mx > P.vmax, qd = qd * P.vmax / mx; obj.stats.rate_clamps = obj.stats.rate_clamps + 1; end
            obj.stats.steps = round(s.k);
            lk = motm.Link.instance(); lk.ctrlStats = obj.stats;      % picked up by motm_run_episode
            cmd = [v; omega; qd(:)];
        end
    end
    methods (Static, Access = protected)
        function flag = getSimulateUsingImpl()
            flag = 'Interpreted execution';
        end
    end

    methods (Access = protected)
        function s = unpack(obj, sv)
            f = fieldnames(obj.I);
            for i = 1:numel(f), s.(f{i}) = sv(obj.I.(f{i})); end
        end

        function Kn = kineStage(obj, s)
        %KINESTAGE  stage 1 (Kinematics): FK + Jacobian of the arm (rigidBodyTree), arm base in odom, base-induced TCP twist terms Jv, Jw.
            q = [s.q1; s.q2; s.q3; s.q4; s.q5; s.q6];
            [Ttcp, J] = obj.K.fkjac(q);
            ct = cos(s.base_theta); st = sin(s.base_theta);
            T_ob = [ct -st 0 s.base_x; st ct 0 s.base_y; 0 0 1 0; 0 0 0 1];
            T_oa = T_ob * obj.K.T_ab; R_oa = T_oa(1:3, 1:3);
            p_ab = Ttcp(1:3, 4); R_ab = Ttcp(1:3, 1:3);
            tcp_o = T_oa(1:3, 1:3) * p_ab + T_oa(1:3, 4);
            % base-induced TCP twist in the arm frame:  b(v, omega) = Jv*v + Jw*omega  (static in odom -> to be cancelled by the arm)
            r = tcp_o - [s.base_x; s.base_y; 0];
            h = [ct; st; 0];
            Jv = [R_oa' * h; 0; 0; 0];
            Jw = [R_oa' * cross([0; 0; 1], r); R_oa' * [0; 0; 1]];
            Kn = struct('q', q, 'J', J, 'T_oa', T_oa, 'R_oa', R_oa, 'p_ab', p_ab, 'R_ab', R_ab, 'tcp_o', tcp_o, 'Jv', Jv, 'Jw', Jw);
        end

        function R = refStage(obj, s, ph, Kn)
        %REFSTAGE  stage 2 (Reference / Error): the target sequence (REACH/GRASP: object with descent; CARRY: lifted hold, then drop pose; PLACE),
        %   the gripper-down orientation and the TCP error in the arm frame.
            P = obj.P;
            T_oa = Kn.T_oa; R_oa = Kn.R_oa; p_ab = Kn.p_ab; R_ab = Kn.R_ab; tcp_o = Kn.tcp_o;
            obj_p = [s.obj_x; s.obj_y; s.obj_z]; tgt = [s.target_x; s.target_y; s.target_z];
            R = struct('mode', 'ready', 'p_t', p_ab, 'R_t', R_ab, 'e_p', zeros(3, 1), 'e_r', zeros(3, 1), 'target_o', tcp_o, 'static', false);
            hold = false; target_o = [];
            if ph == 2 || ph == 3                         % REACH, GRASP: the (perceived) object, descending onto it when aligned
                p = obj_p + [P.off_x; 0; 0];
                dxy = norm(p(1:2) - tcp_o(1:2));
                target_o = p + [0; 0; P.lift * min(max((dxy - 0.012) / 0.06, 0), 1)];
                obj.hold_ab = [];
                if ph == 3, obj.stats.max_tcp_err_grasp_mm = max(obj.stats.max_tcp_err_grasp_mm, 1e3 * norm(tcp_o - obj_p)); end
            elseif ph == 4 || ph == 5                     % CARRY, PLACE
                if isempty(obj.hold_ab), obj.hold_ab = p_ab + [0; 0; P.lift]; end
                dist = norm(tgt(1:2) - T_oa(1:2, 4));
                if ph == 4 && dist > P.reach_switch
                    hold = true;                          % carry the object lifted, fixed relative to the arm base
                else
                    dxy = norm(tgt(1:2) - tcp_o(1:2));
                    zoff = 0; if ph == 4, zoff = P.lift * min(max((dxy - 0.02) / 0.08, 0), 1); end
                    target_o = tgt + [0; 0; zoff];
                end
            end
            if ph >= 2 && ph <= 5
                if hold
                    R.mode = 'hold'; R.p_t = obj.hold_ab;
                else
                    R.mode = 'track'; R.target_o = target_o;
                    pt = T_oa \ [target_o; 1]; R.p_t = pt(1:3); R.static = true;
                end
                R.R_t = R_oa' * P.R_down;
                R.e_p = R.p_t - p_ab;
                R.e_r = motm.ctrl.rotvec(R.R_t * R_ab');
            end
        end

        function C = context(obj, s, ph)
        %CONTEXT  everything the control laws need, from the state = kineStage + refStage (the monolithic block and the staged subsystems share them).
            Kn = obj.kineStage(s); R = obj.refStage(s, ph, Kn);
            C = Kn; C.obj_p = [s.obj_x; s.obj_y; s.obj_z];
            f = fieldnames(R); for i = 1:numel(f), C.(f{i}) = R.(f{i}); end
        end

        function om = lineFollowing(obj, s)
            P = obj.P;
            e_y = P.y_path - s.base_y;
            th_d = min(max(P.k_y * e_y, -P.theta_max), P.theta_max);
            om = P.k_h * (th_d - s.base_theta);
        end

        function [handled, omega, qd] = commonModes(obj, s, C, ph)
        %COMMONMODES  the parts of the task that are the same for K1..K5: go to the ready pose (IDLE/APPROACH), stop (DONE/FAIL), carry lifted
        %   relative to the arm base (mode 'hold'). handled = false -> the controller's own law handles the tracking of a target that is static in odom.
            P = obj.P; handled = true;
            omega = obj.lineFollowing(s); qd = zeros(6, 1);
            if ph <= 1
                qd = P.q_ready_gain * (P.q_ready - C.q);
            elseif ph >= 6
                % stopped
            elseif strcmp(C.mode, 'hold')
                qd = obj.dls(C.J, [P.kp_pos * C.e_p; P.kp_rot * C.e_r]);
            else
                handled = false;
            end
        end
        function x = dls(obj, A, b)
        %DLS  damped least squares: A' (A A' + lam^2 I)^-1 b
            x = A' * ((A * A' + obj.P.lam ^ 2 * eye(size(A, 1))) \ b);
        end
        function g = manipGrad(obj, q, J)
        %MANIPGRAD  gradient of the manipulability w = sqrt(det(J J')) with respect to the arm joints (forward differences)
            w0 = sqrt(abs(det(J * J'))); g = zeros(6, 1); h = 1e-4;
            for i = 1:6
                dq = q; dq(i) = dq(i) + h;
                [~, Ji] = obj.K.fkjac(dq);
                g(i) = (sqrt(abs(det(Ji * Ji'))) - w0) / h;
            end
        end
        function [lb, ub] = velBounds(obj, q)
        %VELBOUNDS  joint velocity bounds with Haviland-style velocity dampers near the soft limits
            P = obj.P; lb = -P.vmax * ones(6, 1); ub = P.vmax * ones(6, 1);
            for i = 1:6
                du = obj.K.hi(i) - q(i); dl = q(i) - obj.K.lo(i);
                if du < P.damper_rho_i, ub(i) = min(ub(i), P.damper_xi * max(du - P.damper_rho_s, 0) / (P.damper_rho_i - P.damper_rho_s)); end
                if dl < P.damper_rho_i, lb(i) = max(lb(i), -P.damper_xi * max(dl - P.damper_rho_s, 0) / (P.damper_rho_i - P.damper_rho_s)); end
            end
        end

        function [omega, qd] = law(obj, s, C, ph)
        %LAW  default = k_ref: line following + resolved-rate DLS with the MEASURED base velocity as feed-forward. Subclasses override.
            P = obj.P;
            omega = obj.lineFollowing(s);
            qd = zeros(6, 1);
            if ph <= 1
                qd = P.q_ready_gain * (P.q_ready - C.q);
            elseif ph < 6
                if strcmp(C.mode, 'hold')
                    v_ff = zeros(3, 1); w_ff = zeros(3, 1);
                else
                    r = C.tcp_o - [s.base_x; s.base_y; 0];
                    v_base = s.base_v * [cos(s.base_theta); sin(s.base_theta); 0] + s.base_omega * cross([0; 0; 1], r);
                    v_ff = C.R_oa' * (-v_base);
                    w_ff = C.R_oa' * [0; 0; -s.base_omega];
                end
                twist = [P.kp_pos * C.e_p + v_ff; P.kp_rot * C.e_r + w_ff];
                qd = C.J' * ((C.J * C.J' + P.lam ^ 2 * eye(6)) \ twist);
                obj.stats.min_manipulability = min(obj.stats.min_manipulability, sqrt(abs(det(C.J * C.J'))));
            end
        end
    end
end
