function R = motm_kin_check(refFile)
%MOTM_KIN_CHECK  Step 5: MATLAB FK / Jacobian (importrobot of matlab/motm.urdf) vs the Python kinematics used by task_manager / lockstep.
%   Python side:  python3 src/motm_task/scripts/kin_reference.py /tmp/kin_ref.json 20     (ready pose + 20 random configurations)
%   FK:        base_footprint -> tcp (position max error [mm] and orientation error [deg])
%   Jacobian:  6x6 spatial Jacobian of the TCP in the arm-base frame, rows [v; w] (the controller's numerical one) vs geometricJacobian
    if nargin < 1, refFile = '/tmp/kin_ref.json'; end
    here = fileparts(mfilename('fullpath'));
    ref = jsondecode(fileread(refFile));
    robot = motm_robot();
    q0 = homeConfiguration(robot);                          % column vector (DataFormat 'column')
    names = jointNames(robot);
    idx = zeros(1, 6);
    for i = 1:6, idx(i) = find(strcmp(names, ref.joint_names{i})); end
    n = numel(ref.configs);
    eP = zeros(n, 1); eR = zeros(n, 1); eJ = zeros(n, 1); eJv = zeros(n, 1); eJw = zeros(n, 1);
    for c = 1:n
        cfg = ref.configs(c); if iscell(ref.configs), cfg = ref.configs{c}; end
        q = q0; q(idx) = cfg.q(:);
        T = getTransform(robot, q, 'tcp', 'base_footprint');
        Tp = reshape(cfg.T_base_tcp, 4, 4); if size(cfg.T_base_tcp, 1) == 4, Tp = cfg.T_base_tcp; end
        eP(c) = 1e3 * norm(T(1:3, 4) - Tp(1:3, 4));
        eR(c) = rad2deg(norm(rotm2axang_vec(T(1:3, 1:3)' * Tp(1:3, 1:3))));
        % Jacobian: MATLAB gives [w; v] in the root frame (base_footprint) -> arm-base frame, order [v; w]
        Jm = geometricJacobian(robot, q, 'tcp');
        Rab = tform2rotm(getTransform(robot, q, 'tm_base', 'base_footprint'));
        Jm = blkdiag(Rab', Rab') * Jm;
        Jm = [Jm(4:6, idx); Jm(1:3, idx)];
        Jp = cfg.J_armbase; if iscell(Jp), Jp = cell2mat(Jp); end
        eJv(c) = max(abs(Jm(1:3, :) - Jp(1:3, :)), [], 'all');
        eJw(c) = max(abs(Jm(4:6, :) - Jp(4:6, :)), [], 'all');
        eJ(c) = max(eJv(c), eJw(c));
    end
    R = struct('n', n, 'fk_pos_mm_max', max(eP), 'fk_rot_deg_max', max(eR), 'fk_pos_mm', eP, 'jac_max_abs', max(eJ), 'jac_lin_max', max(eJv), 'jac_ang_max', max(eJw), ...
        'fk_ready_mm', eP(1), 'jac_per_config', eJ);
    fprintf('%d configurations (1 ready pose + %d random)\n', n, n - 1);
    fprintf('FK base_footprint->tcp : ready pose %.4f mm | max over all %.4f mm, %.5f deg\n', eP(1), max(eP), max(eR));
    fprintf('Jacobian (arm-base frame): max |MATLAB - Python| linear %.2e (m/rad), angular %.2e (rad/rad)\n', max(eJv), max(eJw));
    if max(eP) < 1, disp('RESULT: FK agrees to < 1 mm'); else, disp('RESULT: FK DISAGREES (> 1 mm)'); end
end

function v = rotm2axang_vec(Rm)
    ax = rotm2axang(Rm); v = ax(4) * ax(1:3);
end

function R = tform2rotm(T)
    R = T(1:3, 1:3);
end

function n = jointNames(robot)
    n = {};
    for b = 1:robot.NumBodies
        j = robot.Bodies{b}.Joint;
        if ~strcmp(j.Type, 'fixed'), n{end+1} = j.Name; end %#ok<AGROW>
    end
end
