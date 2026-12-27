function motm_replay_check(statesFile, pyCmdsFile, ctrlClass, paramFn)
%MOTM_REPLAY_CHECK  open-loop check: feed a recorded state stream to a MATLAB controller object and compare with the Python controller's commands
%   (python3 src/motm_task/scripts/replay_python_controller.py <in.full> <out.json> produces the reference).
    S = jsondecode(fileread(statesFile)); C = jsondecode(fileread(pyCmdsFile));
    if iscell(S), S = cell2mat(cellfun(@(x) x(:)', S, 'UniformOutput', false)); end
    if iscell(C), C = cell2mat(cellfun(@(x) x(:)', C, 'UniformOutput', false)); end
    obj = feval(ctrlClass); obj.ParamFn = paramFn;
    n = size(S, 1); d = zeros(n, 8);
    for i = 1:n
        c = step(obj, S(i, :)');
        d(i, :) = (c(:) - C(i, 3:10)')';
    end
    ph = S(:, 25);
    fprintf('%d steps; max |MATLAB - Python| command difference: v %.2e  omega %.2e  qd %.2e (rad/s)\n', n, max(abs(d(:,1))), max(abs(d(:,2))), max(abs(d(:,3:8)), [], 'all'));
    for p = unique(ph)'
        m = ph == p; fprintf('  phase %d: max qd diff %.2e, omega diff %.2e\n', p, max(abs(d(m, 3:8)), [], 'all'), max(abs(d(m, 2))));
    end
    [~, worst] = max(max(abs(d), [], 2)); fprintf('worst step k=%d (phase %d): %s\n', worst - 1, ph(worst), mat2str(d(worst, :), 3));
end
