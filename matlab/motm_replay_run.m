function motm_replay_run(statesFile, ctrlClass, paramFn)
%MOTM_REPLAY_RUN  smoke test: run a controller object over a recorded state stream (open loop) - catches runtime errors, prints timing and the phase-wise command range
    S = jsondecode(fileread(statesFile));
    if iscell(S), S = cell2mat(cellfun(@(x) x(:)', S, 'UniformOutput', false)); end
    obj = feval(ctrlClass); obj.ParamFn = paramFn;
    n = min(size(S, 1), 400); t = zeros(n, 1); C = zeros(n, 8);
    for i = 1:n, tic; C(i, :) = step(obj, S(i, :)')'; t(i) = toc * 1e3; end
    fprintf('%s: %d steps, compute mean %.2f ms p95 %.2f max %.2f; |omega| max %.3f |qd| max %.3f; any NaN: %d\n', ctrlClass, n, mean(t), prctile(t, 95), max(t), max(abs(C(:,2))), max(abs(C(:,3:8)), [], 'all'), any(isnan(C), 'all'));
end
