function S = motm_run_episode(controller, varargin)
%MOTM_RUN_EPISODE  Run ONE lockstep episode with a Simulink controller model against the running sim (same ROS domain).
%     motm_run_episode                       % controller k0_test
%     motm_run_episode('my_controller')      % any model with the fixed ports (see docs/interface.md, "How to add a controller")
%   Options (name/value): 'FirstWaitS' (600), 'PostEndSteps' (25), 'MaxSteps' (100000), 'StatsFile' ('' = none; JSON),
%                         'Rebuild' (false: regenerate motm_harness.slx / k0_test.slx first)
%   The episode ends on DONE/FAIL (+PostEndSteps), lockstep abort (error), or MaxSteps. Returns the wall-time statistics [ms].
    p = inputParser;
    addParameter(p, 'FirstWaitS', 600); addParameter(p, 'PostEndSteps', 25); addParameter(p, 'MaxSteps', 100000);
    addParameter(p, 'StatsFile', ''); addParameter(p, 'Rebuild', false);
    parse(p, varargin{:}); o = p.Results;
    if nargin < 1 || isempty(controller), controller = 'k0_test'; end
    here = fileparts(mfilename('fullpath'));
    motm_paths();
    if o.Rebuild || ~isfile(fullfile(here, 'motm_harness.slx')) || ~isfile(fullfile(here, 'controllers', 'k0_test.slx'))
        build_harness(controller);
    end
    motm_buses();
    motm.Link.instance('close');
    cleanup = onCleanup(@() motm.Link.instance('close'));            %#ok<NASGU>
    L = motm.Link.instance();
    L.FirstWaitS = o.FirstWaitS; L.PostEndSteps = o.PostEndSteps; L.MaxSteps = o.MaxSteps;

    mdl = 'motm_harness';
    load_system(mdl);
    set_param([mdl '/controller'], 'ModelName', controller);
    set_param([mdl '/state_rx'], 'FirstWaitS', num2str(o.FirstWaitS), 'PostEndSteps', num2str(o.PostEndSteps), 'MaxSteps', num2str(o.MaxSteps));
    set_param(mdl, 'StopTime', num2str(o.MaxSteps * 0.02));
    fprintf('[motm] harness %s, controller model "%s", domain %s\n', mdl, controller, getenv('ROS_DOMAIN_ID'));
    try
        sim(mdl);
    catch e
        close_system(mdl, 0);
        msg = e.message;
        if ~isempty(e.cause), msg = e.cause{1}.message; end          % the interesting part (e.g. "lockstep ABORTED at k=7: ...")
        fprintf('[motm] EPISODE ERROR: %s\n', msg);
        if ~usejava('desktop'), exit(1); end                          % -batch: clean non-zero exit code, no stack trace
        error('motm:episode', '%s', msg);
    end
    close_system(mdl, 0);
    S = L.summary();
    S.controller_stats = L.ctrlStats;
    fprintf('[motm] episode finished: %d steps (last k=%d)%s\n', S.steps, S.last_k, ternary(S.finished_by_sim, ', sim reported finished', ''));
    fprintf('[motm] controller wall time per step [ms]: mean %.3f  median %.3f  p95 %.3f  max %.3f   (first step %.1f ms)\n', ...
        S.controller_ms.mean, S.controller_ms.median, S.controller_ms.p95, S.controller_ms.max, S.controller_ms_first);
    fprintf('[motm] sim wall time per step   [ms]: mean %.3f  median %.3f  p95 %.3f  max %.3f\n', ...
        S.sim_step_ms.mean, S.sim_step_ms.median, S.sim_step_ms.p95, S.sim_step_ms.max);
    if ~isempty(o.StatsFile)
        fid = fopen(o.StatsFile, 'w'); fwrite(fid, jsonencode(S)); fclose(fid);
    end
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end
