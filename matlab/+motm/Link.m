classdef Link < handle
%MOTM.LINK  The lockstep link of the Simulink harness: ONE ROS 2 node per MATLAB process, shared by the two harness blocks
%   (motm.StateReceive, motm.CmdSend). It
%     * blocks until state k of the lockstep sim arrives (duplicates from the sim's re-publish are dropped, a gap is an error),
%     * sends the command that echoes k,
%     * watches /lockstep/status (aborted -> error with the reason, finished -> clean stop),
%     * logs the wall time per step (see summary()).
%   Simulink has no blocking ROS 2 Subscribe block (R2026b: only "At sample time" / "Immediately on arrival"), so the harness
%   uses MATLAB System blocks (interpreted execution) around this class. Time in the sim only advances when the cmd arrives.
    properties
        FirstWaitS  = 600     % first state: the sim is paused and waits for us (MATLAB discovery takes ~3-5 s, lockstep waits 600 s)
        LaterWaitS  = 60      % later states (the sim answers within ~35 ms; this is a hang detector)
        PostEndSteps = 25     % keep stepping this long after DONE/FAIL (lockstep itself runs 25 steps after the end) -> same as the Python controllers
        MaxSteps    = 100000
        Verbose     = true
        ctrlStats = struct()  % counters reported by the controller block (clamps, ...)
    end
    properties (SetAccess = private)
        L                     % motm_interface_layout()
        node, subState, subStatus, pubCmd
        queue = {}            % received Float64MultiArray messages
        status = struct('state', 'unknown', 'k', 0, 'reason', '')
        nextK = 0             % k of the state we wait for
        endK = -1             % first k with phase DONE/FAIL
        lastState
        finished = false      % lockstep reported 'finished' (clean end)
        n = 0                 % steps completed (cmds sent)
        tRx, tTx              % tic ids
        log                   % [k, t_sim, controller_ms, wait_ms]  (preallocated)
        tProgId = []
        msgCmd
    end
    methods (Static)
        function obj = instance(create)
            persistent P
            if nargin > 0 && strcmp(create, 'close')
                if ~isempty(P) && isvalid(P), delete(P); end
                P = []; obj = []; return
            end
            if isempty(P) || ~isvalid(P)
                P = motm.Link();
            end
            obj = P;
        end
    end
    methods
        function obj = Link()
            obj.L = motm_interface_layout();
            obj.log = nan(100000, 4);
        end
        function connect(obj)
            if ~isempty(obj.node), return, end
            fprintf('[motm] ROS_DOMAIN_ID=%s RMW=%s -- joining the episode ...\n', getenv('ROS_DOMAIN_ID'), getenv('RMW_IMPLEMENTATION'));
            obj.node = ros2node("/motm_simulink_harness");
            obj.subState = ros2subscriber(obj.node, obj.L.state_topic, "std_msgs/Float64MultiArray", @(m) obj.onState(m));
            obj.subStatus = ros2subscriber(obj.node, "/lockstep/status", "std_msgs/String", @(m) obj.onStatus(m), ...
                "Durability", "transientlocal", "Reliability", "reliable", "Depth", 1);
            obj.pubCmd = ros2publisher(obj.node, obj.L.cmd_topic, "std_msgs/Float64MultiArray");
            obj.msgCmd = ros2message(obj.pubCmd);
        end
        function onState(obj, m)
            obj.queue{end+1} = m;
        end
        function onStatus(obj, m)
            try
                obj.status = jsondecode(char(m.data));
            catch
            end
        end

        function [s, done] = waitState(obj)
        %WAITSTATE  Block until the state with k == nextK arrives. Returns the 31-vector and the "stop the simulation" flag.
            obj.connect();
            tWait = tic; tChk = tic;
            limit = obj.LaterWaitS; if obj.nextK == 0, limit = obj.FirstWaitS; end
            nextProg = 5;
            while true
                while ~isempty(obj.queue)
                    m = obj.queue{1}; obj.queue(1) = [];
                    d = double(m.data(:));
                    if numel(d) ~= obj.L.state.n
                        error('motm:badState', 'state message has %d values, expected %d (interface version mismatch?)', numel(d), obj.L.state.n);
                    end
                    k = round(d(obj.L.state.idx.k));
                    if k < obj.nextK, continue, end                 % duplicate (the sim re-publishes the state of a step that is still waiting)
                    if k > obj.nextK
                        error('motm:lost', 'state k=%d arrived but k=%d was expected: a state message was lost', k, obj.nextK);
                    end
                    if round(d(1)) ~= obj.L.version
                        error('motm:version', 'interface version %d, harness expects %d', round(d(1)), obj.L.version);
                    end
                    s = d; obj.lastState = d; obj.tRx = tic;
                    if obj.n > 0, obj.log(obj.n, 4) = 1e3 * toc(obj.tTx); end     % wall time the sim needed for this step (incl. messaging)
                    ph = round(d(obj.L.state.idx.phase));
                    if ph >= obj.L.enums.phase.DONE && obj.endK < 0, obj.endK = k; end
                    done = (obj.endK >= 0 && k - obj.endK >= obj.PostEndSteps) || (k + 1 >= obj.MaxSteps);
                    obj.progress(d, k);
                    return
                end
                if toc(tChk) > 0.25                                  % look at the sim's status a few times per second
                    tChk = tic;
                    st = obj.status.state;
                    if strcmp(st, 'aborted')
                        error('motm:aborted', 'lockstep ABORTED at k=%d: %s', obj.status.k, obj.status.reason);
                    elseif strcmp(st, 'finished') && obj.nextK > 0
                        obj.finished = true;                          % the episode is over on the sim side: stop cleanly
                        s = obj.lastState; done = true; return
                    end
                end
                if toc(tWait) > nextProg && obj.nextK == 0
                    fprintf('[motm] waiting for the first state (k=0) ... %.0f s (sim status: %s)\n', toc(tWait), obj.status.state);
                    nextProg = nextProg + 10;
                end
                if toc(tWait) > limit
                    error('motm:timeout', 'no state k=%d within %.0f s (is the simulation running in ROS_DOMAIN_ID=%s? status=%s)', ...
                        obj.nextK, limit, getenv('ROS_DOMAIN_ID'), obj.status.state);
                end
                pause(0.0002);                                       % lets MATLAB run the subscriber callbacks
            end
        end

        function sendCmd(obj, c)
        %SENDCMD  c = [version; k; v; omega; qd1..qd6] (already packed). Logs the controller's compute time and sends.
            obj.n = obj.n + 1;
            if obj.n > size(obj.log, 1), obj.log(end+100000, :) = nan; end
            obj.log(obj.n, 1:3) = [obj.nextK, obj.lastState(obj.L.state.idx.t), 1e3 * toc(obj.tRx)];   % state received -> command ready
            obj.msgCmd.data = double(c(:));
            send(obj.pubCmd, obj.msgCmd);
            obj.tTx = tic;
            obj.nextK = obj.nextK + 1;
        end

        function progress(obj, d, k)
            if isempty(obj.tProgId), obj.tProgId = tic; end
            if obj.Verbose && toc(obj.tProgId) > 1.0
                obj.tProgId = tic;
                ph = round(d(obj.L.state.idx.phase));
                names = fieldnames(obj.L.enums.phase);
                nm = '?'; for i = 1:numel(names), if obj.L.enums.phase.(names{i}) == ph, nm = names{i}; end, end
                fprintf('[simulink] k=%5d  t=%6.2f s  phase=%-8s  controller %.2f ms/step\n', k, d(obj.L.state.idx.t), nm, ...
                    mean(obj.log(max(1, obj.n-49):max(1, obj.n), 3), 'omitnan'));
            end
        end

        function S = summary(obj)
        %SUMMARY  Wall-time statistics [ms]: controller = state received -> command ready (everything inside Simulink for this step:
        %   unpack, the controller model, pack); step = command sent -> next state received (the sim's step incl. messaging).
            lg = obj.log(1:obj.n, :);
            f = @(x) struct('mean', mean(x, 'omitnan'), 'median', median(x, 'omitnan'), 'p95', prctile(x, 95), 'max', max(x, [], 'omitnan'));
            S = struct('steps', obj.n, 'last_k', obj.nextK - 1, 'finished_by_sim', obj.finished, ...
                'controller_ms', f(lg(2:end, 3)), 'sim_step_ms', f(lg(:, 4)), 'controller_ms_first', lg(1, 3));
        end
        function delete(obj)
            try, delete(obj.subState); delete(obj.subStatus); delete(obj.pubCmd); delete(obj.node); catch, end
        end
    end
end
