classdef CmdSend < matlab.System
%MOTM.CMDSEND  Harness output block: publishes the packed command [version; k; v; omega; qd1..qd6] on /motm/control_cmd and logs
%   the controller's wall time for this step (state received -> command ready). Interpreted execution, simulation only.
    methods (Access = protected)
        function setupImpl(~)
            motm.Link.instance().connect();
        end
        function stepImpl(~, c)
            motm.Link.instance().sendCmd(c);
        end
        function icon = getIconImpl(~), icon = sprintf('Lockstep\ncmd k (publish)'); end
    end
    methods (Static, Access = protected)
        function flag = getSimulateUsingImpl()
            flag = 'Interpreted execution';
        end
    end
end
