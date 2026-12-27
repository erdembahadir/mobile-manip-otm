function motm_new_controller(name)
%MOTM_NEW_CONTROLLER  Create controllers/<name>.slx as a copy of the reference controller k0_test.slx (fixed ports, bus objects,
%   fixed step 0.02, parameters in the model workspace). Edit the copy, keep the Inport "state" and the Outport "cmd" as they are.
%   Run it with  motm_run_episode('<name>').
    here = fileparts(mfilename('fullpath'));
    motm_paths();
    assert(isvarname(name), 'the controller name must be a valid MATLAB identifier');
    dst = fullfile(here, 'controllers', [name '.slx']);
    assert(~isfile(dst), '%s already exists', dst);
    if ~isfile(fullfile(here, 'controllers', 'k0_test.slx')), build_k0_test(); end
    copyfile(fullfile(here, 'controllers', 'k0_test.slx'), dst);
    fprintf('created %s (edit it; keep the ports)\n', dst);
end
