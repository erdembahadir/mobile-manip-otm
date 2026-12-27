function q = motm_ready_pose()
%MOTM_READY_POSE  arm_ready_pose [rad, 6x1] from src/motm_description/config/platform_params.yaml (the single source of the parameters).
    f = fullfile(fileparts(mfilename('fullpath')), '..', 'src', 'motm_description', 'config', 'platform_params.yaml');
    txt = fileread(f);
    tok = regexp(txt, 'arm_ready_pose:\s*\[([^\]]+)\]', 'tokens', 'once');
    assert(~isempty(tok), 'arm_ready_pose not found in %s', f);
    q = str2double(strsplit(strtrim(tok{1}), {',', ' '})).';
    q = q(~isnan(q));
    assert(numel(q) == 6, 'arm_ready_pose must have 6 values');
end
