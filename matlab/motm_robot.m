function robot = motm_robot()
%MOTM_ROBOT  rigidBodyTree of the whole platform (base + cart + TM5S + gripper) imported from matlab/motm.urdf
%   (regenerate that file with matlab/export_urdf.sh). Column data format; root = base_footprint, TCP body = 'tcp'.
    here = fileparts(mfilename('fullpath'));
    f = fullfile(here, 'motm.urdf');
    assert(isfile(f), 'matlab/motm.urdf missing: run matlab/export_urdf.sh');
    ws = warning('off', 'all');                  % meshes of unsupported formats (.obj visuals) are only warnings; kinematics is unaffected
    c = onCleanup(@() warning(ws));
    robot = importrobot(f, 'DataFormat', 'column');
    robot.Gravity = [0 0 -9.81];
end
