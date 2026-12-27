function motm_paths()
%MOTM_PATHS  add matlab/, matlab/controllers and matlab/controllers/params to the MATLAB path (called by startup.m and the run scripts).
    here = fileparts(mfilename('fullpath'));
    addpath(here); addpath(fullfile(here, 'controllers')); addpath(fullfile(here, 'controllers', 'params'));
end
