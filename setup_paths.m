function setup_paths()
%SETUP_PATHS  Add the project folders to the MATLAB path.
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'model'), fullfile(root, 'controllers'), ...
        fullfile(root, 'trajectories'), fullfile(root, 'sim'), ...
        fullfile(root, 'analysis'));
end
