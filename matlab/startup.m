function rootDir = startup()
%STARTUP Add all repository MATLAB/Simulink directories to the MATLAB path.
%   rootDir = STARTUP() adds the Lie-group kinematics library, shared
%   control helpers, controllers, Simulink case-study folders, scripts, and
%   unit tests to the MATLAB path and returns the repository root path.

thisDir = fileparts(mfilename('fullpath'));
rootDir = fileparts(thisDir);

subDirs = {
    fullfile(thisDir, 'kinematics')
    fullfile(thisDir, 'common')
    fullfile(thisDir, 'controllers')
    fullfile(thisDir, 'car_kinematic')
    fullfile(thisDir, 'satellite_so3')
    fullfile(thisDir, 'quadrotor_se3')
    fullfile(rootDir, 'scripts')
    fullfile(rootDir, 'tests')
};

for k = 1:numel(subDirs)
    if exist(subDirs{k}, 'dir')
        addpath(subDirs{k});
    end
end
end
