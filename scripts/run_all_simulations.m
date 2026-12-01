function run_all_simulations(saveAssets)
%RUN_ALL_SIMULATIONS Verify all MATLAB unit tests, mtree syntax, and Simulink runs.
%   RUN_ALL_SIMULATIONS() runs unit tests and all Simulink case studies in
%   a temporary cache directory so the repository stays clean.
%   RUN_ALL_SIMULATIONS(true) also regenerates comparison figures into assets/.

if nargin < 1
    saveAssets = false;
end

scriptsDir = fileparts(mfilename('fullpath'));
repoRoot = fileparts(scriptsDir);
run(fullfile(repoRoot, 'matlab', 'startup.m'));

% Run mtree across all .m files
mFiles = dir(fullfile(repoRoot, '**', '*.m'));
for k = 1:numel(mFiles)
    p = fullfile(mFiles(k).folder, mFiles(k).name);
    tree = mtree(p, '-file');
    errs = tree.mtfind('Kind', 'ERR');
    if ~isempty(errs)
        error('mtree parse error in %s: %s', p, strjoin(strings(errs), '; '));
    end
end
fprintf('mtree check passed (%d files, 0 errors).\n', numel(mFiles));

% Run unit tests
testResults = runtests(fullfile(repoRoot, 'tests', 'test_kinematics.m'));
assert(~any([testResults.Failed]), 'Unit tests failed.');
fprintf('Unit tests passed (%d/%d).\n', sum([testResults.Passed]), numel(testResults));

% Run Simulink simulations with cache isolated to tempdir
origDir = pwd;
cacheDir = fullfile(tempdir, 'mece651_sim_cache');
if ~exist(cacheDir, 'dir')
    mkdir(cacheDir);
end
cleanupObj = onCleanup(@() cd(origDir));
cd(cacheDir);

outDir = '';
if saveAssets
    outDir = fullfile(repoRoot, 'assets');
end

carRes = run_kinematic_car(outDir);
assert(norm([carRes.nonlinear1.X.Data(end) - 5, carRes.nonlinear1.Y.Data(end) - 8]) < 1e-2, ...
    'Kinematic car nonlinear case 1 failed to converge.');
assert(norm([carRes.nonlinear2.X.Data(end) + 10, carRes.nonlinear2.Y.Data(end) + 4]) < 1e-2, ...
    'Kinematic car nonlinear case 2 failed to converge.');

satLinRes = run_satellite_linear(outDir);
assert(max(abs(satLinRes.part2c.Angles.Data(end, :) - pi/6)) < 1e-2, ...
    'Satellite linear 2c failed to converge.');

satNlRes = run_satellite_nonlinear(outDir);
assert(norm(satNlRes.R_final_2g - satNlRes.R_ref_2g, 'fro') < 1e-2, ...
    'Satellite geometric SO(3) 2g failed to converge to R_ref.');

quadLinRes = run_quadrotor_linear(outDir);
assert(norm(quadLinRes.hover.P.Data(end, :) - [1, 1, -2]) < 5e-2, ...
    'Quadrotor linear hover failed to converge.');

quadGeoRes = run_quadrotor_geometric(outDir);
posErr = norm(quadGeoRes.P.Data(end, :) - quadGeoRes.P_ref.Data(end, :));
assert(posErr < 5e-2, 'Quadrotor geometric SE(3) tracking error too large: %.4f', posErr);

fprintf('All Simulink simulations verified cleanly (quadrotor final pos error = %.4f m, satellite R_err = %.4f).\n', ...
    posErr, norm(satNlRes.R_final_2g - satNlRes.R_ref_2g, 'fro'));
end
