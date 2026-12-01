function results = run_satellite_nonlinear(outDir)
%RUN_SATELLITE_NONLINEAR Run Part 2 geometric SO(3) satellite attitude simulations.
%   results = RUN_SATELLITE_NONLINEAR() simulates stabilization of:
%     - Part 2f: R_ref = eul2rotm([pi/6, pi/6, pi/6], 'ZYX')
%     - Part 2g: R_ref = eul2rotm([2*pi/3, 2*pi/3, 2*pi/3], 'ZYX')
%   results = RUN_SATELLITE_NONLINEAR(outDir) also saves PNG plots into outDir.

savePlots = nargin >= 1 && ~isempty(outDir);
if savePlots && ~exist(outDir, 'dir')
    mkdir(outDir);
end

a_weights = [2, 4, 6];

% Part 2f: (pi/6, pi/6, pi/6)
R_ref1 = euler_R_ZYX(pi/6, pi/6, pi/6, 'r');
in1 = Simulink.SimulationInput('satellite_simulink_E');
in1 = in1.setVariable('R_ref', R_ref1);
in1 = in1.setVariable('a', a_weights);
in1 = in1.setModelParameter('StopTime', '50');
simOut1 = sim(in1);

if savePlots
    plotSatAngles(simOut1);
    saveas(gcf, fullfile(outDir, 'Satellite_F.png'));
    close(gcf);
end

% Part 2g: (2*pi/3, 2*pi/3, 2*pi/3)
R_ref2 = euler_R_ZYX(2*pi/3, 2*pi/3, 2*pi/3, 'r');
in2 = Simulink.SimulationInput('satellite_simulink_E');
in2 = in2.setVariable('R_ref', R_ref2);
in2 = in2.setVariable('a', a_weights);
in2 = in2.setModelParameter('StopTime', '30');
simOut2 = sim(in2);

eulEnd = simOut2.Angles.Data(end, :); % [phi, theta, psi]
R_final = euler_R_ZYX(eulEnd(1), eulEnd(2), eulEnd(3), 'r');

if savePlots
    plotSatAngles(simOut2);
    saveas(gcf, fullfile(outDir, 'Satellite_G.png'));
    close(gcf);
end

results = struct('part2f', simOut1, 'part2g', simOut2, ...
                 'R_ref_2g', R_ref2, 'R_final_2g', R_final);
end

function plotSatAngles(simOut)
Angles = simOut.Angles;
names = {'phi', 'theta', 'psi'};

figure('Visible', 'off', 'Position', [100, 100, 1920, 540]);
for i = 1:3
    subplot(1, 3, i);
    plot(Angles.Time, Angles.Data(:, i), 'LineWidth', 2);
    xlabel('Time (s)'); ylabel([names{i}, ' (rad)']);
    title([names{i}, ' vs Time']);
    grid on; grid minor;
end
end
