function results = run_satellite_linear(outDir)
%RUN_SATELLITE_LINEAR Run Part 2 linear Euler-angle PD satellite simulations.
%   results = RUN_SATELLITE_LINEAR() simulates stabilization of:
%     - Part 2c: (pi/6, pi/6, pi/6)
%     - Part 2d: (2*pi/3, 2*pi/3, 2*pi/3) showing Euler-singularity instability
%   results = RUN_SATELLITE_LINEAR(outDir) also saves PNG plots into outDir.

savePlots = nargin >= 1 && ~isempty(outDir);
if savePlots && ~exist(outDir, 'dir')
    mkdir(outDir);
end

% Part 2c: (pi/6, pi/6, pi/6)
in1 = Simulink.SimulationInput('satellite_simulink');
in1 = in1.setVariable('kp1', 1);   in1 = in1.setVariable('kp2', 1);   in1 = in1.setVariable('kp3', 1);
in1 = in1.setVariable('kd1', 5);   in1 = in1.setVariable('kd2', 5);   in1 = in1.setVariable('kd3', 5);
in1 = in1.setVariable('phi_ref', pi/6);
in1 = in1.setVariable('theta_ref', pi/6);
in1 = in1.setVariable('psi_ref', pi/6);
in1 = in1.setModelParameter('StopTime', '30');
simOut1 = sim(in1);

if savePlots
    plotSatLinear(simOut1);
    saveas(gcf, fullfile(outDir, 'Satellite_C.png'));
    close(gcf);
end

% Part 2d: (2*pi/3, 2*pi/3, 2*pi/3)
in2 = Simulink.SimulationInput('satellite_simulink');
in2 = in2.setVariable('kp1', 0.1); in2 = in2.setVariable('kp2', 0.1); in2 = in2.setVariable('kp3', 0.1);
in2 = in2.setVariable('kd1', 5);   in2 = in2.setVariable('kd2', 5);   in2 = in2.setVariable('kd3', 5);
in2 = in2.setVariable('phi_ref', 2*pi/3);
in2 = in2.setVariable('theta_ref', 2*pi/3);
in2 = in2.setVariable('psi_ref', 2*pi/3);
in2 = in2.setModelParameter('StopTime', '21.2');
simOut2 = sim(in2);

if savePlots
    plotSatLinear(simOut2);
    saveas(gcf, fullfile(outDir, 'Satellite_D.png'));
    close(gcf);
end

results = struct('part2c', simOut1, 'part2d', simOut2);
end

function plotSatLinear(simOut)
Angles = simOut.Angles;
Tau = simOut.Tau;
names = {'phi', 'theta', 'psi'};

figure('Visible', 'off', 'Position', [100, 100, 1920, 1080]);
for i = 1:3
    subplot(2, 3, i);
    plot(Angles.Time, Angles.Data(:, i), 'LineWidth', 2);
    xlabel('Time (s)'); ylabel([names{i}, ' (rad)']);
    title([names{i}, ' vs Time']);
    grid on; grid minor;
end
for i = 1:3
    subplot(2, 3, i + 3);
    plot(Tau.Time, Tau.Data(:, i), 'LineWidth', 2);
    xlabel('Time (s)'); ylabel(['Tau_', num2str(i), ' (Nm)']);
    title(['Tau_', num2str(i), ' vs Time']);
    grid on; grid minor;
end
end
