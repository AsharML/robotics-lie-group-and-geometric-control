function results = run_quadrotor_linear(outDir)
%RUN_QUADROTOR_LINEAR Run Part 3 cascaded linear PD quadrotor simulations.
%   results = RUN_QUADROTOR_LINEAR() runs:
%     - Part 3b: Hover stabilization at [1, 1, -2, pi/2] (quadcopter_Linear_new)
%     - Part 3c: 3D figure-8 trajectory tracking (quadcopter_Linear_C)
%   results = RUN_QUADROTOR_LINEAR(outDir) also saves PNG plots into outDir.

savePlots = nargin >= 1 && ~isempty(outDir);
if savePlots && ~exist(outDir, 'dir')
    mkdir(outDir);
end

% Part 3b: Hover stabilization
L_b = [3,    2;
       4,    6;
       2,    3;
       0.5,  2;
       0.5,  1;
       0.25, 1];

in1 = Simulink.SimulationInput('quadcopter_Linear_new');
in1 = assignQuadLinearGains(in1, L_b);
in1 = in1.setModelParameter('StopTime', '20');
simOut1 = sim(in1);

if savePlots
    plotQuadHover(simOut1);
    saveas(gcf, fullfile(outDir, 'Quadcopter_B.png'));
    close(gcf);
end

% Part 3c: Figure-8 tracking
L_c = [10, 0.5;
       10, 1;
        5, 3;
        3, 2;
        4, 1;
        2, 1];

in2 = Simulink.SimulationInput('quadcopter_Linear_C');
in2 = assignQuadLinearGains(in2, L_c);
in2 = in2.setModelParameter('StopTime', '20');
simOut2 = sim(in2);

if savePlots
    plotQuadFigure8Linear(simOut2, outDir);
end

results = struct('hover', simOut1, 'figure8', simOut2);
end

function simIn = assignQuadLinearGains(simIn, L)
simIn = simIn.setVariable('krP',   L(1, 1));
simIn = simIn.setVariable('krD',   L(1, 2));
simIn = simIn.setVariable('kpP',   L(2, 1));
simIn = simIn.setVariable('kpD',   L(2, 2));
simIn = simIn.setVariable('kdP',   L(3, 1));
simIn = simIn.setVariable('kdD',   L(3, 2));
simIn = simIn.setVariable('kyP',   L(4, 1));
simIn = simIn.setVariable('kyD',   L(4, 2));
simIn = simIn.setVariable('kphiP', L(5, 1));
simIn = simIn.setVariable('kphiD', L(5, 2));
simIn = simIn.setVariable('kTP',   L(6, 1));
simIn = simIn.setVariable('kTD',   L(6, 2));
end

function plotQuadHover(simOut)
Angles = simOut.Angles;
P = simOut.P.Data;
angNames = {'phi', 'theta', 'psi'};
posNames = {'P-North', 'P-East', 'P-Down'};

figure('Visible', 'off', 'Position', [100, 100, 1920, 1080]);
for i = 1:3
    subplot(2, 3, i);
    plot(Angles.Time, P(:, i), 'LineWidth', 2);
    xlabel('Time (s)'); ylabel([posNames{i}, ' (m)']);
    title([posNames{i}, ' vs Time']);
    grid on; grid minor;
end
for i = 1:3
    subplot(2, 3, i + 3);
    plot(Angles.Time, Angles.Data(:, i), 'LineWidth', 2);
    xlabel('Time (s)'); ylabel([angNames{i}, ' (rad)']);
    title([angNames{i}, ' vs Time']);
    grid on; grid minor;
end
end

function plotQuadFigure8Linear(simOut, outDir)
Angles = simOut.Angles;
Ang_ref = squeeze(simOut.Ang_ref.Data)';
P = simOut.P.Data;
P_ref1 = simOut.P_ref.Data;
P_ref = P_ref1(:, 1:3);
f_d = P_ref1(:, 4);
Torques = simOut.Tau.Data;

angNames = {'phi', 'theta', 'psi'};
posNames = {'P-North', 'P-East', 'P-Down'};

figure('Visible', 'off', 'Position', [100, 100, 1920, 1080]);
for i = 1:3
    subplot(3, 3, i);
    plot(Angles.Time, P_ref(:, i), 'LineWidth', 2); hold on;
    plot(Angles.Time, P(:, i), 'LineWidth', 2); hold off;
    xlabel('Time (s)'); ylabel([posNames{i}, ' (m)']);
    title([posNames{i}, ' vs Time']);
    legend('Ref pos', 'Current pos');
    grid on; grid minor;
end
for i = 1:3
    subplot(3, 3, i + 3);
    plot(Angles.Time, Ang_ref(:, i), 'LineWidth', 2); hold on;
    plot(Angles.Time, Angles.Data(:, i), 'LineWidth', 2, 'LineStyle', '-.'); hold off;
    xlabel('Time (s)'); ylabel([angNames{i}, ' (rad)']);
    title([angNames{i}, ' vs Time']);
    legend('Ref attitude', 'Current attitude');
    grid on; grid minor;
end
for i = 1:3
    subplot(3, 3, i + 6);
    plot(Angles.Time, Torques(:, i), 'LineWidth', 2);
    xlabel('Time (s)'); ylabel(['Tau_', num2str(i), ' (Nm)']);
    title(['Tau_', num2str(i), ' vs Time']);
    grid on; grid minor;
end
saveas(gcf, fullfile(outDir, 'Quadcopter_C.png'));
close(gcf);

figure('Visible', 'off', 'Position', [100, 100, 960, 600]);
plot(Angles.Time, f_d, 'LineWidth', 2);
xlabel('Time (s)'); ylabel('f_d (N)');
title('f_d vs Time');
grid on; grid minor;
saveas(gcf, fullfile(outDir, 'Quadcopter_C_f.png'));
close(gcf);
end
