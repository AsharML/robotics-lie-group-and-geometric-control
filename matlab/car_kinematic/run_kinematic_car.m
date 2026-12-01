function results = run_kinematic_car(outDir)
%RUN_KINEMATIC_CAR Run Part 1 kinematic car simulations (linear & nonlinear).
%   results = RUN_KINEMATIC_CAR() runs all four Part 1 scenarios:
%     1. Linear heading-to-point convergence (Part 1b)
%     2. Linear heading-to-point limit cycle (Part 1c)
%     3. Nonlinear pose stabilization to (5, 8, 0) (Part 1e-i)
%     4. Nonlinear pose stabilization to (-10, -4, -pi/2) (Part 1e-ii)
%   results = RUN_KINEMATIC_CAR(outDir) also saves PNG plots into outDir.

savePlots = nargin >= 1 && ~isempty(outDir);
if savePlots && ~exist(outDir, 'dir')
    mkdir(outDir);
end

% 1. Linear Model (Part 1b)
in1 = Simulink.SimulationInput('Kinematic_car');
in1 = in1.setVariable('theta_0', pi/4);
in1 = in1.setVariable('ky', 2.9);
in1 = in1.setVariable('kv', 1.5);
in1 = in1.setModelParameter('StopTime', '11');
simOut1 = sim(in1);

if savePlots
    plotCarSummary(simOut1, 'Kinematic Car — Linear Heading Control (Part 1b)');
    saveas(gcf, fullfile(outDir, 'K_lin_comb.png'));
    close(gcf);
end

% 2. Limit Cycle (Part 1c)
in2 = Simulink.SimulationInput('Kinematic_car');
in2 = in2.setVariable('theta_0', pi/4);
in2 = in2.setVariable('ky', 1.8);
in2 = in2.setVariable('kv', 2.0);
in2 = in2.setModelParameter('StopTime', '40');
simOut2 = sim(in2);

if savePlots
    figure('Visible', 'off', 'Position', [100, 100, 960, 720]);
    plot(simOut2.X.Data, simOut2.Y.Data, 'LineWidth', 2);
    xlabel('X (m)'); ylabel('Y (m)');
    title('Y vs X (Limit Cycle, k_y = 1.8, k_v = 2.0)');
    legend('Y vs X'); grid on;
    saveas(gcf, fullfile(outDir, 'K_lin_LimC_Y vs X.png'));
    close(gcf);
end

% 3. Nonlinear Model - Case 1: (5, 8, 0) (Part 1e-i)
in3 = Simulink.SimulationInput('Kinematic_car_d');
in3 = in3.setVariable('theta_0', 0);
in3 = in3.setVariable('x_ref', 5);
in3 = in3.setVariable('y_ref', 8);
in3 = in3.setVariable('theta_ref', 0);
in3 = in3.setModelParameter('StopTime', '100');
simOut3 = sim(in3);

if savePlots
    plotCarSummary(simOut3, 'Kinematic Car — Nonlinear Pose Control to (5, 8, 0)');
    saveas(gcf, fullfile(outDir, 'K_Nonlin_comb1.png'));
    close(gcf);
end

% 4. Nonlinear Model - Case 2: (-10, -4, -pi/2) (Part 1e-ii)
in4 = Simulink.SimulationInput('Kinematic_car_d');
in4 = in4.setVariable('theta_0', 0);
in4 = in4.setVariable('x_ref', -10);
in4 = in4.setVariable('y_ref', -4);
in4 = in4.setVariable('theta_ref', -pi/2);
in4 = in4.setModelParameter('StopTime', '100');
simOut4 = sim(in4);

if savePlots
    plotCarSummary(simOut4, 'Kinematic Car — Nonlinear Pose Control to (-10, -4, -\pi/2)');
    saveas(gcf, fullfile(outDir, 'K_Nonlin_comb2.png'));
    close(gcf);
end

results = struct('linear', simOut1, 'limitCycle', simOut2, ...
                 'nonlinear1', simOut3, 'nonlinear2', simOut4);
end

function plotCarSummary(simOut, figTitle)
X = simOut.X;
Y = simOut.Y;
Theta = simOut.Theta;
Gamma = simOut.Gamma;
V = simOut.V;

figure('Visible', 'off', 'Position', [100, 100, 1440, 810]);
sgtitle(figTitle);

subplot(2, 3, 1);
plot(X.Time, X.Data, 'LineWidth', 2); hold on;
plot(Y.Time, Y.Data, 'LineWidth', 2); hold off;
xlabel('Time (s)'); ylabel('Position (m)');
title('X and Y vs Time'); legend('X', 'Y'); grid on;

subplot(2, 3, 2);
plot(X.Data, Y.Data, 'LineWidth', 2);
xlabel('X (m)'); ylabel('Y (m)');
title('Y vs X'); legend('Y vs X'); grid on;

subplot(2, 3, 3);
plot(Theta.Time, Theta.Data, 'LineWidth', 2);
xlabel('Time (s)'); ylabel('\theta (rad)');
title('\theta vs Time'); legend('\theta'); grid on;

subplot(2, 3, 4);
plot(Gamma.Time, Gamma.Data, 'LineWidth', 2);
xlabel('Time (s)'); ylabel('\gamma (rad)');
title('\gamma vs Time'); legend('\gamma'); grid on;

subplot(2, 3, 5);
plot(V.Time, V.Data, 'LineWidth', 2);
xlabel('Time (s)'); ylabel('V (m/s)');
title('V vs Time'); legend('V'); grid on;
end
