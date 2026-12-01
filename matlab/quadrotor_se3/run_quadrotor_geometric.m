function simOut = run_quadrotor_geometric(outDir)
%RUN_QUADROTOR_GEOMETRIC Run Part 3d-e SE(3) geometric quadrotor tracking.
%   simOut = RUN_QUADROTOR_GEOMETRIC() initializes the drone upside-down
%   at [phi, theta, psi] = [0, pi, 0] and pD(0) = -4 m, and tracks the
%   3D figure-8 trajectory for 20 s (2 circuits).
%   simOut = RUN_QUADROTOR_GEOMETRIC(outDir) also saves PNG plots into outDir.

savePlots = nargin >= 1 && ~isempty(outDir);
if savePlots && ~exist(outDir, 'dir')
    mkdir(outDir);
end

Gain_list = [1.6, 2.5, 150, 3.5]; % [kP, kV, kR, kW]
R_in = euler_R_ZYX(0, pi, 0, 'r');

in = Simulink.SimulationInput('quadcopter_simulink_D');
in = in.setVariable('Gain_list', Gain_list);
in = in.setVariable('R_in', R_in);
in = in.setModelParameter('StopTime', '20');
simOut = sim(in);

if savePlots
    Angles = simOut.Angles;
    P = simOut.P.Data;
    P_ref = simOut.P_ref.Data;
    Torques = simOut.Tau.Data;
    f_d = simOut.f_d.Data;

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
        plot(Angles.Time, Angles.Data(:, i), 'LineWidth', 2);
        xlabel('Time (s)'); ylabel([angNames{i}, ' (rad)']);
        title([angNames{i}, ' vs Time']);
        grid on; grid minor;
    end
    for i = 1:3
        subplot(3, 3, i + 6);
        plot(Angles.Time, Torques(:, i), 'LineWidth', 2);
        xlabel('Time (s)'); ylabel(['Tau_', num2str(i), ' (Nm)']);
        title(['Tau_', num2str(i), ' vs Time']);
        grid on; grid minor;
    end
    saveas(gcf, fullfile(outDir, 'Quadcopter_E.png'));
    close(gcf);

    figure('Visible', 'off', 'Position', [100, 100, 960, 600]);
    plot(Angles.Time, f_d, 'LineWidth', 2);
    xlabel('Time (s)'); ylabel('f_d (N)');
    title('f_d vs Time');
    grid on; grid minor;
    saveas(gcf, fullfile(outDir, 'Quadcopter_E_f.png'));
    close(gcf);
end
end
