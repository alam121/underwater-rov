%% Design LQR Controller for ROV
% This script demonstrates how to design an LQR controller after you've
% extracted the A and B matrices using extract_lqr_model.m
%
% Prerequisites:
%   1. Run sysid_lqr_data_collection.py to collect data
%   2. Run extract_lqr_model.m to get A and B matrices
%   3. Load the resulting rov_lqr_model.mat file
%
% Usage:
%   >> design_lqr_controller
%   or
%   >> design_lqr_controller('rov_lqr_model.mat', 'aggressive')
%
% Author: Auto-generated for ROV LQR Control
% Date: 2025-11-06

function [K, sys_cl, metrics] = design_lqr_controller(model_file, tuning_preset)
    
    if nargin < 1
        model_file = 'rov_lqr_model.mat';
    end
    
    if nargin < 2
        tuning_preset = 'balanced';  % Options: 'conservative', 'balanced', 'aggressive'
    end
    
    %% Load the identified model
    fprintf('========================================\n');
    fprintf('ROV LQR CONTROLLER DESIGN\n');
    fprintf('========================================\n\n');
    
    fprintf('Loading model from: %s\n', model_file);
    
    if ~exist(model_file, 'file')
        error('Model file not found! Run extract_lqr_model.m first.');
    end
    
    data = load(model_file);
    A = data.A;
    B = data.B;
    C = data.C;
    D = data.D;
    
    n_states = size(A, 1);
    n_inputs = size(B, 2);
    
    fprintf('  States: %d\n', n_states);
    fprintf('  Inputs: %d\n', n_inputs);
    fprintf('\n');
    
    %% Display open-loop properties
    fprintf('Open-Loop System Properties:\n');
    eig_ol = eig(A);
    fprintf('  Eigenvalues:\n');
    for i = 1:length(eig_ol)
        if abs(imag(eig_ol(i))) < 1e-6
            fprintf('    λ%d = %.4f (real)\n', i, real(eig_ol(i)));
        else
            fprintf('    λ%d = %.4f %+.4fi (ω = %.4f rad/s)\n', ...
                i, real(eig_ol(i)), imag(eig_ol(i)), abs(imag(eig_ol(i))));
        end
    end
    
    if all(real(eig_ol) < 0)
        fprintf('  ✓ System is open-loop stable\n');
    else
        fprintf('  ⚠️  System is open-loop unstable (expected for ROV)\n');
    end
    fprintf('\n');
    
    %% Define LQR weighting matrices based on tuning preset
    fprintf('LQR Tuning Preset: %s\n', tuning_preset);
    
    switch lower(tuning_preset)
        case 'conservative'
            % Conservative: prioritize smooth control, tolerate larger errors
            Q_diag = [5, 5, 5, 0.5, 0.5, 0.5];
            R_diag = [10, 10, 10, 10];
            
        case 'balanced'
            % Balanced: good tracking with moderate control effort
            Q_diag = [10, 10, 10, 1, 1, 1];
            R_diag = [1, 1, 1, 1];
            
        case 'aggressive'
            % Aggressive: tight tracking, high control effort
            Q_diag = [50, 50, 50, 5, 5, 5];
            R_diag = [0.1, 0.1, 0.1, 0.1];
            
        otherwise
            error('Unknown tuning preset: %s', tuning_preset);
    end
    
    Q = diag(Q_diag);
    R = diag(R_diag);
    
    fprintf('  Q (state cost): diag([%.1f, %.1f, %.1f, %.1f, %.1f, %.1f])\n', Q_diag);
    fprintf('  R (input cost): diag([%.1f, %.1f, %.1f, %.1f])\n', R_diag);
    fprintf('\n');
    
    %% Check controllability
    fprintf('Checking controllability...\n');
    Co = ctrb(A, B);
    rank_Co = rank(Co);
    
    fprintf('  Controllability matrix rank: %d (should be %d)\n', rank_Co, n_states);
    
    if rank_Co < n_states
        warning('System is not fully controllable! Some states cannot be controlled.');
        fprintf('  This may indicate:\n');
        fprintf('  - Poor data quality\n');
        fprintf('  - Insufficient actuator authority\n');
        fprintf('  - Wrong model order\n');
        fprintf('  Proceeding anyway, but results may be suboptimal.\n');
    else
        fprintf('  ✓ System is fully controllable\n');
    end
    fprintf('\n');
    
    %% Solve LQR problem
    fprintf('Computing LQR gain matrix K...\n');
    
    try
        [K, S, P] = lqr(A, B, Q, R);
        fprintf('  ✓ LQR solution computed successfully\n');
    catch ME
        error('LQR computation failed: %s', ME.message);
    end
    
    fprintf('  K matrix size: %dx%d\n', size(K, 1), size(K, 2));
    fprintf('\n');
    
    % Display K matrix
    fprintf('LQR Gain Matrix K:\n');
    fprintf('  (Control law: u = -K*x)\n\n');
    
    state_names = {'Surge', 'Sway', 'Heave', 'Roll', 'Pitch', 'Yaw'};
    input_names = {'Act0', 'Act1', 'Act2', 'Act3'};
    
    fprintf('         ');
    for j = 1:length(state_names)
        fprintf('%8s ', state_names{j});
    end
    fprintf('\n');
    
    for i = 1:size(K, 1)
        fprintf('  %4s: ', input_names{i});
        for j = 1:size(K, 2)
            fprintf('%8.4f ', K(i, j));
        end
        fprintf('\n');
    end
    fprintf('\n');
    
    %% Analyze closed-loop system
    fprintf('Closed-Loop System Analysis:\n');
    
    A_cl = A - B*K;
    eig_cl = eig(A_cl);
    
    fprintf('  Closed-loop eigenvalues:\n');
    for i = 1:length(eig_cl)
        if abs(imag(eig_cl(i))) < 1e-6
            fprintf('    λ%d = %.4f (τ = %.4f s)\n', ...
                i, real(eig_cl(i)), -1/real(eig_cl(i)));
        else
            freq_hz = abs(imag(eig_cl(i))) / (2*pi);
            damping = -real(eig_cl(i)) / abs(eig_cl(i));
            fprintf('    λ%d = %.4f %+.4fi (f = %.3f Hz, ζ = %.3f)\n', ...
                i, real(eig_cl(i)), imag(eig_cl(i)), freq_hz, damping);
        end
    end
    fprintf('\n');
    
    if all(real(eig_cl) < 0)
        fprintf('  ✓ Closed-loop system is STABLE!\n');
    else
        fprintf('  ⚠️  WARNING: Closed-loop system is UNSTABLE!\n');
        fprintf('     Some poles have positive real parts.\n');
        fprintf('     Try:\n');
        fprintf('     - Increasing Q weights\n');
        fprintf('     - Checking model quality\n');
        fprintf('     - Using a different tuning preset\n');
    end
    fprintf('\n');
    
    % Compute performance metrics
    max_settling_time = max(-4 ./ real(eig_cl(real(eig_cl) < 0)));
    max_damping = max(-real(eig_cl) ./ abs(eig_cl));
    
    fprintf('  Performance metrics:\n');
    fprintf('    Approximate settling time: %.2f seconds\n', max_settling_time);
    fprintf('    Maximum damping ratio: %.3f\n', max_damping);
    fprintf('\n');
    
    %% Create closed-loop state-space system
    sys_cl = ss(A_cl, B, C, D);
    
    %% Plotting
    fprintf('Generating plots...\n');
    
    % Figure 1: Pole locations
    figure('Name', 'LQR Controller Analysis', 'Position', [100, 100, 1400, 600]);
    
    subplot(1, 3, 1);
    hold on;
    plot(real(eig_ol), imag(eig_ol), 'rx', 'MarkerSize', 12, 'LineWidth', 2);
    plot(real(eig_cl), imag(eig_cl), 'bo', 'MarkerSize', 10, 'LineWidth', 2);
    xline(0, 'k--', 'LineWidth', 1.5);
    grid on;
    xlabel('Real Part');
    ylabel('Imaginary Part');
    title('Pole Locations');
    legend('Open-Loop', 'Closed-Loop', 'Stability Boundary', 'Location', 'best');
    axis equal;
    
    % Zoom to show relevant region
    xlim([min(real(eig_cl))-1, max([0, max(real(eig_ol))])+1]);
    
    subplot(1, 3, 2);
    step(sys_cl, 10);  % 10-second step response
    title('Closed-Loop Step Response');
    grid on;
    
    subplot(1, 3, 3);
    impulse(sys_cl, 10);
    title('Closed-Loop Impulse Response');
    grid on;
    
    % Figure 2: Gain matrix visualization
    figure('Name', 'LQR Gain Matrix', 'Position', [150, 150, 800, 500]);
    imagesc(K);
    colorbar;
    colormap('jet');
    xlabel('State');
    ylabel('Input (Actuator)');
    title('LQR Gain Matrix K (u = -Kx)');
    set(gca, 'XTick', 1:6, 'XTickLabel', state_names);
    set(gca, 'YTick', 1:4, 'YTickLabel', input_names);
    
    % Add text annotations
    for i = 1:size(K, 1)
        for j = 1:size(K, 2)
            text(j, i, sprintf('%.3f', K(i,j)), ...
                'HorizontalAlignment', 'center', ...
                'Color', 'w', 'FontSize', 10);
        end
    end
    
    fprintf('✓ Plots generated\n');
    fprintf('\n');
    
    %% Save results
    output_file = sprintf('lqr_controller_%s.mat', tuning_preset);
    fprintf('Saving results to: %s\n', output_file);
    
    metrics = struct();
    metrics.eig_openloop = eig_ol;
    metrics.eig_closedloop = eig_cl;
    metrics.settling_time = max_settling_time;
    metrics.max_damping = max_damping;
    metrics.controllable = (rank_Co == n_states);
    metrics.stable = all(real(eig_cl) < 0);
    
    save(output_file, 'K', 'Q', 'R', 'A_cl', 'sys_cl', 'metrics', ...
         'A', 'B', 'C', 'D', 'tuning_preset');
    
    fprintf('✓ Controller saved\n');
    fprintf('\n');
    
    %% Print implementation guide
    fprintf('========================================\n');
    fprintf('IMPLEMENTATION ON YOUR ROV:\n');
    fprintf('========================================\n\n');
    
    fprintf('The LQR control law is:\n');
    fprintf('  u = -K * x\n\n');
    
    fprintf('Where:\n');
    fprintf('  u = [actuator_0, actuator_1, actuator_2, actuator_3]ᵀ\n');
    fprintf('  x = [surge_vel, sway_vel, heave_vel, roll, pitch, yaw]ᵀ\n');
    fprintf('  K = your computed gain matrix (%dx%d)\n\n', size(K, 1), size(K, 2));
    
    fprintf('Python/C++ Implementation:\n');
    fprintf('  K = np.array([\n');
    for i = 1:size(K, 1)
        fprintf('      [');
        for j = 1:size(K, 2)
            fprintf('%.6f', K(i, j));
            if j < size(K, 2)
                fprintf(', ');
            end
        end
        if i < size(K, 1)
            fprintf('],\n');
        else
            fprintf(']\n');
        end
    end
    fprintf('  ])\n\n');
    
    fprintf('  # In your control loop:\n');
    fprintf('  state = np.array([surge, sway, heave, roll, pitch, yaw])\n');
    fprintf('  control = -K @ state  # Matrix multiplication\n\n');
    
    fprintf('IMPORTANT NOTES:\n');
    fprintf('  1. Units: Ensure velocities are in m/s, angles in radians\n');
    fprintf('  2. Reference: This is regulation (x=0). For tracking, use:\n');
    fprintf('       u = -K*(x - x_desired)\n');
    fprintf('  3. Saturation: Limit actuator commands to valid range\n');
    fprintf('  4. Testing: Start with low gains, gradually increase\n');
    fprintf('  5. Safety: Keep manual override ready!\n\n');
    
    fprintf('========================================\n');
    
end
