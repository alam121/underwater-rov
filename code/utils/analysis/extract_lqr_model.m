%% LQR System Identification - Extract A and B Matrices
% This script processes the data collected from sysid_lqr_data_collection.py
% and extracts the state-space matrices A and B for LQR controller design.
%
% System Model:
%   ẋ = Ax + Bu
%   where:
%     x = [surge_vel, sway_vel, heave_vel, roll, pitch, yaw]' (6 states)
%     u = [actuator_0, actuator_1, actuator_2, actuator_3]' (4 inputs)
%
% Usage:
%   1. Run sysid_lqr_data_collection.py to collect data
%   2. Load the generated .mat file:
%      >> extract_lqr_model('sysid_lqr_chirp_20251106_123456.mat')
%   3. The A and B matrices will be saved to 'rov_lqr_model.mat'
%
% Author: Auto-generated for ROV LQR System ID
% Date: 2025-11-06

function [sys_c, sys_d, A, B, C, D] = extract_lqr_model(datafile, varargin)
    %% Parse inputs
    p = inputParser;
    addRequired(p, 'datafile', @ischar);
    addParameter(p, 'model_order', 6, @isnumeric);  % Number of states
    addParameter(p, 'plot_results', true, @islogical);
    addParameter(p, 'output_file', 'rov_lqr_model.mat', @ischar);
    addParameter(p, 'detrend_data', true, @islogical);  % Remove DC offset
    addParameter(p, 'convert_angles', true, @islogical);  % Convert deg to rad
    parse(p, datafile, varargin{:});
    
    model_order = p.Results.model_order;
    plot_results = p.Results.plot_results;
    output_file = p.Results.output_file;
    detrend_data = p.Results.detrend_data;
    convert_angles = p.Results.convert_angles;
    
    %% Load experimental data
    fprintf('Loading data from: %s\n', datafile);
    data = load(datafile);
    
    % Extract variables
    time = data.time;
    states = data.states;  % Shape: (N, 6)
    inputs = data.inputs;  % Shape: (N, 4)
    Ts = 1 / data.sampling_rate;  % Sampling period
    
    fprintf('  Samples: %d\n', length(time));
    fprintf('  Duration: %.2f seconds\n', time(end));
    fprintf('  Sampling rate: %.1f Hz (Ts = %.4f s)\n', data.sampling_rate, Ts);
    fprintf('  Experiment type: %s\n', data.experiment_type);
    fprintf('\n');
    
    %% Pre-process data
    fprintf('Pre-processing data...\n');
    
    % Convert angles from degrees to radians if requested
    if convert_angles
        fprintf('  Converting roll, pitch, yaw to radians\n');
        states(:, 4:6) = deg2rad(states(:, 4:6));
    end
    
    % Remove mean (detrend) to focus on dynamics around operating point
    if detrend_data
        fprintf('  Removing DC offset from states and inputs\n');
        states_mean = mean(states, 1);
        inputs_mean = mean(inputs, 1);
        states = states - states_mean;
        inputs = inputs - inputs_mean;
    end
    
    fprintf('\n');
    
    %% Create iddata object
    fprintf('Creating iddata object for system identification...\n');
    exp_data = iddata(states, inputs, Ts);
    
    % Set variable names for clarity
    exp_data.InputName = {'Actuator_0', 'Actuator_1', 'Actuator_2', 'Actuator_3'};
    exp_data.OutputName = {'Surge_vel', 'Sway_vel', 'Heave_vel', 'Roll', 'Pitch', 'Yaw'};
    exp_data.TimeUnit = 'seconds';
    
    fprintf('  Input signals: %s\n', strjoin(exp_data.InputName, ', '));
    fprintf('  Output signals: %s\n', strjoin(exp_data.OutputName, ', '));
    fprintf('\n');
    
    %% Estimate continuous-time state-space model
    fprintf('Estimating continuous-time state-space model...\n');
    fprintf('  Model order: %d states\n', model_order);
    fprintf('  This may take a few minutes...\n');
    
    % Estimate using ssest (subspace identification)
    opt = ssestOptions;
    opt.Display = 'on';
    opt.Focus = 'simulation';  % Optimize for time-domain simulation
    
    sys_c = ssest(exp_data, model_order, 'Ts', 0, opt);  % Continuous-time
    
    fprintf('\n');
    fprintf('✓ Continuous-time model estimated\n');
    fprintf('  Fit to estimation data: %.2f%%\n', goodnessOfFit(sim(sys_c, exp_data), exp_data, 'NRMSE') * 100);
    
    %% Also estimate discrete-time model for comparison
    fprintf('\nEstimating discrete-time state-space model...\n');
    sys_d = ssest(exp_data, model_order, 'Ts', Ts, opt);
    
    fprintf('✓ Discrete-time model estimated\n');
    fprintf('  Fit to estimation data: %.2f%%\n', goodnessOfFit(sim(sys_d, exp_data), exp_data, 'NRMSE') * 100);
    fprintf('\n');
    
    %% Extract A, B, C, D matrices (continuous-time)
    [A, B, C, D] = ssdata(sys_c);
    
    fprintf('State-Space Matrices (Continuous-Time):\n');
    fprintf('  A matrix: %dx%d\n', size(A, 1), size(A, 2));
    fprintf('  B matrix: %dx%d\n', size(B, 1), size(B, 2));
    fprintf('  C matrix: %dx%d\n', size(C, 1), size(C, 2));
    fprintf('  D matrix: %dx%d\n', size(D, 1), size(D, 2));
    fprintf('\n');
    
    % Display A matrix
    fprintf('A matrix (state dynamics):\n');
    disp(A);
    fprintf('\n');
    
    % Display B matrix
    fprintf('B matrix (input influence):\n');
    disp(B);
    fprintf('\n');
    
    %% Check stability
    eigenvalues = eig(A);
    fprintf('System Eigenvalues (poles):\n');
    for i = 1:length(eigenvalues)
        fprintf('  λ%d = %.4f %+.4fi (real part: %.4f)\n', ...
            i, real(eigenvalues(i)), imag(eigenvalues(i)), real(eigenvalues(i)));
    end
    
    if all(real(eigenvalues) < 0)
        fprintf('✓ System is STABLE (all poles have negative real parts)\n');
    else
        fprintf('⚠️  WARNING: System is UNSTABLE (some poles have positive real parts)\n');
        fprintf('   This is expected for open-loop ROV dynamics\n');
    end
    fprintf('\n');
    
    %% Save results
    fprintf('Saving results to: %s\n', output_file);
    save(output_file, 'A', 'B', 'C', 'D', 'sys_c', 'sys_d', ...
         'eigenvalues', 'exp_data', 'Ts', 'states_mean', 'inputs_mean');
    fprintf('✓ Model saved successfully\n');
    fprintf('\n');
    
    %% Plot results
    if plot_results
        fprintf('Generating validation plots...\n');
        
        figure('Name', 'System Identification Results', 'Position', [100, 100, 1200, 800]);
        
        % Plot 1: Model fit
        subplot(2, 2, 1);
        compare(exp_data, sys_c, sys_d);
        title('Model Validation: Measured vs. Simulated');
        legend('Measured', 'Continuous Model', 'Discrete Model');
        grid on;
        
        % Plot 2: Pole-zero map
        subplot(2, 2, 2);
        pzmap(sys_c);
        title('Pole-Zero Map (Continuous-Time)');
        grid on;
        
        % Plot 3: Step response
        subplot(2, 2, 3);
        step(sys_c);
        title('Step Response (All Inputs)');
        grid on;
        
        % Plot 4: Bode plot (first input)
        subplot(2, 2, 4);
        bode(sys_c(1:6, 1));  % Bode for first input
        title('Bode Plot (Actuator 0 → All States)');
        grid on;
        
        % Additional figure: Input-output correlation
        figure('Name', 'Data Quality Check', 'Position', [150, 150, 1200, 600]);
        
        for i = 1:4
            subplot(2, 4, i);
            plot(time, inputs(:, i));
            xlabel('Time (s)');
            ylabel(sprintf('Input %d', i-1));
            title(sprintf('Actuator %d Command', i-1));
            grid on;
        end
        
        for i = 1:4
            subplot(2, 4, 4 + i);
            plot(time, states(:, i));
            xlabel('Time (s)');
            if i <= 3
                ylabel(sprintf('Velocity (m/s)'));
                title(data.state_names{i});
            else
                ylabel('Angle (rad)');
                title(data.state_names{i});
            end
            grid on;
        end
        
        fprintf('✓ Plots generated\n');
    end
    
    %% Print usage instructions
    fprintf('\n');
    fprintf('========================================\n');
    fprintf('NEXT STEPS FOR LQR CONTROLLER DESIGN:\n');
    fprintf('========================================\n');
    fprintf('\n');
    fprintf('1. Load the saved model:\n');
    fprintf('   >> load(''%s'');\n', output_file);
    fprintf('\n');
    fprintf('2. Design LQR controller:\n');
    fprintf('   >> Q = diag([10, 10, 10, 1, 1, 1]);  %% State weights\n');
    fprintf('   >> R = diag([1, 1, 1, 1]);            %% Input weights\n');
    fprintf('   >> K = lqr(A, B, Q, R);               %% Compute LQR gain\n');
    fprintf('\n');
    fprintf('3. Verify closed-loop stability:\n');
    fprintf('   >> A_cl = A - B*K;\n');
    fprintf('   >> eig(A_cl)  %% Should have negative real parts\n');
    fprintf('\n');
    fprintf('4. Simulate closed-loop response:\n');
    fprintf('   >> sys_cl = ss(A - B*K, B, C, D);\n');
    fprintf('   >> step(sys_cl);\n');
    fprintf('\n');
    fprintf('5. Export K matrix for your ROV controller:\n');
    fprintf('   >> save(''lqr_gains.mat'', ''K'', ''Q'', ''R'');\n');
    fprintf('\n');
    fprintf('========================================\n');
    fprintf('\n');
    
end
