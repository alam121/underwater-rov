%% LQR Model Split-Sample Validation
% This script performs rigorous split-sample validation for LQR system identification:
%   1. Split data into 80% training (system ID) and 20% validation
%   2. Identify state-space model (A, B, C, D) using training data
%   3. Simulate the model on validation input data
%   4. Compare simulated output vs. actual measured output
%   5. Compute validation metrics (NRMSE, R², correlation, etc.)
%
% Full-State Model:
%   ẋ = Ax + Bu
%   y = Cx + Du
%   where:
%     x = [surge_vel, sway_vel, heave_vel, roll, pitch, yaw]' (6 states)
%     u = [actuator_0, actuator_1, actuator_2, actuator_3]' (4 inputs)
%     y = x (all states are measured outputs)
%
% Usage:
%   >> validate_lqr_model_split_sample('sysid_lqr_chirp_20251106_175124.mat')
%   or with custom parameters:
%   >> validate_lqr_model_split_sample('experiment.mat', ...
%          'train_fraction', 0.8, 'model_order', 6, 'verbose', true)
%
% Author: ROV LQR System Identification
% Date: 2025-11-06

function results = validate_lqr_model_split_sample(datafile, varargin)
    
    %% Parse inputs
    p = inputParser;
    addRequired(p, 'datafile', @ischar);
    addParameter(p, 'train_fraction', 0.8, @(x) x > 0 && x < 1);  % 80/20 split
    addParameter(p, 'model_order', 6, @isnumeric);  % Number of states
    addParameter(p, 'plot_results', true, @islogical);
    addParameter(p, 'verbose', true, @islogical);
    addParameter(p, 'detrend_data', true, @islogical);
    addParameter(p, 'convert_angles', true, @islogical);  % deg to rad
    addParameter(p, 'output_dir', '', @ischar);  % Where to save results
    parse(p, datafile, varargin{:});
    
    train_fraction = p.Results.train_fraction;
    model_order = p.Results.model_order;
    plot_results = p.Results.plot_results;
    verbose = p.Results.verbose;
    detrend_data = p.Results.detrend_data;
    convert_angles = p.Results.convert_angles;
    output_dir = p.Results.output_dir;
    
    % Set output directory
    if isempty(output_dir)
        [filepath, name, ~] = fileparts(datafile);
        output_dir = fullfile(filepath, sprintf('%s_validation', name));
    end
    if ~exist(output_dir, 'dir')
        mkdir(output_dir);
    end
    
    %% Load experimental data
    fprintf('========================================\n');
    fprintf('LQR MODEL SPLIT-SAMPLE VALIDATION\n');
    fprintf('========================================\n\n');
    
    % Check for required MATLAB toolbox functions (System Identification Toolbox)
    if exist('iddata', 'file') ~= 2
        error(['System Identification Toolbox not found. ', ...
               'Please install/enable the toolbox or run on a MATLAB install with the toolbox. ', ...
               'The function iddata is required for this script.']);
    end

    fprintf('Loading data from: %s\n', datafile);
    data = load(datafile);
    
    % Extract variables
    time = data.time(:);
    states = data.states;  % Shape: (N, 6)
    inputs = data.inputs;  % Shape: (N, 4)
    Ts = 1 / data.sampling_rate;  % Sampling period
    
    N_total = length(time);
    fprintf('  Total samples: %d\n', N_total);
    fprintf('  Duration: %.2f seconds\n', time(end));
    fprintf('  Sampling rate: %.1f Hz (Ts = %.4f s)\n', data.sampling_rate, Ts);
    fprintf('  Experiment type: %s\n', data.experiment_type);
    fprintf('\n');
    
    %% Pre-process data
    fprintf('Pre-processing data...\n');
    
    % Convert angles from degrees to radians if requested
    if convert_angles && any(abs(states(:, 4:6)) > 2*pi, 'all')
        fprintf('  Converting roll, pitch, yaw to radians\n');
        states(:, 4:6) = deg2rad(states(:, 4:6));
    end
    
    % Store means for later reconstruction
    if detrend_data
        fprintf('  Removing DC offset from states and inputs\n');
        states_mean = mean(states, 1);
        inputs_mean = mean(inputs, 1);
        states_centered = states - states_mean;
        inputs_centered = inputs - inputs_mean;
    else
        states_mean = zeros(1, 6);
        inputs_mean = zeros(1, 4);
        states_centered = states;
        inputs_centered = inputs;
    end
    
    fprintf('  ✓ Pre-processing complete\n\n');
    
    %% Split data into training and validation sets
    fprintf('Splitting data into training and validation sets...\n');
    
    N_train = floor(N_total * train_fraction);
    N_val = N_total - N_train;
    
    % Training data (first 80%)
    time_train = time(1:N_train);
    states_train = states_centered(1:N_train, :);
    inputs_train = inputs_centered(1:N_train, :);
    
    % Validation data (last 20%)
    time_val = time(N_train+1:end);
    states_val = states_centered(N_train+1:end, :);
    inputs_val = inputs_centered(N_train+1:end, :);
    
    fprintf('  Training set: %d samples (%.1f%%, %.2f s)\n', ...
        N_train, train_fraction*100, time_train(end));
    fprintf('  Validation set: %d samples (%.1f%%, %.2f s)\n', ...
        N_val, (1-train_fraction)*100, time_val(end) - time_val(1));
    fprintf('\n');
    
    %% System identification on training data
    fprintf('========================================\n');
    fprintf('SYSTEM IDENTIFICATION (Training Data)\n');
    fprintf('========================================\n\n');
    
    % Create iddata object for training
    train_data = iddata(states_train, inputs_train, Ts);
    train_data.InputName = {'Act_0', 'Act_1', 'Act_2', 'Act_3'};
    train_data.OutputName = {'Surge', 'Sway', 'Heave', 'Roll', 'Pitch', 'Yaw'};
    train_data.TimeUnit = 'seconds';
    
    fprintf('Estimating continuous-time state-space model...\n');
    fprintf('  Model order: %d states\n', model_order);
    fprintf('  Method: Subspace identification (N4SID)\n');
    fprintf('  This may take a few minutes...\n\n');
    
    % Configure estimation options
    opt = ssestOptions;
    opt.Display = 'on';
    opt.Focus = 'simulation';  % Optimize for multi-step prediction
    opt.SearchMethod = 'auto';
    
    % Estimate continuous-time model
    tic;
    sys_c = ssest(train_data, model_order, 'Ts', 0, opt);
    elapsed_time = toc;
    
    fprintf('\n✓ Model identification complete (%.2f seconds)\n', elapsed_time);
    
    % Extract A, B, C, D matrices
    [A, B, C, D] = ssdata(sys_c);
    
    fprintf('\nIdentified State-Space Matrices:\n');
    fprintf('  A matrix: %dx%d\n', size(A, 1), size(A, 2));
    fprintf('  B matrix: %dx%d\n', size(B, 1), size(B, 2));
    fprintf('  C matrix: %dx%d\n', size(C, 1), size(C, 2));
    fprintf('  D matrix: %dx%d\n', size(D, 1), size(D, 2));
    fprintf('\n');
    
    % Compute training fit
    % Create clean uniformly-spaced time vector for lsim (avoids floating-point precision issues)
    N_train = length(time_train);
    time_train_sim = (0:N_train-1)' * Ts;  % Uniform spacing starting from 0
    
    y_train_sim = lsim(sys_c, inputs_train, time_train_sim);
    fit_train = goodnessOfFit(y_train_sim, states_train, 'NRMSE') * 100;
    
    fprintf('Training Set Performance:\n');
    for i = 1:6
        fprintf('  %s: %.2f%% NRMSE\n', train_data.OutputName{i}, fit_train(i));
    end
    fprintf('  Average: %.2f%% NRMSE\n', mean(fit_train));
    fprintf('\n');
    
    %% Check model stability
    eigenvalues = eig(A);
    
    fprintf('Model Eigenvalues (Stability Check):\n');
    for i = 1:length(eigenvalues)
        if abs(imag(eigenvalues(i))) < 1e-6
            fprintf('  λ%d = %.4f (real, τ = %.3f s)\n', ...
                i, real(eigenvalues(i)), -1/real(eigenvalues(i)));
        else
            freq_hz = abs(imag(eigenvalues(i))) / (2*pi);
            damping = -real(eigenvalues(i)) / abs(eigenvalues(i));
            fprintf('  λ%d = %.4f %+.4fi (f = %.3f Hz, ζ = %.3f)\n', ...
                i, real(eigenvalues(i)), imag(eigenvalues(i)), freq_hz, damping);
        end
    end
    
    if all(real(eigenvalues) < 0)
        fprintf('  ✓ Model is STABLE (all poles have negative real parts)\n');
        stable = true;
    else
        fprintf('  ⚠️  WARNING: Model is UNSTABLE!\n');
        stable = false;
    end
    fprintf('\n');
    
    %% Simulate model on validation data
    fprintf('========================================\n');
    fprintf('VALIDATION (Testing Data)\n');
    fprintf('========================================\n\n');
    
    fprintf('Simulating identified model on validation input...\n');
    
    % Create validation iddata object
    val_data = iddata(states_val, inputs_val, Ts);
    val_data.InputName = train_data.InputName;
    val_data.OutputName = train_data.OutputName;
    val_data.TimeUnit = 'seconds';
    
    % Simulate using identified model
    % We need to set initial conditions from the end of training
    x0_val = zeros(model_order, 1);  % Could estimate from data if needed
    
    % Create clean uniformly-spaced time vector for lsim (avoids floating-point precision issues)
    N_val = length(time_val);
    time_val_sim = (0:N_val-1)' * Ts;  % Uniform spacing starting from 0
    
    % Option 1: Free simulation (open-loop prediction)
    y_val_sim = lsim(sys_c, inputs_val, time_val_sim, x0_val);
    
    fprintf('  ✓ Simulation complete\n\n');
    
    %% Compute validation metrics
    fprintf('Computing validation metrics...\n\n');
    
    % Normalize root mean square error (NRMSE) for each output
    fit_val = goodnessOfFit(y_val_sim, states_val, 'NRMSE') * 100;
    
    % Additional metrics
    R2_val = zeros(6, 1);
    RMSE_val = zeros(6, 1);
    MAE_val = zeros(6, 1);
    corr_val = zeros(6, 1);
    
    for i = 1:6
        % R² (coefficient of determination)
        SS_res = sum((states_val(:, i) - y_val_sim(:, i)).^2);
        SS_tot = sum((states_val(:, i) - mean(states_val(:, i))).^2);
        R2_val(i) = 1 - SS_res / SS_tot;
        
        % RMSE (root mean square error)
        RMSE_val(i) = sqrt(mean((states_val(:, i) - y_val_sim(:, i)).^2));
        
        % MAE (mean absolute error)
        MAE_val(i) = mean(abs(states_val(:, i) - y_val_sim(:, i)));
        
        % Correlation
        corr_matrix = corrcoef(states_val(:, i), y_val_sim(:, i));
        corr_val(i) = corr_matrix(1, 2);
    end
    
    % Print results table
    fprintf('Validation Metrics:\n');
    fprintf('%-12s | %8s | %8s | %8s | %8s | %8s\n', ...
        'Output', 'NRMSE', 'R²', 'RMSE', 'MAE', 'Corr');
    fprintf('-------------------------------------------------------------------\n');
    
    output_names = {'Surge', 'Sway', 'Heave', 'Roll', 'Pitch', 'Yaw'};
    for i = 1:6
        fprintf('%-12s | %7.2f%% | %8.4f | %8.4f | %8.4f | %8.4f\n', ...
            output_names{i}, fit_val(i), R2_val(i), RMSE_val(i), MAE_val(i), corr_val(i));
    end
    fprintf('-------------------------------------------------------------------\n');
    fprintf('%-12s | %7.2f%% | %8.4f | %8.4f | %8.4f | %8.4f\n', ...
        'Average', mean(fit_val), mean(R2_val), mean(RMSE_val), mean(MAE_val), mean(corr_val));
    fprintf('\n');
    
    %% Overall validation assessment
    fprintf('Overall Validation Assessment:\n');
    
    avg_nrmse = mean(fit_val);
    avg_r2 = mean(R2_val);
    
    if avg_nrmse > 70 && avg_r2 > 0.7
        fprintf('  ✓✓✓ EXCELLENT model performance!\n');
        quality = 'excellent';
    elseif avg_nrmse > 50 && avg_r2 > 0.5
        fprintf('  ✓✓ GOOD model performance\n');
        quality = 'good';
    elseif avg_nrmse > 30 && avg_r2 > 0.3
        fprintf('  ✓ FAIR model performance (usable but could improve)\n');
        quality = 'fair';
    else
        fprintf('  ✗ POOR model performance (not recommended for control)\n');
        quality = 'poor';
    end
    fprintf('\n');
    
    %% Store results structure
    results = struct();
    results.A = A;
    results.B = B;
    results.C = C;
    results.D = D;
    results.sys_c = sys_c;
    results.eigenvalues = eigenvalues;
    results.stable = stable;
    
    results.train_fraction = train_fraction;
    results.N_train = N_train;
    results.N_val = N_val;
    
    results.fit_train = fit_train;
    results.fit_val = fit_val;
    results.R2_val = R2_val;
    results.RMSE_val = RMSE_val;
    results.MAE_val = MAE_val;
    results.corr_val = corr_val;
    results.quality = quality;
    
    results.states_mean = states_mean;
    results.inputs_mean = inputs_mean;
    
    results.time_train = time_train;
    results.states_train = states_train;
    results.inputs_train = inputs_train;
    results.y_train_sim = y_train_sim;
    
    results.time_val = time_val;
    results.states_val = states_val;
    results.inputs_val = inputs_val;
    results.y_val_sim = y_val_sim;
    
    %% Save results
    fprintf('Saving results...\n');
    
    % Save MAT file
    output_mat = fullfile(output_dir, 'validation_results.mat');
    save(output_mat, '-struct', 'results', '-v7.3');
    fprintf('  ✓ Saved to: %s\n', output_mat);
    
    % Save text summary
    output_txt = fullfile(output_dir, 'validation_summary.txt');
    fid = fopen(output_txt, 'w');
    fprintf(fid, 'LQR MODEL SPLIT-SAMPLE VALIDATION SUMMARY\n');
    fprintf(fid, '==========================================\n\n');
    fprintf(fid, 'Data file: %s\n', datafile);
    fprintf(fid, 'Date: %s\n\n', datestr(now));
    
    fprintf(fid, 'Training/Validation Split:\n');
    fprintf(fid, '  Training: %d samples (%.1f%%)\n', N_train, train_fraction*100);
    fprintf(fid, '  Validation: %d samples (%.1f%%)\n\n', N_val, (1-train_fraction)*100);
    
    fprintf(fid, 'Model Properties:\n');
    fprintf(fid, '  Order: %d states\n', model_order);
    fprintf(fid, '  Stable: %s\n\n', mat2str(stable));
    
    fprintf(fid, 'Training Performance (NRMSE):\n');
    for i = 1:6
        fprintf(fid, '  %s: %.2f%%\n', output_names{i}, fit_train(i));
    end
    fprintf(fid, '  Average: %.2f%%\n\n', mean(fit_train));
    
    fprintf(fid, 'Validation Performance:\n');
    fprintf(fid, '%-12s | %8s | %8s | %8s | %8s\n', ...
        'Output', 'NRMSE', 'R²', 'RMSE', 'MAE');
    fprintf(fid, '-------------------------------------------------------\n');
    for i = 1:6
        fprintf(fid, '%-12s | %7.2f%% | %8.4f | %8.4f | %8.4f\n', ...
            output_names{i}, fit_val(i), R2_val(i), RMSE_val(i), MAE_val(i));
    end
    fprintf(fid, '-------------------------------------------------------\n');
    fprintf(fid, '%-12s | %7.2f%% | %8.4f | %8.4f | %8.4f\n\n', ...
        'Average', mean(fit_val), mean(R2_val), mean(RMSE_val), mean(MAE_val));
    
    fprintf(fid, 'Quality: %s\n', upper(quality));
    fclose(fid);
    fprintf('  ✓ Saved to: %s\n\n', output_txt);
    
    %% Generate plots
    if plot_results
        fprintf('Generating validation plots...\n');
        
        % Figure 1: Training vs validation comparison for all states
        fig1 = figure('Name', 'Split-Sample Validation', 'Position', [50, 50, 1600, 900]);
        
        for i = 1:6
            subplot(3, 2, i);
            hold on;
            
            % Plot training region (lighter)
            plot(time_train, states_train(:, i), 'Color', [0.7 0.7 0.7], ...
                'LineWidth', 1, 'DisplayName', 'Training Data');
            plot(time_train, y_train_sim(:, i), 'b--', ...
                'LineWidth', 1.5, 'DisplayName', 'Model (Training)');
            
            % Plot validation region (darker, highlighted)
            plot(time_val, states_val(:, i), 'k', ...
                'LineWidth', 1.5, 'DisplayName', 'Validation Data');
            plot(time_val, y_val_sim(:, i), 'r--', ...
                'LineWidth', 2, 'DisplayName', 'Model (Validation)');
            
            % Add vertical line at split point
            xline(time_train(end), 'g--', 'LineWidth', 2, ...
                'DisplayName', 'Train/Val Split');
            
            grid on;
            xlabel('Time (s)');
            if i <= 3
                ylabel('Velocity (m/s)');
            else
                ylabel('Angle (rad)');
            end
            title(sprintf('%s (Val NRMSE: %.2f%%, R²: %.3f)', ...
                output_names{i}, fit_val(i), R2_val(i)));
            
            if i == 1
                legend('Location', 'best', 'FontSize', 8);
            end
        end
        
        sgtitle('Split-Sample Validation: Training (80%) vs Validation (20%)');
        
        % Save figure
        output_fig1 = fullfile(output_dir, 'validation_timeseries.png');
        saveas(fig1, output_fig1);
        fprintf('  ✓ Saved: %s\n', output_fig1);
        
        % Figure 2: Validation scatter plots (predicted vs actual)
        fig2 = figure('Name', 'Validation Scatter Plots', 'Position', [100, 100, 1600, 900]);
        
        for i = 1:6
            subplot(3, 2, i);
            scatter(states_val(:, i), y_val_sim(:, i), 10, 'filled', 'MarkerFaceAlpha', 0.5);
            hold on;
            
            % Perfect fit line
            min_val = min([states_val(:, i); y_val_sim(:, i)]);
            max_val = max([states_val(:, i); y_val_sim(:, i)]);
            plot([min_val max_val], [min_val max_val], 'r--', 'LineWidth', 2);
            
            grid on;
            xlabel('Measured');
            ylabel('Predicted');
            title(sprintf('%s (R² = %.4f, Corr = %.4f)', ...
                output_names{i}, R2_val(i), corr_val(i)));
            axis equal;
            xlim([min_val max_val]);
            ylim([min_val max_val]);
        end
        
        sgtitle('Validation Set: Predicted vs Measured');
        
        % Save figure
        output_fig2 = fullfile(output_dir, 'validation_scatter.png');
        saveas(fig2, output_fig2);
        fprintf('  ✓ Saved: %s\n', output_fig2);
        
        % Figure 3: Residual analysis (validation only)
        fig3 = figure('Name', 'Residual Analysis', 'Position', [150, 150, 1600, 900]);
        
        residuals = states_val - y_val_sim;
        time_val_relative = time_val - time_val(1);
        
        for i = 1:6
            subplot(3, 2, i);
            
            % Residual time series
            yyaxis left
            plot(time_val_relative, residuals(:, i), 'LineWidth', 1);
            ylabel('Residual');
            ylim([-max(abs(residuals(:,i)))*1.2, max(abs(residuals(:,i)))*1.2]);
            
            % Histogram on right axis
            yyaxis right
            histogram(residuals(:, i), 30, 'FaceAlpha', 0.3);
            ylabel('Count');
            
            grid on;
            xlabel('Time (s)');
            title(sprintf('%s (RMSE: %.4f, MAE: %.4f)', ...
                output_names{i}, RMSE_val(i), MAE_val(i)));
        end
        
        sgtitle('Validation Residuals: Measured - Predicted');
        
        % Save figure
        output_fig3 = fullfile(output_dir, 'validation_residuals.png');
        saveas(fig3, output_fig3);
        fprintf('  ✓ Saved: %s\n', output_fig3);
        
        % Figure 4: Model properties
        fig4 = figure('Name', 'Model Properties', 'Position', [200, 200, 1200, 800]);
        
        % Pole-zero map
        subplot(2, 2, 1);
        pzmap(sys_c);
        title('Pole-Zero Map');
        grid on;
        
        % Step response (all outputs from input 0)
        subplot(2, 2, 2);
        step(sys_c(:, 1), 20);  % 20 second step
        title('Step Response (Actuator 0)');
        grid on;
        
        % Bode plot
        subplot(2, 2, 3);
        bode(sys_c(1:3, 1));  % Velocities from actuator 0
        title('Bode: Act 0 → Velocities');
        grid on;
        
        % Eigenvalue table
        subplot(2, 2, 4);
        axis off;
        eig_text = sprintf('Model Eigenvalues:\n\n');
        for i = 1:length(eigenvalues)
            if abs(imag(eigenvalues(i))) < 1e-6
                eig_text = sprintf('%sλ%d = %.4f (τ=%.3fs)\n', ...
                    eig_text, i, real(eigenvalues(i)), -1/real(eigenvalues(i)));
            else
                freq_hz = abs(imag(eigenvalues(i))) / (2*pi);
                damping = -real(eigenvalues(i)) / abs(eigenvalues(i));
                eig_text = sprintf('%sλ%d = %.4f%+.4fi\n    (f=%.3fHz, ζ=%.3f)\n', ...
                    eig_text, i, real(eigenvalues(i)), imag(eigenvalues(i)), freq_hz, damping);
            end
        end
        text(0.1, 0.9, eig_text, 'FontSize', 10, 'FontName', 'Courier', ...
            'VerticalAlignment', 'top');
        title('System Dynamics', 'FontSize', 12, 'FontWeight', 'bold');
        
        sgtitle('Identified Model Properties');
        
        % Save figure
        output_fig4 = fullfile(output_dir, 'model_properties.png');
        saveas(fig4, output_fig4);
        fprintf('  ✓ Saved: %s\n', output_fig4);
        
        fprintf('\n');
    end
    
    %% Final summary
    fprintf('========================================\n');
    fprintf('VALIDATION COMPLETE\n');
    fprintf('========================================\n\n');
    
    fprintf('Results saved to: %s\n', output_dir);
    fprintf('  - validation_results.mat (all data)\n');
    fprintf('  - validation_summary.txt (text report)\n');
    fprintf('  - validation_*.png (plots)\n\n');
    
    fprintf('Model Quality: %s\n', upper(quality));
    fprintf('Average Validation NRMSE: %.2f%%\n', mean(fit_val));
    fprintf('Average Validation R²: %.4f\n', mean(R2_val));
    fprintf('\n');
    
    if strcmp(quality, 'excellent') || strcmp(quality, 'good')
        fprintf('✓ Model is suitable for LQR controller design!\n');
        fprintf('  Next steps:\n');
        fprintf('  1. Load validation_results.mat\n');
        fprintf('  2. Run design_lqr_controller.m with the identified A and B matrices\n');
        fprintf('  3. Test controller in simulation before deploying to vehicle\n');
    else
        fprintf('⚠️  Model quality is %s. Consider:\n', quality);
        fprintf('  - Collecting more/better excitation data\n');
        fprintf('  - Checking sensor calibration\n');
        fprintf('  - Trying different model orders\n');
        fprintf('  - Examining residuals for patterns\n');
    end
    
    fprintf('\n========================================\n');
    
end
