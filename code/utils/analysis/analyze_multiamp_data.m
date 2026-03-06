function [models, metrics] = analyze_multiamp_data(data_dir, amplitudes)
% ANALYZE_MULTIAMP_DATA - Analyze multiple system ID experiments at different amplitudes
%
% This function loads data from multiple PRBS experiments run at different
% amplitudes and identifies a state-space model for each. It then compares
% the models to assess nonlinearity and provides recommendations.
%
% Usage:
%   [models, metrics] = analyze_multiamp_data(data_dir, amplitudes)
%
% Inputs:
%   data_dir   - Directory containing .mat files (default: '../controllers/sysid_data')
%   amplitudes - Array of amplitudes used (default: [20, 40, 60, 80])
%
% Outputs:
%   models  - Cell array of identified state-space models
%   metrics - Structure with quality metrics
%
% Example:
%   cd /path/to/projection-tuv/code/utils/analysis
%   [models, metrics] = analyze_multiamp_data();
%
% For towed vehicles - handles 5 controllable states:
%   x = [sway_vel, heave_vel, roll, pitch, yaw]'
%   u = [roll_cmd, pitch_cmd, yaw_cmd]'

%% Default arguments
if nargin < 1 || isempty(data_dir)
    data_dir = '../controllers/sysid_data';
end

if nargin < 2 || isempty(amplitudes)
    amplitudes = [20, 40, 60, 80];
end

fprintf('============================================\n');
fprintf('Multi-Amplitude Nonlinear System Analysis\n');
fprintf('============================================\n\n');

%% Load data files
n_amps = length(amplitudes);
data_files = cell(n_amps, 1);
datasets = cell(n_amps, 1);

for i = 1:n_amps
    % Find most recent file for this amplitude
    pattern = sprintf('multiamp_prbs_amp%d_*.mat', amplitudes(i));
    files = dir(fullfile(data_dir, pattern));
    
    if isempty(files)
        error('No data file found for amplitude %d in %s', amplitudes(i), data_dir);
    end
    
    % Use most recent file
    [~, idx] = max([files.datenum]);
    data_files{i} = fullfile(data_dir, files(idx).name);
    
    fprintf('Loading: %s\n', files(idx).name);
    datasets{i} = load(data_files{i});
end

fprintf('\n');

%% Check data quality
fprintf('Data Quality Assessment:\n');
fprintf('------------------------\n');

for i = 1:n_amps
    data = datasets{i};
    surge_vel = data.states(:, 6);  % Last column is surge (towing speed)
    
    mean_speed = mean(surge_vel);
    std_speed = std(surge_vel);
    cv_speed = std_speed / mean_speed;
    
    fprintf('Amplitude %2d: Speed = %.3f ± %.3f m/s (CV = %.1f%%)', ...
            amplitudes(i), mean_speed, std_speed, cv_speed*100);
    
    if cv_speed < 0.05
        fprintf(' ✓ Excellent\n');
    elseif cv_speed < 0.10
        fprintf(' ✓ Good\n');
    elseif cv_speed < 0.15
        fprintf(' ⚠ Marginal\n');
    else
        fprintf(' ❌ Poor\n');
        warning('Amplitude %d has poor towing speed consistency!', amplitudes(i));
    end
end

fprintf('\n');

%% System identification for each amplitude
fprintf('System Identification:\n');
fprintf('----------------------\n');

models = cell(n_amps, 1);
fits = zeros(n_amps, 1);

for i = 1:n_amps
    fprintf('Amplitude %2d: ', amplitudes(i));
    
    data = datasets{i};
    
    % Extract controllable states (5) and inputs (3)
    x = data.states(:, 1:5);  % [sway, heave, roll, pitch, yaw]
    u = data.inputs(:, 1:3);  % [roll_cmd, pitch_cmd, yaw_cmd]
    dt = 1 / data.sampling_rate;
    
    % Create iddata object
    exp_data = iddata(x, u, dt);
    exp_data.InputName = {'roll_cmd', 'pitch_cmd', 'yaw_cmd'};
    exp_data.OutputName = {'sway_vel', 'heave_vel', 'roll', 'pitch', 'yaw'};
    
    % Detrend (remove DC offsets)
    exp_data = detrend(exp_data);
    
    % Identify 5-state continuous-time model
    opt = ssestOptions;
    opt.EnforceStability = true;
    opt.Display = 'off';
    
    sys_c = ssest(exp_data, 5, 'Form', 'free', 'Ts', 0, opt);
    models{i} = sys_c;
    
    % Calculate fit
    [~, fit_val] = compare(exp_data, sys_c);
    fits(i) = fit_val(1);  % First output fit
    
    fprintf('Fit = %.1f%%', fits(i));
    
    if fits(i) > 70
        fprintf(' ✓ Excellent\n');
    elseif fits(i) > 60
        fprintf(' ✓ Good\n');
    elseif fits(i) > 50
        fprintf(' ⚠ Acceptable\n');
    else
        fprintf(' ❌ Poor\n');
    end
end

fprintf('\n');

%% Compare models (assess nonlinearity)
fprintf('Nonlinearity Assessment:\n');
fprintf('------------------------\n');

% Extract A and B matrices
A_matrices = zeros(5, 5, n_amps);
B_matrices = zeros(5, 3, n_amps);
eigenvalues = cell(n_amps, 1);

for i = 1:n_amps
    [A_matrices(:,:,i), B_matrices(:,:,i), ~, ~] = ssdata(models{i});
    eigenvalues{i} = eig(A_matrices(:,:,i));
end

% Compare eigenvalues (system dynamics)
fprintf('Eigenvalue variation across amplitudes:\n');
for j = 1:5
    eig_vals = zeros(n_amps, 1);
    for i = 1:n_amps
        eig_vals(i) = real(eigenvalues{i}(j));
    end
    
    eig_range = max(eig_vals) - min(eig_vals);
    eig_mean = mean(eig_vals);
    rel_variation = abs(eig_range / eig_mean) * 100;
    
    fprintf('  Mode %d: Mean = %.3f, Variation = %.1f%%', j, eig_mean, rel_variation);
    
    if rel_variation < 10
        fprintf(' ✓ Linear\n');
    elseif rel_variation < 30
        fprintf(' ⚠ Weakly nonlinear\n');
    else
        fprintf(' ❌ Strongly nonlinear\n');
    end
end

fprintf('\n');

% Compare control effectiveness (B matrix Frobenius norm)
B_norms = zeros(n_amps, 1);
for i = 1:n_amps
    B_norms(i) = norm(B_matrices(:,:,i), 'fro');
end

fprintf('Control effectiveness (B matrix norm):\n');
for i = 1:n_amps
    fprintf('  Amplitude %2d: ||B|| = %.3f\n', amplitudes(i), B_norms(i));
end

B_variation = (max(B_norms) - min(B_norms)) / mean(B_norms) * 100;
fprintf('  Relative variation: %.1f%%', B_variation);

if B_variation < 10
    fprintf(' ✓ Linear control\n');
elseif B_variation < 30
    fprintf(' ⚠ Weakly nonlinear\n');
else
    fprintf(' ❌ Strongly nonlinear\n');
end

fprintf('\n');

%% Recommendations
fprintf('Recommendations:\n');
fprintf('----------------\n');

% Find best amplitude (highest fit, preferably middle amplitude)
[max_fit, best_idx] = max(fits);
best_amp = amplitudes(best_idx);

fprintf('Best model: Amplitude %d (fit = %.1f%%)\n', best_amp, max_fit);

if B_variation < 10
    fprintf('✓ System is nearly linear - single model sufficient\n');
    fprintf('  Use amplitude-%d model for LQR design\n', best_amp);
else
    fprintf('⚠ System is nonlinear - consider:\n');
    fprintf('  1. Use amplitude-%d for nominal LQR (middle of range)\n', best_amp);
    fprintf('  2. Create averaged model from all amplitudes\n');
    fprintf('  3. Implement gain scheduling based on control amplitude\n');
    fprintf('  4. Use adaptive/robust control instead of fixed LQR\n');
end

fprintf('\n');

%% Create averaged model (robust approach)
fprintf('Creating averaged model...\n');

A_avg = mean(A_matrices, 3);
B_avg = mean(B_matrices, 3);

% Verify averaged model is stable
eig_avg = eig(A_avg);
if all(real(eig_avg) < 0)
    fprintf('✓ Averaged model is stable\n');
    
    % Save averaged model
    save('tuv_lqr_model_averaged.mat', 'A_avg', 'B_avg', ...
         'amplitudes', 'fits', 'A_matrices', 'B_matrices');
    fprintf('✓ Saved: tuv_lqr_model_averaged.mat\n');
else
    fprintf('⚠ Averaged model is unstable - use single best model\n');
end

fprintf('\n');

%% Save best model
[A_best, B_best, C_best, D_best] = ssdata(models{best_idx});
mean_tow_speed = mean(datasets{best_idx}.states(:, 6));

save('tuv_lqr_model_best.mat', 'A_best', 'B_best', 'C_best', 'D_best', ...
     'mean_tow_speed', 'best_amp');
fprintf('✓ Saved best model: tuv_lqr_model_best.mat\n');

%% Plotting
fprintf('\nGenerating comparison plots...\n');

% Plot 1: Model fits
figure('Name', 'Multi-Amplitude Analysis');
subplot(2,2,1);
bar(amplitudes, fits);
hold on;
plot([amplitudes(1), amplitudes(end)], [60, 60], 'r--', 'LineWidth', 1.5);
xlabel('Amplitude');
ylabel('Model Fit (%)');
title('Identification Quality vs. Amplitude');
grid on;
legend('Fit', 'Acceptable threshold', 'Location', 'best');

% Plot 2: Eigenvalue trajectories
subplot(2,2,2);
colors = lines(5);
for j = 1:5
    eig_vals = zeros(n_amps, 1);
    for i = 1:n_amps
        eig_vals(i) = real(eigenvalues{i}(j));
    end
    plot(amplitudes, eig_vals, 'o-', 'Color', colors(j,:), ...
         'LineWidth', 1.5, 'MarkerFaceColor', colors(j,:));
    hold on;
end
xlabel('Amplitude');
ylabel('Real(eigenvalue)');
title('System Dynamics vs. Amplitude');
grid on;
legend('Mode 1', 'Mode 2', 'Mode 3', 'Mode 4', 'Mode 5', 'Location', 'best');

% Plot 3: B matrix norm
subplot(2,2,3);
plot(amplitudes, B_norms, 'o-', 'LineWidth', 2, 'MarkerSize', 8, 'MarkerFaceColor', 'b');
xlabel('Amplitude');
ylabel('||B|| (Frobenius norm)');
title('Control Effectiveness vs. Amplitude');
grid on;

% Plot 4: Towing speed consistency
subplot(2,2,4);
cv_speeds = zeros(n_amps, 1);
for i = 1:n_amps
    surge_vel = datasets{i}.states(:, 6);
    cv_speeds(i) = std(surge_vel) / mean(surge_vel) * 100;
end
bar(amplitudes, cv_speeds);
hold on;
plot([amplitudes(1), amplitudes(end)], [10, 10], 'r--', 'LineWidth', 1.5);
xlabel('Amplitude');
ylabel('Towing Speed CV (%)');
title('Data Quality vs. Amplitude');
grid on;
legend('CV', 'Acceptable threshold', 'Location', 'best');

% Save figure
saveas(gcf, 'multiamp_analysis.png');
fprintf('✓ Saved: multiamp_analysis.png\n');

%% Store metrics
metrics.amplitudes = amplitudes;
metrics.fits = fits;
metrics.best_amplitude = best_amp;
metrics.best_fit = max_fit;
metrics.B_variation = B_variation;
metrics.eigenvalues = eigenvalues;
metrics.towing_speed_cv = cv_speeds;
metrics.A_matrices = A_matrices;
metrics.B_matrices = B_matrices;
metrics.A_avg = A_avg;
metrics.B_avg = B_avg;

fprintf('\n');
fprintf('============================================\n');
fprintf('Analysis Complete!\n');
fprintf('============================================\n');
fprintf('\nNext steps:\n');
fprintf('  1. Review plots (multiamp_analysis.png)\n');
fprintf('  2. Design LQR controller:\n');
fprintf('     >> load tuv_lqr_model_best.mat\n');
fprintf('     >> Q = diag([1, 1, 10, 10, 10]);\n');
fprintf('     >> R = diag([1, 1, 1]);\n');
fprintf('     >> K = lqr(A_best, B_best, Q, R);\n');
fprintf('  3. Validate in simulation before hardware test\n');
fprintf('\n');

end
