%% Batch LQR Model Validation
% This script processes multiple LQR system identification experiments
% and runs split-sample validation on each one. It then compares results
% to identify the best model for LQR controller design.
%
% Usage:
%   >> cd ~/ROSBAGS/lqr_sysid
%   >> batch_validate_lqr_experiments
%
% Or specify a custom directory:
%   >> batch_validate_lqr_experiments('~/ROSBAGS/lqr_sysid')
%
% Author: ROV LQR System Identification
% Date: 2025-11-06

function summary = batch_validate_lqr_experiments(data_dir)
    
    %% Setup
    if nargin < 1
        % Default to ~/ROSBAGS/lqr_sysid
        data_dir = fullfile(getenv('HOME'), 'ROSBAGS', 'lqr_sysid');
    end
    
    % Expand ~ if present
    if startsWith(data_dir, '~')
        data_dir = fullfile(getenv('HOME'), data_dir(3:end));
    end
    
    fprintf('========================================\n');
    fprintf('BATCH LQR MODEL VALIDATION\n');
    fprintf('========================================\n\n');
    
    fprintf('Processing directory: %s\n\n', data_dir);
    
    if ~exist(data_dir, 'dir')
        error('Directory not found: %s', data_dir);
    end
    
    %% Find all .mat files
    fprintf('Searching for LQR experiment files...\n');
    
    % Look for all subdirectories
    subdirs = dir(fullfile(data_dir, 'lqr_sysid_*'));
    subdirs = subdirs([subdirs.isdir]);
    
    mat_files = {};
    for i = 1:length(subdirs)
        subdir_path = fullfile(data_dir, subdirs(i).name);
        mats = dir(fullfile(subdir_path, 'sysid_lqr_*.mat'));
        for j = 1:length(mats)
            mat_files{end+1} = fullfile(subdir_path, mats(j).name);
        end
    end
    
    n_files = length(mat_files);
    fprintf('  Found %d experiment files\n\n', n_files);
    
    if n_files == 0
        error('No .mat files found! Make sure you have run the LQR data collection script.');
    end
    
    %% Process each experiment
    summary = cell(n_files, 1);
    
    for i = 1:n_files
        fprintf('========================================\n');
        fprintf('Processing %d of %d: %s\n', i, n_files, mat_files{i});
        fprintf('========================================\n\n');

        % Ensure filename variable exists for use in catch blocks
        [~, filename, ~] = fileparts(mat_files{i});
        
        try
            % Run validation
            results = validate_lqr_model_split_sample(mat_files{i}, ...
                'plot_results', true, 'verbose', false);

            % Store summary info
            summary{i} = struct();
            summary{i}.filename = filename;
            summary{i}.filepath = mat_files{i};
            summary{i}.quality = results.quality;
            summary{i}.avg_nrmse_train = mean(results.fit_train);
            summary{i}.avg_nrmse_val = mean(results.fit_val);
            summary{i}.avg_r2_val = mean(results.R2_val);
            summary{i}.stable = results.stable;
            summary{i}.eigenvalues = results.eigenvalues;
            summary{i}.A = results.A;
            summary{i}.B = results.B;
            summary{i}.C = results.C;
            summary{i}.D = results.D;

            fprintf('✓ Validation complete: Quality = %s, Val NRMSE = %.2f%%\n\n', ...
                results.quality, mean(results.fit_val));

        catch ME
            % Graceful error handling: record the error but continue
            fprintf('✗ ERROR processing file (%s): %s\n', filename, ME.message);
            fprintf('   Skipping...\n\n');

            summary{i} = struct();
            summary{i}.filename = filename;
            summary{i}.filepath = mat_files{i};
            summary{i}.quality = 'error';
            summary{i}.error_message = ME.message;
        end
    end
    
    %% Generate comparison report
    fprintf('========================================\n');
    fprintf('BATCH VALIDATION SUMMARY\n');
    fprintf('========================================\n\n');
    
    fprintf('%-40s | %-10s | %10s | %10s | %10s\n', ...
        'Experiment', 'Quality', 'Train NRMSE', 'Val NRMSE', 'Val R²');
    fprintf('----------------------------------------------------------------------------------------\n');
    
    best_idx = 0;
    best_nrmse = -inf;
    
    for i = 1:n_files
        if isfield(summary{i}, 'avg_nrmse_val')
            fprintf('%-40s | %-10s | %9.2f%% | %9.2f%% | %10.4f\n', ...
                summary{i}.filename(1:min(40,end)), ...
                summary{i}.quality, ...
                summary{i}.avg_nrmse_train, ...
                summary{i}.avg_nrmse_val, ...
                summary{i}.avg_r2_val);
            
            % Track best model
            if summary{i}.avg_nrmse_val > best_nrmse && summary{i}.stable
                best_nrmse = summary{i}.avg_nrmse_val;
                best_idx = i;
            end
        else
            fprintf('%-40s | %-10s | %9s | %9s | %10s\n', ...
                summary{i}.filename(1:min(40,end)), ...
                'ERROR', '-', '-', '-');
        end
    end
    
    fprintf('----------------------------------------------------------------------------------------\n\n');
    
    %% Recommend best model
    if best_idx > 0
        fprintf('RECOMMENDED MODEL FOR LQR DESIGN:\n');
        fprintf('  File: %s\n', summary{best_idx}.filename);
        fprintf('  Quality: %s\n', summary{best_idx}.quality);
        fprintf('  Validation NRMSE: %.2f%%\n', summary{best_idx}.avg_nrmse_val);
        fprintf('  Validation R²: %.4f\n', summary{best_idx}.avg_r2_val);
        fprintf('  Stable: %s\n\n', mat2str(summary{best_idx}.stable));
        
        % Save best model
        best_model_file = fullfile(data_dir, 'BEST_MODEL_rov_lqr_model.mat');
        A = summary{best_idx}.A;
        B = summary{best_idx}.B;
        C = summary{best_idx}.C;
        D = summary{best_idx}.D;
        sys_c = ss(A, B, C, D);
        eigenvalues = summary{best_idx}.eigenvalues;
        source_file = summary{best_idx}.filepath;
        
        save(best_model_file, 'A', 'B', 'C', 'D', 'sys_c', 'eigenvalues', 'source_file');
        fprintf('✓ Best model saved to: %s\n\n', best_model_file);
        
        fprintf('Next steps:\n');
        fprintf('  1. Load the best model:\n');
        fprintf('     >> load(''%s'');\n', best_model_file);
        fprintf('  2. Design LQR controller:\n');
        fprintf('     >> design_lqr_controller(''%s'', ''balanced'');\n', best_model_file);
        fprintf('  3. Review closed-loop performance plots\n');
        fprintf('  4. Export gains to Python/C++ for vehicle implementation\n\n');
    else
        fprintf('⚠️  No suitable models found!\n');
        fprintf('   All models were either unstable or had errors.\n');
        fprintf('   Consider collecting better excitation data.\n\n');
    end
    
    %% Save batch summary
    summary_file = fullfile(data_dir, 'batch_validation_summary.mat');
    save(summary_file, 'summary', 'best_idx');
    fprintf('✓ Batch summary saved to: %s\n', summary_file);
    
    %% Generate comparison plots
    fprintf('\nGenerating comparison plots...\n');
    
    % Extract valid results
    valid_idx = [];
    nrmse_train = [];
    nrmse_val = [];
    r2_val = [];
    labels = {};
    
    for i = 1:n_files
        if isfield(summary{i}, 'avg_nrmse_val')
            valid_idx(end+1) = i;
            nrmse_train(end+1) = summary{i}.avg_nrmse_train;
            nrmse_val(end+1) = summary{i}.avg_nrmse_val;
            r2_val(end+1) = summary{i}.avg_r2_val;
            
            % Shorten label
            label = summary{i}.filename;
            if length(label) > 25
                label = [label(1:22) '...'];
            end
            labels{end+1} = label;
        end
    end
    
    if ~isempty(valid_idx)
        % Figure 1: Bar chart comparison
        fig1 = figure('Name', 'Batch Validation Comparison', 'Position', [100, 100, 1400, 600]);
        
        subplot(1, 2, 1);
        bar([nrmse_train', nrmse_val']);
        set(gca, 'XTickLabel', labels, 'XTick', 1:length(labels));
        xtickangle(45);
        ylabel('NRMSE (%)');
        title('Training vs Validation NRMSE');
        legend({'Training', 'Validation'}, 'Location', 'best');
        grid on;
        
        if best_idx > 0
            hold on;
            % Highlight best model
            best_pos = find(valid_idx == best_idx);
            if ~isempty(best_pos)
                plot(best_pos, nrmse_val(best_pos), 'r*', 'MarkerSize', 20, 'LineWidth', 2);
            end
        end
        
        subplot(1, 2, 2);
        bar(r2_val);
        set(gca, 'XTickLabel', labels, 'XTick', 1:length(labels));
        xtickangle(45);
        ylabel('R² (Coefficient of Determination)');
        title('Validation R² (Higher is Better)');
        ylim([0, 1]);
        grid on;
        
        if best_idx > 0
            hold on;
            best_pos = find(valid_idx == best_idx);
            if ~isempty(best_pos)
                plot(best_pos, r2_val(best_pos), 'r*', 'MarkerSize', 20, 'LineWidth', 2);
            end
        end
        
        sgtitle('LQR Batch Validation: Model Performance Comparison');
        
        % Save figure
        fig_file = fullfile(data_dir, 'batch_comparison.png');
        saveas(fig1, fig_file);
        fprintf('  ✓ Saved: %s\n', fig_file);
        
        % Figure 2: Eigenvalue comparison (if best model exists)
        if best_idx > 0
            fig2 = figure('Name', 'Eigenvalue Comparison', 'Position', [150, 150, 1200, 800]);
            
            subplot(2, 2, 1);
            hold on;
            colors = lines(length(valid_idx));
            for i = 1:length(valid_idx)
                idx = valid_idx(i);
                eigs = summary{idx}.eigenvalues;
                
                if idx == best_idx
                    plot(real(eigs), imag(eigs), 'r*', 'MarkerSize', 15, ...
                        'LineWidth', 3, 'DisplayName', 'BEST');
                else
                    plot(real(eigs), imag(eigs), 'o', 'Color', colors(i,:), ...
                        'MarkerSize', 8, 'DisplayName', labels{i});
                end
            end
            xline(0, 'k--', 'LineWidth', 2);
            grid on;
            xlabel('Real Part');
            ylabel('Imaginary Part');
            title('Open-Loop Eigenvalues (All Models)');
            legend('Location', 'best', 'FontSize', 8);
            
            % Best model details
            subplot(2, 2, 2);
            eigs_best = summary{best_idx}.eigenvalues;
            plot(real(eigs_best), imag(eigs_best), 'r*', 'MarkerSize', 20, 'LineWidth', 3);
            hold on;
            xline(0, 'k--', 'LineWidth', 2);
            grid on;
            xlabel('Real Part');
            ylabel('Imaginary Part');
            title(sprintf('Best Model Eigenvalues\n%s', summary{best_idx}.filename));
            
            % Step response
            subplot(2, 2, 3);
            sys_best = ss(summary{best_idx}.A, summary{best_idx}.B, ...
                summary{best_idx}.C, summary{best_idx}.D);
            step(sys_best(:, 1), 15);
            title('Step Response (Best Model, Input 0)');
            grid on;
            
            % Bode plot
            subplot(2, 2, 4);
            bode(sys_best(1:3, 1));  % Velocities
            title('Bode (Best Model, Input 0 → Velocities)');
            grid on;
            
            sgtitle('Best Model Analysis');
            
            fig_file2 = fullfile(data_dir, 'best_model_analysis.png');
            saveas(fig2, fig_file2);
            fprintf('  ✓ Saved: %s\n', fig_file2);
        end
    end
    
    fprintf('\n========================================\n');
    fprintf('BATCH PROCESSING COMPLETE\n');
    fprintf('========================================\n\n');
    
end
