% tune_pitch_pid.m
%
% MATLAB helper to compute PID gains for pitch control from identified
% model parameters (first-order or second-order) and simulate the closed-loop
% step response.
%
% Usage:
%  - Edit the "User Inputs" section below with the identified model
%    parameters (K, tau) for a first-order model or (K, wn, zeta) for a
%    second-order model.
%  - Choose a design method and desired closed-loop specs (damping, bandwidth)
%  - Run the script. It prints recommended gains and plots the closed-loop
%    step response.
%
% Notes:
%  - For first-order plants we use IMC-based tuning (Skogestad) to produce
%    Kp, Ki, Kd suggestions. You can change lambda to be more/less
%    aggressive.
%  - For second-order plants we select desired closed-loop natural
%    frequency and damping, form a target cubic polynomial by adding a
%    fast 3rd pole, and solve coefficient-matching for PID gains.
%
clear; close all; clc;

%% ------------------------ User inputs -------------------------------
% Model type: 'first' or 'second'
model_type = 'second'; % 'first' or 'second'

% ----- First-order model parameters (only used if model_type='first')
plant_K = 0.8;   % steady-state gain (deg per command)
plant_tau = 2.5; % time constant (s)

% ----- Second-order model parameters (only used if model_type='second')
% Plant: G(s) = plant_K * wn^2 / (s^2 + 2*zeta*wn*s + wn^2)
plant_K = 1.2;   % steady-state gain (deg per command)
plant_wn = 1.0;  % natural frequency (rad/s)
plant_zeta = 0.35; % damping ratio

% ----- General design choices
method = 'IMC'; % for first-order: 'IMC' or 'ZN' (Ziegler-Nichols not recommended if no delay)
% For IMC: choose lambda (desired closed-loop time constant)
lambda_factor = 0.33; % lambda = lambda_factor * plant_tau (smaller => more aggressive)

% For second-order design: choose desired closed-loop specs
zeta_cl = 0.7;        % desired closed-loop damping ratio
wn_cl_factor = 1.5;   % desired wn_cl = wn_cl_factor * plant_wn
fast_pole_ratio = 5;  % third pole chosen at p3 = fast_pole_ratio * wn_cl (faster than dominant pair)

% Simulation parameters
sim_time = 30;  % seconds for step response simulation

%% -------------------- Compute PID gains -----------------------------
% Check for models_summary.csv in current directory to auto-load identified steps
models_csv_default = fullfile(pwd, 'models_summary.csv');
models_csv = models_csv_default;
if ~exist(models_csv, 'file')
    % try parent directory (common when running from analysis folder)
    models_csv_parent = fullfile(pwd, '..', 'models_summary.csv');
    if exist(models_csv_parent, 'file')
        models_csv = models_csv_parent;
    end
end

if exist(models_csv, 'file')
    fprintf('\nFound models CSV: %s\n', models_csv);
    T = readtable(models_csv);
    nsteps = height(T);
    suggested = table();
    suggested.step_num = T.step_num;
    suggested.model_type = T.model_type;
    suggested.Kp = nan(nsteps,1);
    suggested.Ki = nan(nsteps,1);
    suggested.Kd = nan(nsteps,1);
    suggested.rise_time = nan(nsteps,1);
    suggested.settling_time = nan(nsteps,1);
    suggested.overshoot = nan(nsteps,1);
    suggested.note = strings(nsteps,1);

    for i = 1:nsteps
        row = T(i,:);
        mtype = lower(string(row.model_type));
        fprintf('\nProcessing Step %d: model_type=%s\n', row.step_num, mtype);

        try
            if contains(mtype, 'first') || contains(mtype, 'first_order') || contains(mtype, 'first-order')
                % Extract plant params
                plant_K_row = double(row.K);
                plant_tau_row = double(row.tau);
                if isnan(plant_K_row) || isnan(plant_tau_row)
                    warning('Missing K or tau for step %d; skipping', row.step_num);
                    suggested.note(i) = 'missing_params_first';
                    continue
                end

                % IMC tuning (same as single-model case)
                tau = plant_tau_row;
                Kp_plant = plant_K_row;
                lambda = lambda_factor * tau;
                Kc = tau / (Kp_plant * lambda);
                Ti = tau;
                Td = 0.5 * tau;
                Kp_gain = Kc;
                Ki_gain = Kc / Ti;
                Kd_gain = Kc * Td;

                suggested.Kp(i) = Kp_gain;
                suggested.Ki(i) = Ki_gain;
                suggested.Kd(i) = Kd_gain;
                suggested.note(i) = sprintf('IMC lambda=%.3g', lambda);

                % Build and plot closed-loop
                s = tf('s');
                G = (Kp_plant) / (tau * s + 1);
                C = Kp_gain + Ki_gain / s + Kd_gain * s;
                L = C * G;
                Tcl = feedback(L, 1);

                figure('Name', sprintf('Step_%d First-order PID', row.step_num));
                step(Tcl, sim_time);
                grid on;
                title(sprintf('Step %d - Closed-loop (first-order)', row.step_num));

                % Compute closed-loop metrics
                try
                    S = stepinfo(Tcl);
                    suggested.rise_time(i) = S.RiseTime;
                    suggested.settling_time(i) = S.SettlingTime;
                    suggested.overshoot(i) = S.Overshoot;
                catch ME
                    warning('Could not compute stepinfo for step %d: %s', row.step_num, ME.message);
                end

            elseif contains(mtype, 'second') || contains(mtype, 'second_order') || contains(mtype, 'second-order')
                plant_K_row = double(row.K);
                plant_wn_row = double(row.wn);
                plant_zeta_row = double(row.zeta);
                if isnan(plant_K_row) || isnan(plant_wn_row) || isnan(plant_zeta_row)
                    warning('Missing K, wn or zeta for step %d; skipping', row.step_num);
                    suggested.note(i) = 'missing_params_second';
                    continue
                end

                K = plant_K_row;
                wn = plant_wn_row;
                zeta = plant_zeta_row;

                % Desired closed-loop specs
                wn_cl = wn_cl_factor * wn;
                zeta_des = zeta_cl;
                p3 = fast_pole_ratio * wn_cl;

                a2 = 2*zeta_des*wn_cl + p3;
                a1 = wn_cl^2 + 2*zeta_des*wn_cl*p3;
                a0 = wn_cl^2 * p3;

                denom_scale = K * wn^2;
                Kd_gain = (a2 - 2*zeta*wn) / denom_scale;
                Kp_gain = (a1 - wn^2) / denom_scale;
                Ki_gain = a0 / denom_scale;

                suggested.Kp(i) = Kp_gain;
                suggested.Ki(i) = Ki_gain;
                suggested.Kd(i) = Kd_gain;
                suggested.note(i) = sprintf('wn_cl=%.3g,zeta_cl=%.3g', wn_cl, zeta_des);

                % Build and plot closed-loop
                s = tf('s');
                G = K * wn^2 / (s^2 + 2*zeta*wn*s + wn^2);
                C = Kp_gain + Ki_gain / s + Kd_gain * s;
                L = C * G;
                Tcl = feedback(L, 1);

                figure('Name', sprintf('Step_%d Second-order PID', row.step_num));
                step(Tcl, sim_time);
                grid on;
                title(sprintf('Step %d - Closed-loop (second-order)', row.step_num));

                % Compute closed-loop metrics
                try
                    S = stepinfo(Tcl);
                    suggested.rise_time(i) = S.RiseTime;
                    suggested.settling_time(i) = S.SettlingTime;
                    suggested.overshoot(i) = S.Overshoot;
                catch ME
                    warning('Could not compute stepinfo for step %d: %s', row.step_num, ME.message);
                end

            else
                warning('Unknown model type "%s" at step %d; skipping', mtype, row.step_num);
                suggested.note(i) = 'unknown_model';
            end

            % Print brief summary for this step
            fprintf('  Step %d -> Kp=%.6g, Ki=%.6g, Kd=%.6g, Tr=%.3g s, Ts=%.3g s, OS=%.2g%%\n', row.step_num, suggested.Kp(i), suggested.Ki(i), suggested.Kd(i), suggested.rise_time(i), suggested.settling_time(i), suggested.overshoot(i));

        catch ME
            warning('Failed processing step %d: %s', row.step_num, ME.message);
            suggested.note(i) = 'error';
        end
    end

    % Save suggested gains
    out_mat = fullfile(pwd, 'pid_suggested.mat');
    save(out_mat, 'suggested');
    out_csv = fullfile(pwd, 'pid_suggested.csv');
    writetable(suggested, out_csv);
    fprintf('\nSaved suggested PID gains to %s and %s\n', out_mat, out_csv);

    % Print table
    disp(suggested);

    return; % done with CSV-driven batch processing
else
    % No CSV found; proceed with single-model interactive/manual behavior
    fprintf('\nNo models_summary.csv found in current or parent directory.\nProceeding with manual single-model tuning using user inputs.\n');
end

if strcmpi(model_type, 'first')
    % IMC tuning for first-order plant (no explicit delay)
    tau = plant_tau;
    Kp = plant_K;
    lambda = lambda_factor * tau; % tuning parameter

    if strcmpi(method, 'IMC')
        % IMC PI/PID rules for first-order (Skogestad simplification)
        % Use PID form: Kc, Ti, Td where parallel PID gains are:
        % Kp_gain = Kc, Ki = Kc/Ti, Kd = Kc*Td
        Kc = tau / (Kp * lambda);
        Ti = tau;
        Td = 0.5 * tau; % small derivative term
        Kp_gain = Kc;
        Ki_gain = Kc / Ti;
        Kd_gain = Kc * Td;
        tuning_notes = sprintf('IMC tuning (lambda = %.3g s)', lambda);
    else
        % Fallback simple PI
        Kc = 0.5 * tau / Kp;
        Ti = tau;
        Td = 0;
        Kp_gain = Kc;
        Ki_gain = Kc / Ti;
        Kd_gain = 0;
        tuning_notes = 'Fallback simple PI tuning';
    end

    fprintf('\nFirst-order plant: K = %.3g, tau = %.3g s\n', Kp, tau);
    fprintf('Tuning method: %s\n', tuning_notes);
    fprintf('Suggested gains: Kp = %.4f, Ki = %.4f (1/s), Kd = %.4f\n', Kp_gain, Ki_gain, Kd_gain);

    % Build transfer functions and simulate
    s = tf('s');
    G = (Kp) / (tau * s + 1);
    C = Kp_gain + Ki_gain / s + Kd_gain * s;
    L = C * G;
    T = feedback(L, 1);

    % Plot step response
    figure('Name','First-order PID design');
    step(T, sim_time);
    grid on;
    title('Closed-loop step response with suggested PID (first-order plant)');
    xlabel('Time (s)'); ylabel('Pitch (deg)');

    % Show bandwidth and margins
    [Gm,Pm,Wcg,Wcp] = margin(L);
    fprintf('\nLoop margins: Gain margin = %.2f dB at %.3g rad/s, Phase margin = %.2f deg at %.3g rad/s\n',
        20*log10(Gm), Wcg, Pm, Wcp);

elseif strcmpi(model_type, 'second')
    % Second-order plant design via coefficient matching
    K = plant_K;
    wn = plant_wn;
    zeta = plant_zeta;

    % Desired closed-loop specs
    wn_cl = wn_cl_factor * wn;
    zeta_des = zeta_cl;
    p3 = fast_pole_ratio * wn_cl; % fast 3rd pole

    % Target characteristic polynomial (s^2 + 2*zeta_des*wn_cl*s + wn_cl^2) * (s + p3)
    % Expand to get coefficients: s^3 + a2*s^2 + a1*s + a0
    a2 = 2*zeta_des*wn_cl + p3;
    a1 = wn_cl^2 + 2*zeta_des*wn_cl*p3;
    a0 = wn_cl^2 * p3;

    % From closed-loop algebra with PID in series with plant:
    % CL denom: s*(s^2 + 2*zeta*wn*s + wn^2) + K*wn^2*(Kd*s^2 + Kp*s + Ki) = 0
    % Group coefficients:
    % s^3: 1
    % s^2: 2*zeta*wn + K*wn^2 * Kd
    % s^1: wn^2 + K*wn^2 * Kp
    % s^0: K*wn^2 * Ki
    % Solve for Kd, Kp, Ki by matching to target a2,a1,a0

    denom_scale = K * wn^2;
    Kd = (a2 - 2*zeta*wn) / denom_scale;
    Kp = (a1 - wn^2) / denom_scale;
    Ki = a0 / denom_scale;

    fprintf('\nSecond-order plant: K = %.3g, wn = %.3g rad/s, zeta = %.3g\n', K, wn, zeta);
    fprintf('Design target: wn_cl = %.3g rad/s (factor %.3g), zeta_cl = %.3g, extra pole p3 = %.3g rad/s\n', wn_cl, wn_cl_factor, zeta_des, p3);
    fprintf('\nSuggested PID gains (series form C(s) = Kd*s + Kp + Ki/s):\n');
    fprintf('  Kd = %.6f, Kp = %.6f, Ki = %.6f\n', Kd, Kp, Ki);

    % Convert series PID to parallel form for MATLAB controller C(s) = Kp_par + Ki_par/s + Kd_par*s
    % For series: C_series = Kd*s + Kp + Ki/s (same as parallel representation), so values map directly.
    Kp_par = Kp;
    Ki_par = Ki;
    Kd_par = Kd;

    % Build transfer functions and simulate closed-loop
    s = tf('s');
    G = K * wn^2 / (s^2 + 2*zeta*wn*s + wn^2);
    C = Kp_par + Ki_par / s + Kd_par * s;
    L = C * G;
    T = feedback(L, 1);

    figure('Name','Second-order PID design');
    step(T, sim_time);
    grid on;
    title('Closed-loop step response with suggested PID (second-order plant)');
    xlabel('Time (s)'); ylabel('Pitch (deg)');

    % Print closed-loop characteristics
    S = stepinfo(T);
    fprintf('\nClosed-loop step info (approx):\n');
    disp(S);

    % Show loop margins
    try
        [Gm,Pm,Wcg,Wcp] = margin(L);
        fprintf('\nLoop margins: Gain margin = %.2f dB at %.3g rad/s, Phase margin = %.2f deg at %.3g rad/s\n',
            20*log10(Gm), Wcg, Pm, Wcp);
    catch
        fprintf('\nCould not compute margins (frequency response may be unstable)\n');
    end

else
    error('Unknown model_type. Set model_type to ''first'' or ''second''');
end

%% -------------------- End of script --------------------------------

% Save suggested gains to a MAT file for later use
outfile = fullfile(pwd, 'pid_suggested.mat');
if exist('Kp_gain','var') || exist('Kp_par','var')
    save(outfile, '-v7.3');
    fprintf('\nSaved suggested gains and workspace variables to %s\n', outfile);
end
