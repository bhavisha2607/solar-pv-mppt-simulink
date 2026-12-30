%% ========================================================================
%  FINAL AUTO-BUILD SCRIPT: Solar PV MPPT System (Perturb & Observe)
%  Model Type: Ideal Averaged Boost Converter (Rin = R_load*(1-D)^2)
%              with Separate 1 kHz PWM Visualization Stage
%
%  Key Features:
%    1. Aligned MPPT sampling (1 kHz) via Zero-Order Hold + Unit Delay
%    2. Log_D records the ACTUAL applied duty cycle (post-delay)
%    3. Proper PWM resolution: Ts_sim = 1e-5 s, T_pwm = 1e-3 s (100 samples/cycle)
%    4. Complete I-V and P-V voltage-sweep curves with MPPT trajectory overlay
%    5. Model-based MPPT tracking efficiency & steady-state error calculation
%    6. Side-by-side comparison (With MPPT vs. Fixed Duty Cycle D = 0.35)
%
%  Note: Reported efficiency measures tracking accuracy against the model's
%        theoretical P_max and excludes switching/inductor/diode losses.
% =========================================================================
clear; clc; close all;

modelName = 'solar_mppt_po';

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if exist([modelName '.slx'], 'file')
    delete([modelName '.slx']);
end

new_system(modelName);
open_system(modelName);

% Timing configuration (100 samples per PWM cycle, fast in MATLAB Online)
Ts_sim  = 1e-5;   % Solver fixed step (100 kHz)
Ts_mppt = 1e-3;   % MPPT controller update rate (1 kHz)
T_pwm   = 1e-3;   % PWM carrier period (1 kHz -> 100 steps/cycle)
T_stop  = 1.5;    % Simulation duration (s)

set_param(modelName, 'StopTime', num2str(T_stop));
set_param(modelName, 'SolverType', 'Fixed-step');
set_param(modelName, 'Solver', 'ode4');
set_param(modelName, 'FixedStep', num2str(Ts_sim));

%% 1. Environmental Profile Inputs (Irradiance G & Temperature T)
% 0.0 - 0.5 s : G = 1000 W/m^2, T = 25 C
% 0.5 - 1.0 s : G =  600 W/m^2, T = 25 C
% 1.0 - 1.5 s : G =  800 W/m^2, T = 45 C
add_block('simulink/Sources/From Workspace', [modelName '/Irradiance_G'], ...
    'Position', [40 120 140 150], 'VariableName', 'G_profile');
add_block('simulink/Sources/From Workspace', [modelName '/Temp_T'], ...
    'Position', [40 180 140 210], 'VariableName', 'T_profile');

t_prof = [0; 0.4999; 0.5; 0.9999; 1.0; 1.5];
G_vals = [1000; 1000; 600; 600; 800; 800];
T_vals = [25; 25; 25; 25; 45; 45];
G_profile = [t_prof, G_vals];
T_profile = [t_prof, T_vals];

%% 2. Branch A: Solar PV + Averaged Boost Converter + P&O MPPT
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/PV_Boost_MPPT'], ...
    'Position', [280 110 440 220]);
cfgA = find(slroot, '-isa', 'Stateflow.EMChart', 'Path', [modelName '/PV_Boost_MPPT']);
cfgA.Script = [ ...
    'function [Vpv, Ipv, Ppv, Vout] = fcn(G, T, D)', newline, ...
    '% Single-diode-inspired PV model (1Soltech 1STH-215-P STC params) + averaged boost converter', newline, ...
    'Isc_ref = 7.84; Voc_ref = 36.3; Ns = 60; Ki = 0.0032;', newline, ...
    'q = 1.602e-19; k = 1.38e-23; A = 1.3; T_ref = 298.15; G_ref = 1000;', newline, ...
    'R_load = 20;', newline, ...
    'Tk = T + 273.15;', newline, ...
    'Vt = (Ns * k * Tk) / q;', newline, ...
    'Iph = (Isc_ref + Ki * (Tk - T_ref)) * (G / G_ref);', newline, ...
    'Irs = Isc_ref / (exp(Voc_ref / (A * Vt)) - 1);', newline, ...
    'I0  = Irs * (Tk / T_ref)^3 * exp((q * 1.12 / (A * k)) * (1/T_ref - 1/Tk));', newline, ...
    'D_c = min(max(D, 0.05), 0.90);', newline, ...
    'Rin = R_load * (1 - D_c)^2;', newline, ...
    'V = 25.0;', newline, ...
    'for iter = 1:15', newline, ...
    '    ex = exp(min(V / (A * Vt), 60));', newline, ...
    '    f  = V - Rin * (Iph - I0 * (ex - 1));', newline, ...
    '    df = 1 + Rin * I0 * (ex / (A * Vt));', newline, ...
    '    V  = V - f / df;', newline, ...
    '    if V < 0, V = 0; end', newline, ...
    '    if V > Voc_ref*1.1, V = Voc_ref*1.1; end', newline, ...
    'end', newline, ...
    'Vpv  = V;', newline, ...
    'Ipv  = max(0, Iph - I0 * (exp(min(Vpv / (A * Vt), 60)) - 1));', newline, ...
    'Ppv  = Vpv * Ipv;', newline, ...
    'Vout = Vpv / (1 - D_c);', newline, ...
    'end' ];

% Zero-Order Hold blocks to synchronize MPPT inputs strictly at 1 kHz
add_block('simulink/Discrete/Zero-Order Hold', [modelName '/ZOH_V'], ...
    'Position', [200 280 235 305], 'SampleTime', num2str(Ts_mppt));
add_block('simulink/Discrete/Zero-Order Hold', [modelName '/ZOH_I'], ...
    'Position', [200 320 235 345], 'SampleTime', num2str(Ts_mppt));

% P&O MPPT Algorithm Block (updates strictly at Ts_mppt = 1e-3 s)
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/PandO_MPPT'], ...
    'Position', [280 275 440 350]);
cfgMPPT = find(slroot, '-isa', 'Stateflow.EMChart', 'Path', [modelName '/PandO_MPPT']);
cfgMPPT.Script = [ ...
    'function D = fcn(V, I)', newline, ...
    'persistent V_prev P_prev D_prev', newline, ...
    'if isempty(V_prev)', newline, ...
    '    V_prev = 0; P_prev = 0; D_prev = 0.5;', newline, ...
    'end', newline, ...
    'D_min = 0.1; D_max = 0.85; deltaD = 0.002;', newline, ...
    'P = V * I;', newline, ...
    'dV = V - V_prev; dP = P - P_prev;', newline, ...
    'if dP ~= 0', newline, ...
    '    if dP > 0', newline, ...
    '        if dV > 0, D = D_prev - deltaD; else, D = D_prev + deltaD; end', newline, ...
    '    else', newline, ...
    '        if dV > 0, D = D_prev + deltaD; else, D = D_prev - deltaD; end', newline, ...
    '    end', newline, ...
    'else', newline, ...
    '    D = D_prev;', newline, ...
    'end', newline, ...
    'D = min(max(D, D_min), D_max);', newline, ...
    'V_prev = V; P_prev = P; D_prev = D;', newline, ...
    'end' ];

% Unit Delay at exact same sample time Ts_mppt to break algebraic loop
add_block('simulink/Discrete/Unit Delay', [modelName '/Delay_D'], ...
    'Position', [490 295 525 335], 'InitialCondition', '0.5', 'SampleTime', num2str(Ts_mppt));

% Properly resolved 1 kHz PWM Generator (100 samples per cycle at Ts_sim = 1e-5 s)
add_block('simulink/Sources/Repeating Sequence', [modelName '/Carrier_1kHz'], ...
    'Position', [490 365 525 395], 'rep_seq_t', ['[0 ' num2str(T_pwm) ']'], 'rep_seq_y', '[0 1]');
add_block('simulink/Logic and Bit Operations/Relational Operator', [modelName '/PWM_Comparator'], ...
    'Position', [575 330 610 365], 'Operator', '>=');

%% 3. Branch B: Comparison (Without MPPT - Fixed Duty Cycle D = 0.35)
add_block('simulink/Sources/Constant', [modelName '/Fixed_D'], ...
    'Position', [160 470 210 500], 'Value', '0.35');
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/PV_Boost_NoMPPT'], ...
    'Position', [280 420 440 520]);
cfgB = find(slroot, '-isa', 'Stateflow.EMChart', 'Path', [modelName '/PV_Boost_NoMPPT']);
cfgB.Script = cfgA.Script;

%% 4. Data Logging (To Workspace)
add_block('simulink/Sources/Clock',      [modelName '/Clock'],    'Position', [470 30 500 55]);
add_block('simulink/Sinks/To Workspace', [modelName '/Log_tout'], 'Position', [540 30 610 55],   'VariableName', 'tout_log', 'SaveFormat', 'Array');
add_block('simulink/Sinks/To Workspace', [modelName '/Log_G'],    'Position', [540 60 610 85],   'VariableName', 'G_log',    'SaveFormat', 'Array');
add_block('simulink/Sinks/To Workspace', [modelName '/Log_T'],    'Position', [540 90 610 115],  'VariableName', 'T_log',    'SaveFormat', 'Array');
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Vpv'],  'Position', [540 120 610 145], 'VariableName', 'Vpv_log',  'SaveFormat', 'Array');
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Ipv'],  'Position', [540 150 610 175], 'VariableName', 'Ipv_log',  'SaveFormat', 'Array');
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Ppv'],  'Position', [540 180 610 205], 'VariableName', 'Ppv_log',  'SaveFormat', 'Array');
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Vout'], 'Position', [540 210 610 235], 'VariableName', 'Vout_log', 'SaveFormat', 'Array');
add_block('simulink/Sinks/To Workspace', [modelName '/Log_D'],    'Position', [650 280 720 305], 'VariableName', 'D_log',    'SaveFormat', 'Array');
add_block('simulink/Sinks/To Workspace', [modelName '/Log_PWM'],  'Position', [650 335 720 360], 'VariableName', 'PWM_log',  'SaveFormat', 'Array');
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Pno'],  'Position', [540 460 610 485], 'VariableName', 'Pno_log',  'SaveFormat', 'Array');

%% 5. Wire All Blocks Together
add_line(modelName, 'Clock/1',        'Log_tout/1');
add_line(modelName, 'Irradiance_G/1', 'Log_G/1', 'autorouting', 'on');
add_line(modelName, 'Temp_T/1',       'Log_T/1', 'autorouting', 'on');

% Branch A (With MPPT)
add_line(modelName, 'Irradiance_G/1', 'PV_Boost_MPPT/1', 'autorouting', 'on');
add_line(modelName, 'Temp_T/1',       'PV_Boost_MPPT/2', 'autorouting', 'on');
add_line(modelName, 'Delay_D/1',      'PV_Boost_MPPT/3', 'autorouting', 'on');

add_line(modelName, 'PV_Boost_MPPT/1', 'Log_Vpv/1',  'autorouting', 'on');
add_line(modelName, 'PV_Boost_MPPT/2', 'Log_Ipv/1',  'autorouting', 'on');
add_line(modelName, 'PV_Boost_MPPT/3', 'Log_Ppv/1',  'autorouting', 'on');
add_line(modelName, 'PV_Boost_MPPT/4', 'Log_Vout/1', 'autorouting', 'on');

add_line(modelName, 'PV_Boost_MPPT/1', 'ZOH_V/1',      'autorouting', 'on');
add_line(modelName, 'PV_Boost_MPPT/2', 'ZOH_I/1',      'autorouting', 'on');
add_line(modelName, 'ZOH_V/1',         'PandO_MPPT/1', 'autorouting', 'on');
add_line(modelName, 'ZOH_I/1',         'PandO_MPPT/2', 'autorouting', 'on');
add_line(modelName, 'PandO_MPPT/1',    'Delay_D/1',    'autorouting', 'on');

% Log ACTUAL APPLIED duty cycle (post-delay) & drive PWM comparator
add_line(modelName, 'Delay_D/1',        'Log_D/1',          'autorouting', 'on');
add_line(modelName, 'Delay_D/1',        'PWM_Comparator/1', 'autorouting', 'on');
add_line(modelName, 'Carrier_1kHz/1',   'PWM_Comparator/2', 'autorouting', 'on');
add_line(modelName, 'PWM_Comparator/1', 'Log_PWM/1',        'autorouting', 'on');

% Branch B (Without MPPT)
add_line(modelName, 'Irradiance_G/1',    'PV_Boost_NoMPPT/1', 'autorouting', 'on');
add_line(modelName, 'Temp_T/1',          'PV_Boost_NoMPPT/2', 'autorouting', 'on');
add_line(modelName, 'Fixed_D/1',         'PV_Boost_NoMPPT/3', 'autorouting', 'on');
add_line(modelName, 'PV_Boost_NoMPPT/3', 'Log_Pno/1',         'autorouting', 'on');

save_system(modelName);
fprintf('Model %s.slx built and saved successfully!\n', modelName);

%% 6. Run Simulation
simOut = sim(modelName);

t   = simOut.tout_log;
Vpv = simOut.Vpv_log;
Ipv = simOut.Ipv_log;
Ppv = simOut.Ppv_log;
D   = simOut.D_log;
PWM = simOut.PWM_log;
Pno = simOut.Pno_log;

%% 7. Compute Model-Based Theoretical P_max, Tracking Efficiency & Error
Pmax_theory = zeros(size(t));
scenarios = [1000, 25; 600, 25; 800, 45];
V_sweep = linspace(0, 38, 600);
I_curves = zeros(3, length(V_sweep));
P_curves = zeros(3, length(V_sweep));
Pmax_vals = zeros(3,1);
Vmp_vals  = zeros(3,1);

for s = 1:3
    [I_curves(s,:), P_curves(s,:), Pmax_vals(s), Vmp_vals(s)] = ...
        pv_sweep(scenarios(s,1), scenarios(s,2), V_sweep);
end

Pmax_theory(t < 0.5)            = Pmax_vals(1);
Pmax_theory(t >= 0.5 & t < 1.0) = Pmax_vals(2);
Pmax_theory(t >= 1.0)           = Pmax_vals(3);

eff_overall = (mean(Ppv) / mean(Pmax_theory)) * 100;
eff_no_mppt = (mean(Pno) / mean(Pmax_theory)) * 100;

idx_ss = (t >= 0.35 & t < 0.5) | (t >= 0.85 & t < 1.0) | (t >= 1.35 & t <= 1.5);
ss_err_W   = mean(abs(Pmax_theory(idx_ss) - Ppv(idx_ss)));
ss_err_pct = (ss_err_W / mean(Pmax_theory(idx_ss))) * 100;

fprintf('\n================ MPPT PERFORMANCE SUMMARY ================\n');
fprintf('Model Theoretical Avg P_max    : %.2f W\n', mean(Pmax_theory));
fprintf('Extracted Avg WITH MPPT        : %.2f W  (Model-Based Eff: %.2f%%)\n', mean(Ppv), eff_overall);
fprintf('Extracted Avg WITHOUT MPPT     : %.2f W  (Model-Based Eff: %.2f%%)\n', mean(Pno), eff_no_mppt);
fprintf('Improvement Over Fixed D       : +%.2f%%\n', ((mean(Ppv)-mean(Pno))/mean(Pno))*100);
fprintf('Steady-State Tracking Error    : %.2f W (%.2f%%)\n', ss_err_W, ss_err_pct);
fprintf('Note: Ideal averaged model; excludes switching/inductor/diode losses.\n');
fprintf('----------------------------------------------------------\n');
labels_stage = {'Stage 1 (1000 W/m^2, 25 C)', 'Stage 2 (600 W/m^2, 25 C)', 'Stage 3 (800 W/m^2, 45 C)'};
ranges = [0.35 0.5; 0.85 1.0; 1.35 1.5];
for s = 1:3
    m = t >= ranges(s,1) & t <= ranges(s,2);
    fprintf('%s -> Theory: %.2f W | MPPT: %.2f W (%.2f%%) | Fixed D: %.2f W\n', ...
        labels_stage{s}, Pmax_vals(s), mean(Ppv(m)), (mean(Ppv(m))/Pmax_vals(s))*100, mean(Pno(m)));
end
fprintf('==========================================================\n\n');

%% 8. Generate All 5 Verified Figures
% Figure 1: PV Voltage and Current Waveforms
figure('Name', '1. PV Voltage and Current', 'Color', 'w');
subplot(2,1,1);
plot(t, Vpv, 'b', 'LineWidth', 1.4); grid on;
ylabel('Voltage V_{pv} (V)'); title('PV Panel Voltage vs. Time');
subplot(2,1,2);
plot(t, Ipv, 'r', 'LineWidth', 1.4); grid on;
xlabel('Time (s)'); ylabel('Current I_{pv} (A)'); title('PV Panel Current vs. Time');

% Figure 2: Complete I-V and P-V Characteristic Curves + MPPT Trajectory
figure('Name', '2. Complete I-V and P-V Curves', 'Color', 'w');
colors = {'b', 'r', 'g'};
leg_txt = {'1000 W/m^2, 25^\circC', '600 W/m^2, 25^\circC', '800 W/m^2, 45^\circC'};

subplot(2,1,1);
for s = 1:3
    plot(V_sweep, I_curves(s,:), colors{s}, 'LineWidth', 1.6, 'DisplayName', leg_txt{s}); hold on;
end
grid on; ylabel('Current I_{pv} (A)'); title('Complete I-V Characteristics');
legend('Location', 'southwest');

subplot(2,1,2);
for s = 1:3
    plot(V_sweep, P_curves(s,:), colors{s}, 'LineWidth', 1.6, ...
        'DisplayName', sprintf('%s (MPP=%.1f W)', leg_txt{s}, Pmax_vals(s))); hold on;
    plot(Vmp_vals(s), Pmax_vals(s), 'ko', 'MarkerFaceColor', colors{s}, 'HandleVisibility', 'off');
end
plot(Vpv, Ppv, 'k.', 'MarkerSize', 4, 'DisplayName', 'Simulated MPPT Points');
grid on; xlabel('PV Voltage V_{pv} (V)'); ylabel('Power P_{pv} (W)');
title('Complete P-V Curves with MPPT Operating Trajectory');
legend('Location', 'northwest');

% Figure 3: Actual Applied Duty Cycle Response + Zoomed PWM Pulse Train
figure('Name', '3. Duty Cycle and PWM Response', 'Color', 'w');
subplot(2,1,1);
plot(t, D, 'm', 'LineWidth', 1.6); grid on;
ylabel('Applied Duty Cycle (D)');
title('P&O MPPT Actual Applied Duty Cycle (Post-Delay, 1 kHz Update)');
ylim([0 1]);
subplot(2,1,2);
idx_z = t >= 0.40 & t <= 0.405; % 5 ms zoom = 5 full 1 kHz PWM cycles
plot(t(idx_z)*1000, PWM(idx_z), 'k', 'LineWidth', 1.5); grid on;
xlabel('Time (ms)'); ylabel('PWM Gate Signal');
title('Zoomed 1 kHz PWM Waveform (0.400 s – 0.405 s, 100 samples/cycle)');
ylim([-0.1 1.1]);

% Figure 4: MPPT Tracking Response vs. Model Theoretical P_max
figure('Name', '4. MPPT Tracking Response', 'Color', 'w');
plot(t, Pmax_theory, 'k--', 'LineWidth', 1.5, 'DisplayName', 'Model Theoretical P_{max}'); hold on;
plot(t, Ppv, 'b', 'LineWidth', 1.6, ...
    'DisplayName', sprintf('Extracted P_{pv} (Model-Based Eff = %.2f%%)', eff_overall));
grid on; xlabel('Time (s)'); ylabel('Power (W)');
title('MPPT Tracking Response vs. Model Theoretical Maximum Power');
legend('Location', 'best');

% Figure 5: Power Extraction Comparison (With vs. Without MPPT)
figure('Name', '5. With vs Without MPPT', 'Color', 'w');
plot(t, Ppv, 'b', 'LineWidth', 1.8, 'DisplayName', sprintf('With P&O MPPT (Avg %.1f W)', mean(Ppv))); hold on;
plot(t, Pno, 'r--', 'LineWidth', 1.6, 'DisplayName', sprintf('Without MPPT, Fixed D=0.35 (Avg %.1f W)', mean(Pno)));
grid on; xlabel('Time (s)'); ylabel('Output Power (W)');
title('Power Extraction Comparison Under Identical G & T Conditions');
legend('Location', 'best');

%% Local Helper Function for Full PV Sweep
function [I, P, Pmax, Vmp] = pv_sweep(G, T, V)
    Isc_ref = 7.84; Voc_ref = 36.3; Ns = 60; Ki = 0.0032;
    q = 1.602e-19; k = 1.38e-23; A = 1.3; T_ref = 298.15; G_ref = 1000;
    Tk = T + 273.15;
    Vt = (Ns * k * Tk) / q;
    Iph = (Isc_ref + Ki * (Tk - T_ref)) * (G / G_ref);
    Irs = Isc_ref / (exp(Voc_ref / (A * Vt)) - 1);
    I0  = Irs * (Tk / T_ref)^3 * exp((q * 1.12 / (A * k)) * (1/T_ref - 1/Tk));
    I = max(0, Iph - I0 * (exp(min(V / (A * Vt), 60)) - 1));
    P = V .* I;
    [Pmax, idx] = max(P);
    Vmp = V(idx);
end