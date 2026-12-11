
%% ============================================================
%  PROGRAMMABLE DIGITAL CONTROLLER FOR A SYNCHRONOUS BUCK CONVERTER
% =============================================================

clc;
clear;
close all;

%% 1. CONVERTER SPECIFICATIONS

Vin_nominal = 12;
Vref = 5;

fs = 50e3;
Ts = 1/fs;

L = 1e-3;
C = 220e-6;

R_initial = 10;
R_final = 5;

Vd = 0.7;                 % Approximate body diode drop

Tsim = 70e-3;

N_per_cycle = 100;
dt = Ts/N_per_cycle;

N = round(Tsim/dt);

t = (0:N-1)'*dt;

%% 2. DIGITAL PI CONTROLLER PARAMETERS

Kp = 0.02;
Ki = 5;

D_min = 0.02;
D_max = 0.90;

integral = 0;

%% 3. DEAD-TIME PARAMETERS

dead_time = 400e-9;

dead_fraction = dead_time/Ts;

%% 4. INITIAL CONDITIONS

% Both converters start at nominal steady-state conditions.

Vout_OL = Vref;
iL_OL = Vref/R_initial;

Vout_CL = Vref;
iL_CL = Vref/R_initial;

% Dead-time compensated nominal duty cycle

D_open = (Vref + 2*dead_fraction*(Vin_nominal+Vd)) ...
         / Vin_nominal;

D_closed = D_open;

%% 5. PREALLOCATE ARRAYS

Vout_OL_log = zeros(N,1);
Vout_CL_log = zeros(N,1);

iL_OL_log = zeros(N,1);
iL_CL_log = zeros(N,1);

D_OL_log = zeros(N,1);
D_CL_log = zeros(N,1);

Vin_log = zeros(N,1);
R_log = zeros(N,1);

PWM_high = zeros(N,1);
PWM_low = zeros(N,1);

error_CL_log = zeros(N,1);

%% 6. MAIN SIMULATION LOOP

for k = 1:N

    current_time = t(k);

    %% A. INPUT VOLTAGE VARIATION

    if current_time < 0.020

        Vin = 12;

    elseif current_time < 0.045

        Vin = 10;

    else

        Vin = 14;

    end

    %% B. LOAD VARIATION

    if current_time < 0.030

        Rload = R_initial;

    else

        Rload = R_final;

    end

    %% C. OPEN-LOOP CONTROLLER

    % Fixed duty cycle compensated for nominal input voltage.
    % No output voltage feedback is used.

    D_open = (Vref + 2*dead_fraction*(Vin_nominal+Vd)) ...
             / Vin_nominal;

    D_open = min(max(D_open,D_min),D_max);

    %% D. CLOSED-LOOP DIGITAL PI CONTROLLER

    if mod(k-1,N_per_cycle) == 0

        error = Vref - Vout_CL;

        % Input-voltage and dead-time feedforward compensation

        D_ff = (Vref + 2*dead_fraction*(Vin+Vd))/Vin;

        % PI controller output

        D_unsat = D_ff + Kp*error + integral;

        % Duty-cycle saturation

        D_closed = min(max(D_unsat,D_min),D_max);

        % Conditional integration anti-windup

        if (D_unsat >= D_min && D_unsat <= D_max) || ...
           (D_unsat > D_max && error < 0) || ...
           (D_unsat < D_min && error > 0)

            integral = integral + Ki*error*Ts;

        end

        % Integral limits

        integral = min(max(integral,-0.20),0.20);

        % Updated duty cycle

        D_unsat = D_ff + Kp*error + integral;

        D_closed = min(max(D_unsat,D_min),D_max);

    end

    %% E. COMPLEMENTARY PWM GENERATION

    phase = mod(current_time,Ts)/Ts;

    % Open-loop PWM

    PWM_high_OL = phase >= dead_fraction && ...
                  phase < (D_open-dead_fraction);

    PWM_low_OL = phase >= (D_open+dead_fraction) && ...
                 phase < (1-dead_fraction);

    % Closed-loop PWM

    PWM_high_CL = phase >= dead_fraction && ...
                  phase < (D_closed-dead_fraction);

    PWM_low_CL = phase >= (D_closed+dead_fraction) && ...
                 phase < (1-dead_fraction);

    PWM_high(k) = PWM_high_CL;
    PWM_low(k) = PWM_low_CL;

    %% F. OPEN-LOOP SWITCHING MODEL

    if PWM_high_OL

        Vswitch_OL = Vin;

    elseif PWM_low_OL

        Vswitch_OL = 0;

    else

        if iL_OL >= 0

            Vswitch_OL = -Vd;

        else

            Vswitch_OL = Vin+Vd;

        end

    end

    %% G. CLOSED-LOOP SWITCHING MODEL

    if PWM_high_CL

        Vswitch_CL = Vin;

    elseif PWM_low_CL

        Vswitch_CL = 0;

    else

        if iL_CL >= 0

            Vswitch_CL = -Vd;

        else

            Vswitch_CL = Vin+Vd;

        end

    end

    %% H. INDUCTOR DYNAMICS

    diL_OL = (Vswitch_OL-Vout_OL)/L;

    diL_CL = (Vswitch_CL-Vout_CL)/L;

    %% I. CAPACITOR DYNAMICS

    dVout_OL = (iL_OL-Vout_OL/Rload)/C;

    dVout_CL = (iL_CL-Vout_CL/Rload)/C;

    %% J. UPDATE STATES

    iL_OL = iL_OL + diL_OL*dt;

    Vout_OL = Vout_OL + dVout_OL*dt;

    iL_CL = iL_CL + diL_CL*dt;

    Vout_CL = Vout_CL + dVout_CL*dt;

    %% K. STORE RESULTS

    Vout_OL_log(k) = Vout_OL;

    Vout_CL_log(k) = Vout_CL;

    iL_OL_log(k) = iL_OL;

    iL_CL_log(k) = iL_CL;

    D_OL_log(k) = D_open;

    D_CL_log(k) = D_closed;

    Vin_log(k) = Vin;

    R_log(k) = Rload;

    error_CL_log(k) = Vref-Vout_CL;

end

%% 7. OUTPUT VOLTAGE COMPARISON

figure('Name','Output Voltage Comparison');

plot(t*1000,Vout_OL_log,'r','LineWidth',1.3);
hold on;

plot(t*1000,Vout_CL_log,'b','LineWidth',1.3);

yline(Vref,'k--','Reference Voltage');

xlabel('Time (ms)');
ylabel('Output Voltage (V)');

title('Open-Loop vs Closed-Loop Output Voltage');

legend('Open Loop','Closed Loop','Reference');

grid on;

%% 8. DUTY CYCLE COMPARISON

figure('Name','Duty Cycle Comparison');

plot(t*1000,D_OL_log*100,'r','LineWidth',1.3);
hold on;

plot(t*1000,D_CL_log*100,'b','LineWidth',1.3);

xlabel('Time (ms)');
ylabel('Duty Cycle (%)');

title('Open-Loop vs Closed-Loop Duty Cycle');

legend('Open Loop','Closed Loop');

grid on;

%% 9. INDUCTOR CURRENT COMPARISON

figure('Name','Inductor Current Comparison');

plot(t*1000,iL_OL_log,'r','LineWidth',1.2);
hold on;

plot(t*1000,iL_CL_log,'b','LineWidth',1.2);

xlabel('Time (ms)');
ylabel('Inductor Current (A)');

title('Open-Loop vs Closed-Loop Inductor Current');

legend('Open Loop','Closed Loop');

grid on;

%% 10. INPUT VOLTAGE VARIATION

figure('Name','Input Voltage');

plot(t*1000,Vin_log,'LineWidth',1.3);

xlabel('Time (ms)');
ylabel('Input Voltage (V)');

title('Input Voltage Variation');

grid on;

%% 11. LOAD VARIATION

figure('Name','Load Variation');

stairs(t*1000,R_log,'LineWidth',1.3);

xlabel('Time (ms)');
ylabel('Load Resistance (Ohms)');

title('Load Resistance Variation');

grid on;

%% 12. CLOSED-LOOP VOLTAGE ERROR

figure('Name','Voltage Error');

plot(t*1000,error_CL_log,'LineWidth',1.3);

xlabel('Time (ms)');
ylabel('Voltage Error (V)');

title('Closed-Loop Voltage Error');

grid on;

%% 13. STEADY-STATE PERFORMANCE ANALYSIS

% Measurement windows selected after each disturbance
% to exclude switching and transient settling periods.

window_start = [0.010; 0.025; 0.037; 0.055];

window_end = [0.019; 0.029; 0.044; 0.069];

scenario = {
    '12 V input, 10 ohm load'
    '10 V input, 10 ohm load'
    '10 V input, 5 ohm load'
    '14 V input, 5 ohm load'
    };

Vavg_OL = zeros(4,1);
Vavg_CL = zeros(4,1);

Error_OL = zeros(4,1);
Error_CL = zeros(4,1);

PercentError_OL = zeros(4,1);
PercentError_CL = zeros(4,1);

Ripple_OL = zeros(4,1);
Ripple_CL = zeros(4,1);

Iavg_OL = zeros(4,1);
Iavg_CL = zeros(4,1);

for j = 1:4

    idx = t >= window_start(j) & ...
          t <= window_end(j);

    % Average output voltage

    Vavg_OL(j) = mean(Vout_OL_log(idx));

    Vavg_CL(j) = mean(Vout_CL_log(idx));

    % Absolute voltage error

    Error_OL(j) = abs(Vref-Vavg_OL(j));

    Error_CL(j) = abs(Vref-Vavg_CL(j));

    % Percentage voltage error

    PercentError_OL(j) = Error_OL(j)/Vref*100;

    PercentError_CL(j) = Error_CL(j)/Vref*100;

    % RMS voltage ripple around average

    Ripple_OL(j) = std(Vout_OL_log(idx));

    Ripple_CL(j) = std(Vout_CL_log(idx));

    % Average inductor current

    Iavg_OL(j) = mean(iL_OL_log(idx));

    Iavg_CL(j) = mean(iL_CL_log(idx));

end

%% 14. PERFORMANCE TABLE

Performance = table( ...
    scenario, ...
    Vavg_OL, ...
    Vavg_CL, ...
    PercentError_OL, ...
    PercentError_CL, ...
    Ripple_OL, ...
    Ripple_CL, ...
    Iavg_OL, ...
    Iavg_CL, ...
    'VariableNames', ...
    {'OperatingCondition', ...
    'OpenLoopVoltage', ...
    'ClosedLoopVoltage', ...
    'OpenLoopErrorPercent', ...
    'ClosedLoopErrorPercent', ...
    'OpenLoopRippleRMS', ...
    'ClosedLoopRippleRMS', ...
    'OpenLoopCurrent', ...
    'ClosedLoopCurrent'});

fprintf('\n');
fprintf('====================================================\n');
fprintf(' FINAL OPEN-LOOP VS CLOSED-LOOP PERFORMANCE\n');
fprintf('====================================================\n');

disp(Performance);

%% 15. OVERALL ERROR REDUCTION

Mean_Error_OL = mean(Error_OL);

Mean_Error_CL = mean(Error_CL);

fprintf('\nMean Open-Loop Error   : %.5f V\n',Mean_Error_OL);

fprintf('Mean Closed-Loop Error : %.5f V\n',Mean_Error_CL);

if Mean_Error_OL > 0

    Improvement = ...
        (Mean_Error_OL-Mean_Error_CL)/Mean_Error_OL*100;

    fprintf('Error Reduction        : %.2f %%\n',Improvement);

else

    fprintf('Error Reduction        : Not applicable\n');

end

%% 16. DISPLAY STEADY-STATE RESULTS

fprintf('\n');
fprintf('STEADY-STATE OPERATING POINTS\n');

for j = 1:4

    fprintf('\nCondition: %s\n',scenario{j});

    fprintf('Open-loop voltage  : %.4f V\n',Vavg_OL(j));

    fprintf('Closed-loop voltage: %.4f V\n',Vavg_CL(j));

    fprintf('Open-loop error    : %.3f %%\n',PercentError_OL(j));

    fprintf('Closed-loop error  : %.3f %%\n',PercentError_CL(j));

end

%% 17. SAVE SIMULATION DATA

results = table( ...
    t,Vin_log,R_log, ...
    Vout_OL_log,Vout_CL_log, ...
    iL_OL_log,iL_CL_log, ...
    D_OL_log,D_CL_log,error_CL_log, ...
    'VariableNames', ...
    {'Time','InputVoltage','LoadResistance', ...
    'OpenLoopVoltage','ClosedLoopVoltage', ...
    'OpenLoopCurrent','ClosedLoopCurrent', ...
    'OpenLoopDuty','ClosedLoopDuty','ClosedLoopError'});

writetable(results,'buck_final_results.csv');

writetable(Performance,'buck_final_performance.csv');

save('buck_final_results.mat', ...
    'results','Performance', ...
    'PWM_high','PWM_low', ...
    'Kp','Ki','Vin_nominal','Vref','fs','L','C');

fprintf('\n====================================================\n');
fprintf(' FINAL SIMULATION COMPLETED SUCCESSFULLY\n');
fprintf('====================================================\n');

fprintf('Generated files:\n');
fprintf('1. buck_final_results.csv\n');
fprintf('2. buck_final_performance.csv\n');
fprintf('3. buck_final_results.mat\n');
