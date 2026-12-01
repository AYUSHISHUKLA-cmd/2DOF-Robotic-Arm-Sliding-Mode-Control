%% 2-DOF Planar Robotic Manipulator: Trajectory Tracking (PID vs. Sliding Mode Control)
% Author: Ayushi Shukla
% Description: Compares PID and Boundary-Layer Sliding Mode Control (SMC) for 
%              joint trajectory tracking under unknown payload & external disturbances.

clear; clc; close all;

%% 1. Physical Parameters of 2-Link Planar Robot (Nominal vs. Actual with Uncertainty)
m1_nom = 1.5; m2_nom = 1.0;     % Nominal link masses (kg)
l1 = 0.5;     l2 = 0.4;         % Link lengths (m)
lc1 = 0.25;   lc2 = 0.2;        % Center of mass distances (m)
I1_nom = (1/3)*m1_nom*l1^2;     % Nominal moments of inertia (kg*m^2)
I2_nom = (1/3)*m2_nom*l2^2;
g = 9.81;                       % Gravity (m/s^2)

% Actual system parameters (+25% payload/mass uncertainty)
m1 = 1.25 * m1_nom;
m2 = 1.25 * m2_nom;
I1 = (1/3)*m1*l1^2;
I2 = (1/3)*m2*l2^2;

%% 2. Simulation Time & Desired Smooth Trajectory (Quintic / Sinusoidal)
dt = 0.001;                     % Time step (1 ms)
T = 10;                         % Total duration (s)
t = 0:dt:T;
N = length(t);

% Smooth desired joint trajectories (rad)
q1_d   = 0.5 * (1 - cos(0.6*t));
dq1_d  = 0.3 * sin(0.6*t);
ddq1_d = 0.18 * cos(0.6*t);

q2_d   = 0.4 * sin(0.8*t);
dq2_d  = 0.32 * cos(0.8*t);
ddq2_d = -0.256 * sin(0.8*t);

%% 3. Controller Gains (Tuned for Smooth, Chatter-Free Torque)
% PID Gains
Kp = diag([45, 30]);
Ki = diag([15, 10]);
Kd = diag([12, 8]);

% Sliding Mode Control (SMC) Gains
Lambda = diag([8, 8]);          % Sliding surface slope (s = de + Lambda*e)
K_smc  = diag([6, 4]);          % Switching gain (bounded to prevent chattering)
phi    = 0.25;                  % Boundary layer thickness for smooth tanh transition


%% 4. Simulation Loop (Compare PID vs. SMC)
modes = {'PID', 'SMC'};
results = struct();

for m_idx = 1:2
    mode = modes{m_idx};
    
    % Initial states: [q1; q2; dq1; dq2]
    q  = [0.1; -0.1];           % Non-zero initial tracking error
    dq = [0; 0];
    int_e = [0; 0];
    
    q_hist   = zeros(2, N);
    err_hist = zeros(2, N);
    tau_hist = zeros(2, N);
    
    for k = 1:N
        tk = t(k);
        qd   = [q1_d(k); q2_d(k)];
        dqd  = [dq1_d(k); dq2_d(k)];
        ddqd = [ddq1_d(k); ddq2_d(k)];
        
        % Tracking error (e = qd - q)
        e  = qd - q;
        de = dqd - dq;
        int_e = int_e + e * dt;
        
        % External disturbance torque injected at t >= 4s
        if tk >= 4.0
            tau_dist = [2.5 * sin(2*tk); 1.5 * cos(3*tk)];
        else
            tau_dist = [0; 0];
        end
        
        % Nominal Dynamics Matrices (for model-based SMC)
        [M_hat, C_hat, G_hat] = robot_dynamics(q, dq, m1_nom, m2_nom, l1, l2, lc1, lc2, I1_nom, I2_nom, g);
        
        if strcmp(mode, 'PID')
            tau = Kp*e + Ki*int_e + Kd*de;
        else
            % Sliding surface: s = de + Lambda * e
            s = de + Lambda * e;
            ddqr = ddqd + Lambda * de;
            dqr  = dqd  + Lambda * e;
            
            % Equivalent control + robust switching control (tanh boundary layer)
            tau_eq  = M_hat * ddqr + C_hat * dqr + G_hat;
            tau_rob = K_smc * tanh(s / phi);
            tau = tau_eq + tau_rob;
        end
        
        % Saturate actuator torque to realistic motor limits (+/- 50 Nm)
        tau = max(min(tau, 50), -50);
        
        % Actual Robot Dynamics Integration (Euler)
        [M, C, G] = robot_dynamics(q, dq, m1, m2, l1, l2, lc1, lc2, I1, I2, g);
        ddq = M \ (tau + tau_dist - C*dq - G);
        
        dq = dq + ddq * dt;
        q  = q + dq * dt;
        
        % Store data
        q_hist(:, k)   = q;
        err_hist(:, k) = rad2deg(e);
        tau_hist(:, k) = tau;
    end
    
    results.(mode).q   = q_hist;
    results.(mode).err = err_hist;
    results.(mode).tau = tau_hist;
    results.(mode).rmse = sqrt(mean(err_hist.^2, 2));
end

%% 5. Print Quantitative Performance Metrics
fprintf('=== Trajectory Tracking RMSE (Degrees) ===\n');
fprintf('PID Controller -> Joint 1: %.3f deg | Joint 2: %.3f deg\n', results.PID.rmse(1), results.PID.rmse(2));
fprintf('SMC Controller -> Joint 1: %.3f deg | Joint 2: %.3f deg\n', results.SMC.rmse(1), results.SMC.rmse(2));

%% 6. Plot Comparison Figures (Crisp White Background for GitHub)
fig = figure('Color', 'w', 'Position', [100, 100, 1000, 650]);

subplot(2,2,1);
plot(t, rad2deg(q1_d), 'k--', 'LineWidth', 1.8); hold on;
plot(t, rad2deg(results.PID.q(1,:)), 'r-', 'LineWidth', 1.3);
plot(t, rad2deg(results.SMC.q(1,:)), 'b-', 'LineWidth', 1.5);
xline(4.0, 'g--', 'Disturbance On', 'LineWidth', 1.3);
title('Joint 1 Position Tracking', 'Color', 'k'); ylabel('Angle (deg)', 'Color', 'k');
legend('Desired', 'PID', 'Sliding Mode (SMC)', 'Location', 'best'); grid on;
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');

subplot(2,2,2);
plot(t, rad2deg(q2_d), 'k--', 'LineWidth', 1.8); hold on;
plot(t, rad2deg(results.PID.q(2,:)), 'r-', 'LineWidth', 1.3);
plot(t, rad2deg(results.SMC.q(2,:)), 'b-', 'LineWidth', 1.5);
xline(4.0, 'g--', 'Disturbance On', 'LineWidth', 1.3);
title('Joint 2 Position Tracking', 'Color', 'k'); ylabel('Angle (deg)', 'Color', 'k');
legend('Desired', 'PID', 'Sliding Mode (SMC)', 'Location', 'best'); grid on;
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');

subplot(2,2,3);
plot(t, results.PID.err(1,:), 'r-', 'LineWidth', 1.3); hold on;
plot(t, results.SMC.err(1,:), 'b-', 'LineWidth', 1.5);
xline(4.0, 'g--', 'LineWidth', 1.3);
title('Joint 1 Tracking Error', 'Color', 'k'); xlabel('Time (s)', 'Color', 'k'); ylabel('Error (deg)', 'Color', 'k');
legend('PID Error', 'SMC Error', 'Location', 'best'); grid on;
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');

subplot(2,2,4);
plot(t, results.SMC.tau(1,:), 'b-', 'LineWidth', 1.5); hold on;
plot(t, results.SMC.tau(2,:), 'm-', 'LineWidth', 1.5);
xline(4.0, 'g--', 'LineWidth', 1.3);
title('SMC Control Torques (Chatter-Free via tanh Boundary Layer)', 'Color', 'k');
xlabel('Time (s)', 'Color', 'k'); ylabel('Torque (Nm)', 'Color', 'k');
legend('Joint 1 Torque', 'Joint 2 Torque', 'Location', 'best'); grid on;
set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');

exportgraphics(fig, 'tracking_comparison.png', 'Resolution', 300);


%% Local Function: 2-Link Planar Manipulator Lagrangian Dynamics
function [M, C, G] = robot_dynamics(q, dq, m1, m2, l1, l2, lc1, lc2, I1, I2, g)
    q1 = q(1); q2 = q(2);
    dq1 = dq(1); dq2 = dq(2);
    
    % Inertia Matrix M(q)
    M11 = I1 + I2 + m1*lc1^2 + m2*(l1^2 + lc2^2 + 2*l1*lc2*cos(q2));
    M12 = I2 + m2*(lc2^2 + l1*lc2*cos(q2));
    M21 = M12;
    M22 = I2 + m2*lc2^2;
    M = [M11, M12; M21, M22];
    
    % Coriolis & Centrifugal Matrix C(q, dq)
    h = -m2 * l1 * lc2 * sin(q2);
    C = [h*dq2, h*(dq1 + dq2); -h*dq1, 0];
    
    % Gravity Vector G(q)
    G1 = (m1*lc1 + m2*l1)*g*cos(q1) + m2*lc2*g*cos(q1 + q2);
    G2 = m2*lc2*g*cos(q1 + q2);
    G = [G1; G2];
end
