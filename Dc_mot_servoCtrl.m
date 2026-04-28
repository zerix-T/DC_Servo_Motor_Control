clc; clear; close all;

% Parameters
L  = 8e-6; R = 5;
Kt = 1.2; Kb = 1.2;
Jm = 0.5; JL = 5;
N  = 0.01; Ks = 1e8;

% System
A = [
   -R/L      0        -Kb/L      0          0;
    0        0         1         0          0;
   Kt/Jm   -Ks/Jm      0     Ks*N/Jm        0;
    0        0         0         0          1;
    0     Ks/(JL*N)    0     -Ks/JL         0
];

B = [1/L; 0; 0; 0; 0];

% Augmented system
A_aug = [A zeros(5,1);
         0 0 0 -1 0 0];

B_aug = [B; 0];

% LQR
Q = diag([1e-6, 1, 0.1, 100, 1, 1e6]);
Rr = 1;

K = lqr(A_aug, B_aug, Q, Rr);

% Closed-loop system
Acl = A_aug - B_aug*K;

Br = [0;0;0;0;0;1];  

C = [0 0 0 1 0 0]; 
D = 0;

sys_cl = ss(Acl, Br, C, D);

theta_ref = 3;

t = 0:1e-4:5.0;

% Use constant input = theta_ref
u_ref = theta_ref * ones(size(t));

[y,t] = lsim(sys_cl, u_ref, t);

% Plot
figure;
plot(t, y, 'LineWidth',2);
hold on;
yline(3,'--r');
xlabel('Time'); ylabel('\theta_L');
title('Closed-loop Response (No ODE)');
grid on;

fprintf('Final theta_L = %.4f\n', y(end));