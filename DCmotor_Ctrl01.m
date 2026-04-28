clc;clear;close all;

format long e
% Motor Drive parameters
L = 8e-6;
R = 5;
Kt = 1.2;
Kb = 1.2;
Jm = 0.5;
JL = 5;
N = 1/100;
Ks = 1e8;
Vmax = 48;

% Ref and Horizon
theta_ref = 3.0;
T_final = 3.0;

% State Space Matrices
% state: [i; θm'; θm; θl'; θl]

A = [-R/L -Kb/L 0 0 0;
    Kt/Jm 0 -Ks/Jm 0 (Ks*N)/Jm;
    0 1 0 0 0;
    0 0 Ks/(JL*N) 0 -Ks/JL;
    0 0 0 1 0];

B = [1/L; 0; 0; 0; 0];

C = [0 0 0 0 1];
D = 0;

Co_num = ctrb(A, B);
Ob_num = obsv(A, C);
col_norms = vecnorm(Co_num,2,1); col_norms(col_norms==0)=1;
row_norms = vecnorm(Ob_num,2,2); row_norms(row_norms==0)=1;
fprintf('rank(ctrb) = %d \n', rank(Co_num ./ col_norms))
fprintf('rank(obsv) = %d \n', rank(Ob_num ./ row_norms))

% Cost Function Params
x_star = [0; 0; N*theta_ref; 0; theta_ref];
Q = zeros(5);
R = 1;
alpha = 3;
H = alpha*(C'*C);
BRiBt = B*(1/R)*B';


% Closed Loop System dynamics
function dx = dcMot_ode(t, x, A, B, get_K, x_star, Vmax)
    K_t = get_K(t);
    Va = -K_t*(x - x_star);
    Va = max(-Vmax, min(Vmax, Va));
    dx = A*x + B*Va;
end

% Ricatti ODE 
function dP = riccati_ode(~, P_, A, BRiBt, Q)
    P = reshape(P_, 5, 5);
    P = (P + P') / 2;
    dP = P*A + A'*P - P*BRiBt*P + Q;
    dP = dP(:);
end

compt_ode = @(tau, P_) riccati_ode(tau, P_, A, BRiBt, Q);
opts_ric = odeset('RelTol', 1e-9, ...
                  'AbsTol', 1e-11, ...
                  'MaxStep', T_final/200);

% Compute P from riccati 
[tau_sol, P_sol] = ode15s(compt_ode, [0, T_final], H(:), opts_ric);


% Backward time to Forward time view
t_fwd = T_final - tau_sol;
[t_fwd, idx_sort] = sort(t_fwd);
P_sorted = P_sol(idx_sort, :);

% Compute time-varying gain K 
n_pts = length(t_fwd);
K = zeros(n_pts, 5);
for i = 1:n_pts
    P_i = reshape(P_sorted(i, :), 5, 5);
    P_i = (P_i + P_i')/2;
    K(i, :) = (1/R)*(B' * P_i);
end

K_interp = cell(5,1);
for j = 1:5
    K_interp{j} = griddedInterpolant(t_fwd, K(:,j), 'pchip');
end

get_K = @(t) cellfun(@(f) f(t), K_interp)';


%  Closed-loop ODE: 
cl_ode = @(t, x) dcMot_ode(t, x, A, B, get_K, x_star, Vmax);
x0   = zeros(5,1);
opts_sim = odeset('RelTol', 1e-8,  ...
                  'AbsTol', 1e-10, ...
                  'MaxStep', T_final/500);


[t_s, x_sol] = ode15s(cl_ode, [0, T_final], x0, opts_sim);

thetaL = x_sol(:,5);
thetaL_T = thetaL(end);

fprintf('Final theta_L = %.6f\n', thetaL_T);

figure;
plot(t_s, x_sol(:,5), 'LineWidth', 2);
hold on;
yline(theta_ref, '--r');
xlabel('Time (s)');
ylabel('\theta_L (rad)');
title('Load Position Tracking');
grid on;


