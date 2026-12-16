clc;
clear;
close all;

%% Question 5

global k1 k2 k3 k4 c1 c2 x1f R Imin Imax T x0

k1 = 0.5;
k2 = 0.1;
k3 = 1;
c1 = 1000;
c2 = 1000;
x1f = 10;
R = 0.3;
k4 = 10;
Imin = -2;
Imax = 2;
T = 10;
x0 = [0; 0];

function dzdt = odefun(t, z)
    global k1 k2 k3 k4 R c1 c2 x1f Imin Imax
    
    x = z(1:2);
    p = z(3:4);

    u = -(1/(2*R))*(k4*x(2)+k3*p(2));
    u = max(Imin, min(Imax, u));

    dx1dt = x(2);
    dx2dt = -k1*x(2) - k2*x(2)^2 + k3*u;

    dp1dt = 0;
    dp2dt = -k4*u -p(1) + k1*p(2) + 2*p(2)*k2*x(2);

    dzdt = [dx1dt; dx2dt; dp1dt; dp2dt];
end

function bc = bcfun(ya, yb)
    global c1 c2 x1f
    bc_init = [ya(1) - 0;
               ya(2) - 0];
    bc_term = [yb(3) - 2*c1*(yb(1)-x1f);
               yb(4) - 2*c2*yb(2)];
    bc = [bc_init; bc_term];
end

t = linspace(0, T, 1000);
z0 = [0, 0, 0, 0];
solinit = bvpinit(t, z0);

options = bvpset('RelTol', 1e-10, 'AbsTol', 1e-7);

sol = bvp4c(@odefun, @bcfun, solinit, options);

t = sol.x;
z = sol.y;

x1 = z(1,:);
x2 = z(2,:);
p1 = z(3,:);
p2 = z(4,:);

u = -(1/(2*R))*(k4*x2+k3*p2);
u = max(Imin, min(Imax, u));

figure;
subplot(2,1,1);
plot(t, x1, 'r', t, x2, 'b', 'LineWidth', 1.5);
grid on; legend('x_1', 'x_2'); title('System States');

subplot(2,1,2);
plot(t, u, 'g', 'LineWidth', 1.5);
grid on; title('Optimal Control u(t)'); xlabel('Time (s)');

%% Question 6
x0_new = [-1; 0];

[t_new, x_new] = ode45(@(t,x) f(t, x, sol), [0 T], x0_new);

u_new = zeros(size(t_new));
for i = 1:length(t_new)
    z_vals = deval(sol, t_new(i));
    u_val = -(1/(2*R))*(k4*z_vals(2) + k3*z_vals(4));
    u_new(i) = max(Imin, min(Imax, u_val));
end

figure;
subplot(2,1,1);
hold on;
plot(t, x1, 'r--', 'LineWidth', 1); 
plot(t_new, x_new(:,1), 'r', 'LineWidth', 1.5); 
grid on; 
legend('x_1 (Original)', 'x_1 (New x_0)');
title('Effect of Initial Condition Error (Open-Loop)');
ylabel('Position (m)');

subplot(2,1,2);
hold on;
plot(t, x2, 'b--', 'LineWidth', 1); 
plot(t_new, x_new(:,2), 'b', 'LineWidth', 1.5);
grid on;
legend('x_2 (Original)', 'x_2 (New x_0)');
ylabel('Velocity (m/s)');
xlabel('Time (s)');

function dxdt = f(t, x, sol)
    global k1 k2 k3 k4 R Imin Imax
    
    z_orig = deval(sol, t); 
    x_orig2 = z_orig(2);
    p_orig2 = z_orig(4);
    
    u_fixed = -(1/(2*R))*(k4*x_orig2 + k3*p_orig2);
    u_fixed = max(Imin, min(Imax, u_fixed));
    
    dx1dt = x(2);
    dx2dt = -k1*x(2) - k2*x(2)^2 + k3*u_fixed;
    
    dxdt = [dx1dt; dx2dt];
end

%% Question 7
global Qf Q
Qf = 40*eye(2);
Q = 4*eye(2);
R = 2;

[t_ric, P_vec] = ode45(@(t, P) riccati(t, P, sol), [T 0], Qf(:));

K = zeros(length(t_ric), 2);
B = [0; k3]; 

for i = 1:length(t_ric)
    P_mat = reshape(P_vec(i,:), [2, 2]);
    K(i,:) = (1/R) * B' * P_mat;
end

function dPdt = riccati(t, P_vec, sol)
    global k1 k2 k3 R Q 
    P = reshape(P_vec, [2, 2]);
    
    z_nom = deval(sol, t);
    x2_nom = z_nom(2);
    
    A = [0, 1; 
         0, -k1 - 2*k2*x2_nom];
    B = [0; k3];
    
    dPdt_mat = -A'*P - P*A - Q + P*B*(1/R)*B'*P;
    
    dPdt = dPdt_mat(:);
end

% For Simulink
time_sim = flipud(t_ric); 
K1 = flipud(K(:,1)); 
K2 = flipud(K(:,2));

z_nom = deval(sol, time_sim);
x1_nom = z_nom(1,:)';
x2_nom = z_nom(2,:)';

p2_nom = z_nom(4,:)';
u_nom = -(1/(2*R)) * (k4*x2_nom + k3*p2_nom);
u_nom = max(Imin, min(Imax, u_nom)); 

u_nom_matrix = [time_sim, u_nom];