clc;
clear;
close all;

%% Finite T and w = 2*pi

T = 100;

function dzdt = odefun(t, z)
    x = z(1:2);
    p = z(3:4);

    w = 2*pi;
    Q = eye(2);
    R = 1;
    
    A = [0, cos(w*t);
         sin(w*t), 0];
    B = [0; 1];

    u = -0.5*(1/R)*B'*p;

    dxdt = A*x + B*u;
    dpdt = -Q*x -Q'*x -A'*p;

    dzdt = [dxdt; dpdt];
end

function bc = bcfun(ya, yb)
    Qf = 100*eye(2);
    x0 = [1; -1];

    bc_init = ya(1:2) - x0;
    bc_term = yb(3:4) - 2*Qf*yb(1:2);

    bc = [bc_init; bc_term];
end

t = linspace(0, T, 1000);
z0 = [1, 1, 0, 0];
solinit = bvpinit(t, z0);

options = bvpset('RelTol', 1e-8, 'AbsTol', 1e-5);

sol = bvp4c(@odefun, @bcfun, solinit, options);

t = sol.x;
z = sol.y;

x1 = z(1,:);
x2 = z(2,:);
p1 = z(3,:);
p2 = z(4,:);

B = [0; 1];
p = [p1; p2];
u = -0.5*B'*p;

figure;
subplot(2,1,1);
plot(t, x1, 'r', t, x2, 'b', 'LineWidth', 1.5);
grid on; legend('x_1', 'x_2'); title('System States');

subplot(2,1,2);
plot(t, u, 'g', 'LineWidth', 1.5);
grid on; title('Optimal Control u(t)'); xlabel('Time (s)');

%% Infinite T and w = 0
A = [0, 1;
     0, 0];
B = [0; 1];
Q = eye(2);
R = 1;

[P, K, L] = icare(A, B, Q, R);