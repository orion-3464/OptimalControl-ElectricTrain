clc;
clear;
close all;

function dzdt = odefun(t, z)
    % z = [x1, x2, p1, p2] - augmented state
    x = z(1:2);
    p = z(3:4);

    A = [0, 1;
         2, 3];
    B = [4; 5];

    u = -0.5*B'*p;

    dxdt = A*x + B*u;
    dpdt = -A'*p;

    dzdt = [dxdt; dpdt];
end

function bc = bcfun(ya, yb)
    % ya -> initial contitions (x(0))
    % yb -> valueas at T = 10
    % 1 -> x1, 2 -> x2, 3 -> p1, 4 -> p2

    bc_init = [ya(1) - 0; %x1(0) = 0
               ya(2) - (-1)]; %x2(0) = -1
     
    % p1(10) = 10*(x1(10) - 10)
    % p2(10) = 16*x2(10)
    bc_term = [yb(3) - 10*(yb(1) - 10);
               yb(4) - 16*yb(2)];
    
    bc = [bc_init; bc_term];
end

t = linspace(0, 10, 1000);
z0 = [0, 0, 0, 0];
solinit = bvpinit(t, z0);

options = bvpset('RelTol', 1e-13, 'AbsTol', 1e-8);

sol = bvp4c(@odefun, @bcfun, solinit, options);

t = sol.x;
z = sol.y;

x1 = z(1,:);
x2 = z(2,:);
p1 = z(3,:);
p2 = z(4,:);

u = -2*p1 - 2.5*p2;

figure;
subplot(2,1,1);
plot(t, x1, 'r', t, x2, 'b', 'LineWidth', 1.5);
grid on; legend('x_1', 'x_2'); title('System States');

subplot(2,1,2);
plot(t, u, 'g', 'LineWidth', 1.5);
grid on; title('Optimal Control u(t)'); xlabel('Time (s)');