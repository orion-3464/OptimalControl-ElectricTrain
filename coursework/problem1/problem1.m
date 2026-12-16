clc;
clear;
close all;

b = 1;
x0 = [-1, 0]';
xT = [0, 0]';

A = [0, 1;
     0, 0];
B = [0; b];
C = [1, 0;
     0, 1];
D = [0; 0];

%% Plot State Space Trajectories
c = -2:1:2;
x2 = linspace(-1.5, 1.5, 500);

figure;
hold on;
grid on;

for i = 1:length(c)
    x11 = (-1/2*b)*x2.^2 + c(i); % u = -1
    x12 = (1/2*b)*x2.^2 + c(i); % u = 1
    if c(i) == -1
        p1 = plot(x12, x2, LineWidth=2, Color="r", DisplayName='u=1');
        plot(x11, x2, LineWidth=1, Color="k", LineStyle="--");
    elseif c(i) == 0
        plot(x12, x2, LineWidth=1, Color="k", LineStyle="--");
        p2 = plot(x11, x2, LineWidth=2, Color="b", DisplayName='u=-1');
    else
        plot(x12, x2, LineWidth=1, Color="k", LineStyle="--");
        plot(x11, x2, LineWidth=1, Color="k", LineStyle="--");
    end
end

x21 = linspace(0, 1, 100);
x1_0 = (1/2)*x21.^2 - 1; % u = 1
x22 = linspace(1, 0, 100);
x1_1 = (-1/2)*x22.^2; % u = -1
p3 = plot(x1_0, x21, LineWidth=3, Color="k", DisplayName="Trajectory");
p4 = plot(x1_1, x22, LineWidth=3, Color="k", HandleVisibility='off');

p5 = plot(-0.5, 1, 'mo', DisplayName='Switching', LineWidth=2, MarkerSize=10);
p6 = plot(-1, 0, 'g.', LineWidth=2, DisplayName='Start', MarkerSize=30);
p7 = plot(0, 0, 'r.', LineWidth=2, DisplayName='Finish', MarkerSize=30);

quiver(-1.15, 0.2, 0.1, 0.15, 'k', 'MaxHeadSize', 2, 'LineWidth', 1.5, 'HandleVisibility', 'off');
quiver(0.5*0.55^2-1, 0.55+0.20, 0.1, 0.15, 'k', 'MaxHeadSize', 2, 'LineWidth', 1.5, 'HandleVisibility', 'off');

quiver(-0.5*0.8^2, 0.8+0.20, 0.1, -0.15, 'k', 'MaxHeadSize', 2, 'LineWidth', 1.5, 'HandleVisibility', 'off');
quiver(-0.5*0.4^2, 0.4+0.20, 0.1, -0.15, 'k', 'MaxHeadSize', 2, 'LineWidth', 1.5, 'HandleVisibility', 'off');

text(-1.7, 0.4, 'u = +1', 'Color', 'k', 'FontWeight', 'bold', 'FontSize', 11);
text(0.15, 0.6, 'u = -1', 'Color', 'k', 'FontWeight', 'bold', 'FontSize', 11);

xline(0, 'k-', 'LineWidth', 0.5);
yline(0, 'k-', 'LineWidth', 0.5);
box on;
legend([p1, p2, p3, p5, p6, p7]);
xlabel("x1 (Position)");
xlim([-2.5, 2.5]);
ylabel("x2 (Velocity)");
title("State Space Trajectories");

