

clear; close all; clc

% population size
pop = 100;

% generation number
gen = 1000;

% the number of the objective functions
M = 3; 

% the number of the variables
V = 35;

x0 = load('chromosome_initial.txt');
xi = load('chromosome_iter.txt');
xf = load('chromosome_final.txt');


figure(1)
clf
figure(1)
hold on
plot3(x0(:, 36), x0(:, 37), x0(:, 38), '.')
% plot3(xi(10001:10100, 36), xi(10001:10100, 37), xi(10001:10100, 38), 's')
% plot3(xi(50001:50100, 36), xi(50001:50100, 37), xi(50001:50100, 38), '*')
plot3(xf(:, 36), xf(:, 37), xf(:, 38), 'o')
plot3(x0(4, 36), x0(4, 37), x0(4, 38), 'r.', 'MarkerSize', 24)
hold off
legend('initial populations', '100th generation', '500th generation', 'final generation')
xlabel('f_1: traveling time [sec]')
ylabel('f_2: mean acceleration [rad/s^2]')
zlabel('f_3: mean jerk [rad/s^3]')
grid on
axis([2 12 0 15 0 2500])