

clear; close all; clc

% population size
pop = 100;

% generation number
gen = 1000;

% the number of the objective functions
M = 3; 

% the number of the variables
V = 35;

x = load('chromosome_final.txt');

n = 6;

figure(1)
clf
figure(1)
subplot(1, 3, 1)
hold on
plot(x(n, 36), x(n, 37), 'o', 'MarkerFaceColor', 'b', 'MarkerSize', 10)
plot(x(:, 36), x(:, 37), 'o')
hold off
legend('selected solution')
xlabel('f_1: traveling time [sec]')
ylabel('f_2: mean acceleration [rad/s^2]')
grid on
axis([2 12 0 15])
subplot(1, 3, 2)
hold on
plot(x(n, 36), x(n, 38), 'o', 'MarkerFaceColor', 'b', 'MarkerSize', 10)
plot(x(:, 36), x(:, 38), 'o')
hold off
% legend('initial populations', '100th generation', '500th generation', 'final generation')
xlabel('f_1: traveling time [sec]')
ylabel('f_3: mean jerk [rad/s^3]')
grid on
axis([2 12 0 2500])
subplot(1, 3, 3)
hold on
plot(x(n, 37), x(n, 38), 'o', 'MarkerFaceColor', 'b', 'MarkerSize', 10)
plot(x(:, 37), x(:, 38), 'o')
hold off
% legend('initial populations', '100th generation', '500th generation', 'final generation')
xlabel('f_2: mean acceleration [rad/s^2]')
ylabel('f_3: mean jerk [rad/s^3]')
grid on
axis([0 15 0 2500])