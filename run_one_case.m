%% RUN_ONE_CASE  End-to-end sanity check: one trajectory, 3 speeds, 3 controllers
% Expected: slow error small, Z holds against gravity, saturation (if any)
% only at high speed, CCC contour error <= PID contour error.
clear all; clc; close all;
setup_paths;
P  = mk4s_params();
mm = 1e-3;
traj = 'circle';

%% Run
ctrls = P.test.controllers;
for i = 1:numel(P.test.speeds)
    T = make_trajectory(traj, P, P.test.speeds(i));
    for j = 1:numel(ctrls)
        R(i,j) = run_sim(P, ctrls{j}, T);
        M = R(i,j).M;
        fprintf('%-7s %4.0f mm/s  %-4s  ec_max %8.4f mm  ec_rms %8.4f mm  ', ...
            traj, P.test.speeds(i)/mm, ctrls{j}, M.ec_max, M.ec_rms);
        fprintf('Z err %7.4f mm  sat %5.1f%%  pass %d\n', ...
            1e3*max(abs(R(i,j).pr(3,:) - R(i,j).p(3,:))), M.sat_pct, M.pass);
    end
end

%% Figure 1: contour error vs time, PID vs CCC at each speed
figure(1);
for i = 1:numel(P.test.speeds)
    subplot(numel(P.test.speeds), 1, i); hold on;
    for j = find(~strcmp(ctrls, 'ff'))
        plot(R(i,j).t, sqrt(sum(R(i,j).ec.^2))/mm, 'LineWidth', 1.5);
    end
    plot(R(i,1).t([1 end]), P.metrics.tol/mm*[1 1], 'k--', 'LineWidth', 1.5);
    grid on; ylabel('|e_c| [mm]');
    title(sprintf('%s at %.0f mm/s', traj, P.test.speeds(i)/mm));
    legend([ctrls(~strcmp(ctrls, 'ff')), {'tolerance'}], 'Location', 'northwest');
    set(gca, 'FontSize', 12);
end
xlabel('Time [s]');

%% Figure 2: path overlay at the fast speed, error magnified
k = 200;                                         % magnification
figure(2); hold on;
plot(R(end,1).geo.pts(1,:)/mm, R(end,1).geo.pts(2,:)/mm, 'k', 'LineWidth', 1.5);
for j = find(~strcmp(ctrls, 'ff'))
    pm = R(end,j).p - k*R(end,j).ec;             % push the error out k times
    plot(pm(1,:)/mm, pm(2,:)/mm, 'LineWidth', 1.5);
end
axis equal; grid on; xlabel('X [mm]'); ylabel('Y [mm]');
title(sprintf('%s at %.0f mm/s, contour error x%d', traj, P.test.speeds(end)/mm, k));
legend(['path', ctrls(~strcmp(ctrls, 'ff'))], 'Location', 'best');
set(gca, 'FontSize', 12);
