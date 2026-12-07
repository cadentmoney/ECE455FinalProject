%% RUN_TEST_MATRIX  3 controllers x 5 trajectories x 3 speeds = 45 runs
% Saves full logs to analysis/results/test_matrix.mat and a one-row-per-run
% summary to analysis/results/test_matrix.csv.
clear all; clc; close all;
setup_paths;
P  = mk4s_params();
mm = 1e-3;
out = fullfile(fileparts(mfilename('fullpath')), 'analysis', 'results');
if ~exist(out, 'dir'), mkdir(out); end

%% Run all cases
C = P.test.controllers;  Tr = P.test.trajs;  V = P.test.speeds;
n = 0;  tic;
for it = 1:numel(Tr)
    for iv = 1:numel(V)
        T = make_trajectory(Tr{it}, P, V(iv));
        for ic = 1:numel(C)
            n = n + 1;
            Res(n) = run_sim(P, C{ic}, T);
            fprintf('[%2d/%d] %-6s %4.0f mm/s %-4s ec_max %8.4f  ec_rms %8.4f mm  sat %5.1f%%\n', ...
                n, numel(C)*numel(Tr)*numel(V), Tr{it}, V(iv)/mm, C{ic}, ...
                Res(n).M.ec_max, Res(n).M.ec_rms, Res(n).M.sat_pct);
        end
    end
end
fprintf('Done in %.0f s\n', toc);

%% Save
save(fullfile(out, 'test_matrix.mat'), 'Res', 'P', '-v7');
write_summary_csv(Res, fullfile(out, 'test_matrix.csv'));
