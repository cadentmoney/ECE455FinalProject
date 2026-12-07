%% RUN_FEED_SWEEP  Highest feedrate that keeps max contour error under tol
% For each controller in P.sweep.controllers and each trajectory, runs every
% feed in P.sweep.feeds. Reports
%   feed_cont : highest feed such that it AND every slower feed pass
%   feed_any  : highest feed that passes at all
% Saves analysis/results/feed_sweep.mat and feed_sweep.csv.
clear all; clc; close all;
setup_paths;
P  = mk4s_params();
mm = 1e-3;
out = fullfile(fileparts(mfilename('fullpath')), 'analysis', 'results');
if ~exist(out, 'dir'), mkdir(out); end

%% Sweep
C = P.sweep.controllers;  Tr = P.test.trajs;  F = P.sweep.feeds;
ecmax = nan(numel(C), numel(Tr), numel(F));
ecrms = ecmax;  satp = ecmax;
tic;
for it = 1:numel(Tr)
    for iv = 1:numel(F)
        T = make_trajectory(Tr{it}, P, F(iv));
        for ic = 1:numel(C)
            R = run_sim(P, C{ic}, T);
            ecmax(ic,it,iv) = R.M.ec_max;
            ecrms(ic,it,iv) = R.M.ec_rms;
            satp(ic,it,iv)  = R.M.sat_pct;
        end
        tmp = [C; num2cell(squeeze(ecmax(:,it,iv)))'];
        fprintf('%-6s %4.0f mm/s  %s\n', Tr{it}, F(iv)/mm, sprintf('%s %.4f  ', tmp{:}));
    end
end
fprintf('Done in %.0f s\n', toc);

%% Max feed under tolerance
pass = ecmax <= P.metrics.tol/mm;
feed_cont = zeros(numel(C), numel(Tr));  feed_any = feed_cont;
for ic = 1:numel(C)
    for it = 1:numel(Tr)
        p  = squeeze(pass(ic,it,:))';
        k1 = find(~p, 1) - 1;  if isempty(k1), k1 = numel(F); end
        k2 = find(p, 1, 'last');
        if k1 > 0, feed_cont(ic,it) = F(k1)/mm; end
        if ~isempty(k2), feed_any(ic,it) = F(k2)/mm; end
    end
end
disp('Highest feed with all slower feeds passing [mm/s] (rows = controllers):');
disp([{''}, Tr; C', num2cell(feed_cont)]);

%% Save
save(fullfile(out, 'feed_sweep.mat'), 'C', 'Tr', 'F', 'ecmax', 'ecrms', 'satp', ...
     'pass', 'feed_cont', 'feed_any', 'P', '-v7');
fid = fopen(fullfile(out, 'feed_sweep.csv'), 'w');
fprintf(fid, 'controller,trajectory,feed_mm_s,ec_max_mm,ec_rms_mm,sat_pct,pass\n');
for ic = 1:numel(C), for it = 1:numel(Tr), for iv = 1:numel(F)
    fprintf(fid, '%s,%s,%.1f,%.5f,%.5f,%.3f,%d\n', C{ic}, Tr{it}, F(iv)/mm, ...
        ecmax(ic,it,iv), ecrms(ic,it,iv), satp(ic,it,iv), pass(ic,it,iv));
end, end, end
fclose(fid);
