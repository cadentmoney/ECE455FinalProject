%% MAKE_PLOTS  All report/slide figures from the saved results
% Needs analysis/results/test_matrix.mat (run_test_matrix) and
% analysis/results/feed_sweep.mat (run_feed_sweep). PNGs are written to
% analysis/results/figs.

run_test_matrix;
run_feed_sweep;

clear all; clc; close all;
setup_paths;
root = fileparts(mfilename('fullpath'));
res  = fullfile(root, 'analysis', 'results');
figd = fullfile(res, 'figs');
if ~exist(figd, 'dir'), mkdir(figd); end
load(fullfile(res, 'test_matrix.mat'));            % Res, P
mm  = 1e-3;
Tr  = P.test.trajs;  V = P.test.speeds;  FB = {'pid','ccc'};
lbl = struct('ff','Feedforward only','pid','Independent PID','ccc','PID + CCC');
col = struct('ff',[0.6 0.6 0.6],'pid',[0.85 0.33 0.10],'ccc',[0 0.45 0.74]);
pick = @(c,t,v) Res(strcmp({Res.ctrl},c) & strcmp({Res.traj},t) & abs([Res.feed]-v) < 1e-9);

%% Figure 1: path overlays, 3 speeds x 2 magnifications = 6 figures
% Figures 11-16, saved as fig1_path_overlays_<speed>_<mag>x.png.
% The plotted curve is the path point minus mag*(contour error), i.e. the
% deviation from the path scaled by mag. mag = 1 is the true geometry (the
% deviations are tens of microns, so the curves sit on top of the path).
spd_names = {'slow', 'medium', 'fast'};
mags      = [1 30];
fig_n     = 10;
fig1_size = [1500 420];   % window [width height] in pixels for the Figure 1 set
fig1_top  = 0.80;         % top edge of the panels (incl. their titles) as a fraction of window height;
                          % lower it to leave more room for the overall title
for iv = 1:numel(V)
    for im = 1:numel(mags)
        k = mags(im);
        fig_n = fig_n + 1;
        figure(fig_n); clf; set(gcf, 'Position', [50 50 fig1_size]);
        ax = zeros(1, numel(Tr));
        for it = 1:numel(Tr)
            ax(it) = subplot(1, numel(Tr), it); hold on;
            R0 = pick('pid', Tr{it}, V(iv));
            is3 = any(abs(R0.geo.pts(3,:)) > 0);
            if is3
                plot3(R0.geo.pts(1,:)/mm, R0.geo.pts(2,:)/mm, R0.geo.pts(3,:)/mm, 'k', 'LineWidth', 1.5);
            else
                plot(R0.geo.pts(1,:)/mm, R0.geo.pts(2,:)/mm, 'k', 'LineWidth', 1.5);
            end
            for c = FB
                R  = pick(c{1}, Tr{it}, V(iv));
                pm = (R.p + R.ec) - k*R.ec;            % path point minus k*error
                if is3
                    plot3(pm(1,:)/mm, pm(2,:)/mm, pm(3,:)/mm, 'Color', col.(c{1}), 'LineWidth', 1.5);
                else
                    plot(pm(1,:)/mm, pm(2,:)/mm, 'Color', col.(c{1}), 'LineWidth', 1.5);
                end
            end
            if is3, view(35, 25); zlabel('Z [mm]'); end
            axis equal; grid on; xlabel('X [mm]'); ylabel('Y [mm]');
            title(Tr{it}); set(gca, 'FontSize', 12);
        end
        % Keep the panels below fig1_top so they cannot touch the overall title.
        % MATLAB: OuterPosition (includes each panel's title and tick labels);
        % plain 'Position' is ignored there when 'axis equal' is on.
        % Octave: shrink 'Position' instead (OuterPosition over-shrinks there).
        nT = numel(Tr);
        for it = 1:nT
            if exist('OCTAVE_VERSION', 'builtin') == 0
                set(ax(it), 'OuterPosition', [(it-1)/nT, 0.02, 1/nT, fig1_top - 0.02]);
            else
                p = get(ax(it), 'Position');
                p(4) = max(fig1_top - p(2), 0.1);
                set(ax(it), 'Position', p);
            end
        end
        legend({'path', lbl.pid, lbl.ccc}, 'Location', 'southoutside');
        annotation('textbox', [0 0.92 1 0.08], 'String', ...
            sprintf('Path overlays, %s speed (%.0f mm/s), contour error magnified x%d', ...
                    spd_names{iv}, V(iv)/mm, k), ...
            'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'FontSize', 12);
        print(fig_n, fullfile(figd, sprintf('fig1_path_overlays_%s_%dx.png', spd_names{iv}, k)), ...
              '-dpng', '-r150');
    end
end

%% Figure 2: contour error vs time at the fast speed
figure(2); set(gcf, 'Position', [50 50 1000 800]);
for it = 1:numel(Tr)
    subplot(numel(Tr), 1, it); hold on;
    for c = FB
        R = pick(c{1}, Tr{it}, V(end));
        plot(R.t, sqrt(sum(R.ec.^2))/mm, 'Color', col.(c{1}), 'LineWidth', 1.5);
    end
    plot(R.t([1 end]), P.metrics.tol/mm*[1 1], 'k--', 'LineWidth', 1.5);
    grid on; ylabel('|e_c| [mm]'); title(sprintf('%s, %.0f mm/s', Tr{it}, V(end)/mm));
    set(gca, 'FontSize', 12);
end
xlabel('Time [s]');
legend({lbl.pid, lbl.ccc, 'tolerance'}, 'Location', 'northeast');
print(2, fullfile(figd, 'fig2_contour_error_vs_time.png'), '-dpng', '-r150');

%% Figure 3: grouped bars of RMS and max contour error
names = {};  E = zeros(numel(Tr)*numel(V), 2, 2);  n = 0;
for it = 1:numel(Tr)
    for iv = 1:numel(V)
        n = n + 1;  names{n} = sprintf('%s %.0f', Tr{it}, V(iv)/mm);
        for ic = 1:2
            M = pick(FB{ic}, Tr{it}, V(iv)).M;
            E(n, ic, 1) = M.ec_rms;  E(n, ic, 2) = M.ec_max;
        end
    end
end
figure(3); set(gcf, 'Position', [50 50 1200 700]);
ttl = {'RMS contour error while moving', 'Max contour error'};
for s = 1:2
    subplot(2, 1, s);
    b = bar(E(:,:,s), 'grouped');
    set(b(1), 'FaceColor', col.pid);  set(b(2), 'FaceColor', col.ccc);
    hold on;
    if s == 2, plot([0 n+1], P.metrics.tol/mm*[1 1], 'k--', 'LineWidth', 1.5); end
    set(gca, 'XTick', 1:n, 'XTickLabel', names, 'FontSize', 12); xlim([0 n+1]);
    if exist('OCTAVE_VERSION', 'builtin') == 0, xtickangle(45); end
    grid on; ylabel('[mm]'); title(ttl{s});
end
legend({lbl.pid, lbl.ccc, 'tolerance'}, 'Location', 'northwest');
print(3, fullfile(figd, 'fig3_error_bars.png'), '-dpng', '-r150');

%% Figure 4: saturation / effort comparison
U = zeros(n, 2);  S = U;  n = 0;
for it = 1:numel(Tr)
    for iv = 1:numel(V)
        n = n + 1;
        for ic = 1:2
            M = pick(FB{ic}, Tr{it}, V(iv)).M;
            U(n, ic) = max(M.u_peak_pct(1:2));  S(n, ic) = M.sat_pct;
        end
    end
end
figure(4); set(gcf, 'Position', [50 50 1200 700]);
subplot(2,1,1); b = bar(U, 'grouped'); hold on;
set(b(1), 'FaceColor', col.pid);  set(b(2), 'FaceColor', col.ccc);
plot([0 n+1], [100 100], 'k--', 'LineWidth', 1.5);
set(gca, 'XTick', 1:n, 'XTickLabel', names, 'FontSize', 12); xlim([0 n+1]); grid on;
ylabel('% of F_{max}'); title('Peak XY force command (unsaturated)');
subplot(2,1,2); b = bar(S, 'grouped');
set(b(1), 'FaceColor', col.pid);  set(b(2), 'FaceColor', col.ccc);
set(gca, 'XTick', 1:n, 'XTickLabel', names, 'FontSize', 12); xlim([0 n+1]); grid on;
ylabel('% of samples'); title('Time in saturation');
legend({lbl.pid, lbl.ccc}, 'Location', 'northwest');
print(4, fullfile(figd, 'fig4_effort.png'), '-dpng', '-r150');

%% Figures 5 and 6: feedrate sweep (headline result)
sw = fullfile(res, 'feed_sweep.mat');
if exist(sw, 'file')
    W = load(sw);
    figure(5); set(gcf, 'Position', [50 50 900 450]);
    b = bar(W.feed_cont', 'grouped'); hold on;
    for ic = 1:numel(W.C)
        set(b(ic), 'FaceColor', col.(W.C{ic}));
    end
    set(gca, 'XTick', 1:numel(W.Tr), 'XTickLabel', W.Tr, 'FontSize', 12); grid on;
    ylabel('Feedrate [mm/s]');
    title(sprintf('Highest feedrate with max contour error \\leq %.2f mm', P.metrics.tol/mm));
    legend(cellfun(@(c) lbl.(c), W.C, 'UniformOutput', false), 'Location', 'northeast');
    print(5, fullfile(figd, 'fig5_max_feed_under_tol.png'), '-dpng', '-r150');

    figure(6); set(gcf, 'Position', [50 50 1400 350]);
    for it = 1:numel(W.Tr)
        subplot(1, numel(W.Tr), it); hold on;
        for ic = 1:numel(W.C)
            plot(W.F/mm, squeeze(W.ecmax(ic,it,:)), '-o', 'Color', col.(W.C{ic}), ...
                 'LineWidth', 1.5, 'MarkerSize', 4);
        end
        plot(W.F([1 end])/mm, P.metrics.tol/mm*[1 1], 'k--', 'LineWidth', 1.5);
        grid on; xlabel('Feed [mm/s]'); title(W.Tr{it}); set(gca, 'FontSize', 12);
        if it == 1, ylabel('Max contour error [mm]'); end
    end
    legend([cellfun(@(c) lbl.(c), W.C, 'UniformOutput', false), {'tolerance'}], 'Location', 'northwest');
    print(6, fullfile(figd, 'fig6_error_vs_feed.png'), '-dpng', '-r150');
end