function M = compute_metrics(R, P)
%COMPUTE_METRICS  Scalar performance numbers for one run.
%   Contour error  : distance from the true tool position to the path
%   Tracking error : distance from the true tool position to where the
%                    reference says it should be at that instant
%   All lengths are returned in mm, times in s.
mm  = 1e-3;
ecn = sqrt(sum(R.ec.^2, 1));
etr = sqrt(sum((R.pr - R.p).^2, 1));
mv  = R.t <= R.t_move;                         % samples while moving

M.ec_max   = max(ecn)/mm;
M.ec_rms   = sqrt(mean(ecn(mv).^2))/mm;
M.et_max   = max(etr)/mm;
M.et_rms   = sqrt(mean(etr(mv).^2))/mm;
M.e_axis_rms = sqrt(mean((R.pr(:,mv) - R.p(:,mv)).^2, 2))/mm;   % 3x1
M.e_final  = etr(end)/mm;
M.pass     = M.ec_max <= P.metrics.tol/mm;

% Execution time: end of the reference motion, then the time until the
% tool is (and stays) within tol of the end point.
M.t_move   = R.t_move;
inside     = etr <= P.metrics.tol;
last_out   = find(~inside, 1, 'last');
if isempty(last_out)
    M.t_done = R.t_move;
elseif last_out == numel(inside)
    M.t_done = NaN;                            % never settled in the window
else
    M.t_done = max(R.t_move, R.t(last_out + 1));
end

% Control effort
M.u_rms     = sqrt(mean(R.u.^2, 2));                       % 3x1 [N]
M.u_peak_pct = 100*max(abs(R.ucmd), [], 2)./P.lim.Fmax;   % 3x1, unsaturated
M.sat_pct   = 100*mean(any(R.sat, 1));                    % % of samples
M.feed_pk   = R.feed_pk/mm;                               % [mm/s] reached
end
