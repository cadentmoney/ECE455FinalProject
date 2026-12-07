function [ec, idx] = contour_error(p, geo, idx, win)
%CONTOUR_ERROR  Vector from position p to the nearest point on the path.
%   [ec, idx] = contour_error(p, geo, idx, win)
%   p   : 3x1 position (measured or true) [m]
%   geo : path table from make_trajectory (geo.pts 3xM)
%   idx : index of the previous nearest point (start with 1)
%   win : half-width of the search window, in table points
%   ec  : 3x1 vector p_nearest - p [m]; |ec| is the contour error.
%         Away from corners it is perpendicular to the path tangent.
%         At a sharp corner (square) it is the distance to the corner.
%
%   The search only looks near the previous nearest point, so it cannot
%   jump to another part of the path where the path comes close to itself
%   (figure-8 crossing, the next helix turn). If the minimum lands on the
%   edge of the window the window is moved and the search repeated.
%   On a closed path (geo.closed) the window wraps around, so overshooting
%   the end point along the path counts as being on the path.
M  = size(geo.pts, 2);
cl = isfield(geo, 'closed') && geo.closed;
for it = 1:50
    if cl
        ii = mod((idx - win:idx + win) - 1, M - 1) + 1;   % last pt == first
    else
        ii = max(1, idx - win):min(M, idx + win);
    end
    d2 = sum((geo.pts(:,ii) - p).^2, 1);
    [~, jj] = min(d2);  j = ii(jj);
    edge = (jj == 1 || jj == numel(ii));
    if edge && (cl || (j > 1 && j < M))
        idx = j;                 % minimum on the window edge: recentre
    else
        break
    end
end
idx = j;

% Refine: project onto the two polyline segments touching vertex j
best = geo.pts(:,j);  bd = sum((best - p).^2);
for k = [j-1, j]
    if cl && k == 0, k = M - 1; end
    if k >= 1 && k < M
        a  = geo.pts(:,k);  ab = geo.pts(:,k+1) - a;
        L2 = ab'*ab;
        if L2 > 0
            tt = ((p - a)'*ab)/L2;
            % Clamp to the segment, except past the two ends of an open
            % path: there the end segment is extended so the error stays
            % perpendicular (overshooting the end point is a positioning
            % error, reported separately, not a contour error).
            if cl || k > 1,     tt = max(tt, 0); end
            if cl || k < M - 1, tt = min(tt, 1); end
            q  = a + tt*ab;  dq = sum((q - p).^2);
            if dq < bd, bd = dq; best = q; end
        end
    end
end
ec = best - p;
end
