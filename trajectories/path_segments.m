function segs = path_segments(name, P)
%PATH_SEGMENTS  Geometry of each test path as a list of segments.
%   Each segment is a function handle p = f(lam), lam in [0,1] (1xn),
%   returning 3xn positions [m]. The planner stops at every segment
%   boundary (square corners), and moves smoothly within a segment.
switch lower(name)
    case 'line'                             % diagonal: X and Y move together
        p0 = P.traj.line.p0;  p1 = P.traj.line.p1;
        segs = {@(lam) p0 + (p1 - p0)*lam};

    case 'square'                           % CCW from bottom-left, stop at corners
        c = P.traj.square.center;  h = P.traj.square.side/2;
        C = c + h*[-1  1  1 -1 -1;
                   -1 -1  1  1 -1;
                    0  0  0  0  0];
        segs = cell(1,4);
        for i = 1:4
            a = C(:,i);  b = C(:,i+1);
            segs{i} = @(lam) a + (b - a)*lam;
        end

    case 'circle'                           % CCW from (R,0)
        c = P.traj.circle.center;  R = P.traj.circle.R;
        th = 2*pi*P.traj.circle.laps;
        segs = {@(lam) c + [R*cos(th*lam); R*sin(th*lam); 0*lam]};

    case 'fig8'                             % lemniscate of Gerono
        c = P.traj.fig8.center;  A = P.traj.fig8.A;
        segs = {@(lam) c + [A*sin(2*pi*lam); ...
                            A*sin(2*pi*lam).*cos(2*pi*lam); 0*lam]};

    case 'helix'                            % CCW, rising in +Z
        c = P.traj.helix.center;  R = P.traj.helix.R;
        n = P.traj.helix.height/P.traj.helix.pitch;   % number of turns
        H = P.traj.helix.height;
        segs = {@(lam) c + [R*cos(2*pi*n*lam); R*sin(2*pi*n*lam); H*lam]};

    otherwise
        error('path_segments:unknown', 'Unknown trajectory "%s".', name);
end
end
