function stats = workspace_analyzer(numSamples, doPlot)
% WORKSPACE_ANALYZER Monte Carlo reachable workspace & Yoshikawa manipulability
% analysis for the 6-DOF Puma 560 manipulator.

    if nargin < 1 || isempty(numSamples), numSamples = 1500; end
    if nargin < 2 || isempty(doPlot), doPlot = (nargout == 0); end

    p560 = loadrobot('puma560', 'DataFormat', 'row', 'Gravity', [0 0 -9.81]);
    rng(42);

    lims = zeros(6, 2);
    for i = 1:6
        lims(i, :) = p560.Bodies{i}.Joint.PositionLimits;
    end

    pts = zeros(numSamples, 3);
    manip = zeros(numSamples, 1);
    for k = 1:numSamples
        q = lims(:, 1)' + rand(1, 6) .* (lims(:, 2) - lims(:, 1))';
        T = getTransform(p560, q, 'link6');
        pts(k, :) = T(1:3, 4)';
        J = geometricJacobian(p560, q, 'link6');
        manip(k) = sqrt(max(0, det(J * J')));
    end

    r = hypot(pts(:, 1), pts(:, 2));
    stats.max_reach = max(r);
    stats.mean_manipulability = mean(manip);
    stats.max_manipulability = max(manip);

    if nargout == 0
        fprintf('Workspace Monte Carlo (%d samples): max radial reach = %.3f m, mean w = %.4f\n', ...
            numSamples, stats.max_reach, stats.mean_manipulability);
    end

    if doPlot
        figure('Name', 'Puma 560 Reachable Workspace', 'NumberTitle', 'off');
        scatter3(pts(:,1), pts(:,2), pts(:,3), 14, manip, 'filled');
        colorbar; grid on; axis equal;
        xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
        title('Puma 560 Workspace Colored by Yoshikawa Manipulability w');
    end
end
