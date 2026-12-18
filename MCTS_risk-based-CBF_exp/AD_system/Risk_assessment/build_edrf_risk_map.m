function [x_grid, y_grid, risk_map] = build_edrf_risk_map(ego_x, predicted_x, predicted_y)
%BUILD_EDRF_RISK_MAP Build a normalized Cartesian EDRF from predicted paths.
% Each column in predicted_x and predicted_y represents one obstacle.

q = 0.0005;
b = 0.05;
c = 0.5;
% As in the DP risk map, the average path curvature is assumed to be zero.
x_axis = linspace(ego_x - 10, ego_x + 120, 150);
y_axis = linspace(-10, 10, 60);
[x_grid, y_grid] = meshgrid(x_axis, y_axis);
risk_map = zeros(size(x_grid));

for obstacle = 1:size(predicted_x, 2)
    x = predicted_x(:, obstacle);
    y = predicted_y(:, obstacle);
    if all(x == 0 & y == 0) || any(~isfinite(x) | ~isfinite(y))
        continue
    end

    s = [0; cumsum(hypot(diff(x), diff(y)))];
    amplitude = q * (s - s(end)).^2;
    sigma = b * s + c;

    distance_squared = inf(size(x_grid));
    nearest = ones(size(x_grid));
    for point = 1:numel(x)
        candidate = (x_grid - x(point)).^2 + (y_grid - y(point)).^2;
        closer = candidate < distance_squared;
        distance_squared(closer) = candidate(closer);
        nearest(closer) = point;
    end

    risk_map = risk_map + amplitude(nearest) .* ...
        exp(-distance_squared ./ (2 * sigma(nearest).^2));
end

peak_risk = max(risk_map(:));
if peak_risk > 1e-9
    risk_map = risk_map ./ peak_risk;
end
end
