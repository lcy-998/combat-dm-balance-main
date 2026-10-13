function results = identify_wheel_motor(csvFile)
% Identify left/right wheel-drive mechanical parameters from an Ozone CSV.
% Required columns: time_ms, lwt_applied_nm, rwt_applied_nm,
% left_omega_rad_s, right_omega_rad_s.

if nargin < 1 || strlength(string(csvFile)) == 0
    [fileName, folderName] = uigetfile('*.csv', 'Select Ozone wheel ID export');
    if isequal(fileName, 0)
        error('No Ozone CSV file selected.');
    end
    csvFile = fullfile(folderName, fileName);
end

data = readtable(csvFile);
required = {'state', 'time_ms', 'lwt_applied_nm', 'rwt_applied_nm', ...
            'left_omega_rad_s', 'right_omega_rad_s'};
missing = required(~ismember(required, data.Properties.VariableNames));
if ~isempty(missing)
    error('CSV is missing required column(s): %s', strjoin(missing, ', '));
end

t = double(data.time_ms(:)) * 1e-3;
uLeft = double(data.lwt_applied_nm(:));
uRight = double(data.rwt_applied_nm(:));
wLeft = double(data.left_omega_rad_s(:));
wRight = double(data.right_omega_rad_s(:));
valid = isfinite(t) & isfinite(uLeft) & isfinite(uRight) & ...
        isfinite(wLeft) & isfinite(wRight);
valid = valid & double(data.state(:)) == 1;
t = t(valid); uLeft = uLeft(valid); uRight = uRight(valid);
wLeft = wLeft(valid); wRight = wRight(valid);
if numel(t) < 100
    error('Need at least 100 valid samples; found %d.', numel(t));
end
[t, uniqueIndex] = unique(t, 'stable');
uLeft = uLeft(uniqueIndex); uRight = uRight(uniqueIndex);
wLeft = wLeft(uniqueIndex); wRight = wRight(uniqueIndex);
if any(diff(t) <= 0)
    error('Ozone timestamps must be strictly increasing.');
end

dt = median(diff(t));
if abs(dt - 0.001) > 0.00025
    warning('Median sample interval is %.3f ms, expected about 1 ms.', dt * 1e3);
end
delayGridMs = 0:1:4;
left = fitWheel(t, uLeft, wLeft, delayGridMs);
right = fitWheel(t, uRight, wRight, delayGridMs);

results = table([left.J; right.J], [left.B; right.B], ...
    [left.Tc; right.Tc], [left.delayMs; right.delayMs], ...
    [left.rmse; right.rmse], 'VariableNames', ...
    {'J_equiv', 'B_equiv', 'Tc_equiv', 'Delay_ms', 'Speed_RMSE_rad_s'}, ...
    'RowNames', {'Left', 'Right'});
disp(results);

fig = figure('Name', 'Wheel motor identification', 'Color', 'w');
tiledlayout(fig, 2, 2, 'TileSpacing', 'compact');

nexttile;
plot(t, uLeft, 'b-', t, uRight, 'r-');
grid on; xlabel('Time (s)'); ylabel('Applied torque command (N m)');
title('PRBS input'); legend('Left', 'Right', 'Location', 'best');

nexttile;
plot(t, wLeft, 'b-', t, left.speedFit, 'b--', ...
     t, wRight, 'r-', t, right.speedFit, 'r--');
grid on; xlabel('Time (s)'); ylabel('Wheel speed (rad/s)');
title('Measured and fitted speed');
legend('Left measured', 'Left fitted', 'Right measured', ...
       'Right fitted', 'Location', 'best');

nexttile;
plot(t, wLeft - left.speedFit, 'b-', t, wRight - right.speedFit, 'r-');
grid on; xlabel('Time (s)'); ylabel('Speed residual (rad/s)');
title('Fit residual'); legend('Left', 'Right', 'Location', 'best');

nexttile;
plot(delayGridMs, left.loss, 'bo-', delayGridMs, right.loss, 'ro-');
grid on; xticks(delayGridMs); xlabel('Candidate input delay (ms)');
ylabel('Normalized acceleration-fit SSE'); title('Delay search');
legend('Left', 'Right', 'Location', 'best');

outFolder = fileparts(char(csvFile));
if isempty(outFolder), outFolder = pwd; end
exportgraphics(fig, fullfile(outFolder, 'wheel_motor_identification_results.png'));
writetable(results, fullfile(outFolder, 'wheel_motor_identification_parameters.csv'), ...
    'WriteRowNames', true);
end

function fit = fitWheel(t, u, omega, delayGridMs)
n = numel(t);
omegaSmooth = movmean(omega, 5, 'Endpoints', 'shrink');
alpha = gradient(omegaSmooth, t);
loss = inf(size(delayGridMs));
thetaByDelay = nan(numel(delayGridMs), 3);

for i = 1:numel(delayGridMs)
    lag = round(delayGridMs(i) * 1e-3 / median(diff(t)));
    uDelayed = [zeros(lag, 1); u(1:n-lag)];
    first = max(4, lag + 4);
    last = n - 3;
    rows = first:last;
    X = [alpha(rows), omegaSmooth(rows), sign(omegaSmooth(rows))];
    y = uDelayed(rows);
    theta = X \ y;
    residual = y - X * theta;
    loss(i) = sum(residual.^2) / max(sum((y - mean(y)).^2), eps);
    if ~isfinite(theta(1)) || theta(1) <= 0
        loss(i) = inf;
        continue;
    end
    thetaByDelay(i, :) = theta(:)';
end

[~, best] = min(loss);
if ~isfinite(loss(best))
    error('No positive-inertia fit found across the configured delay range.');
end
theta = thetaByDelay(best, :);
J = theta(1); B = theta(2); Tc = theta(3);
lag = round(delayGridMs(best) * 1e-3 / median(diff(t)));
uDelayed = [zeros(lag, 1); u(1:n-lag)];
speedFit = zeros(n, 1);
speedFit(1) = omega(1);
for k = 2:n
    friction = B * speedFit(k-1) + Tc * sign(speedFit(k-1));
    speedFit(k) = speedFit(k-1) + (t(k)-t(k-1)) * ...
        (uDelayed(k-1) - friction) / J;
end

fit.J = J;
fit.B = B;
fit.Tc = Tc;
fit.delayMs = delayGridMs(best);
fit.loss = loss;
fit.speedFit = speedFit;
fit.rmse = sqrt(mean((omega - speedFit).^2));
end
