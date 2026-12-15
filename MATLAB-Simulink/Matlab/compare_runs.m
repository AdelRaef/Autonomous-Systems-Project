function T = compare_runs(task, out_simscape, R_gazebo)
% COMPARE_RUNS  MATLAB vs Gazebo comparison plots for the report.
%
%   T = compare_runs(2)                    % Gazebo (Python) vs MATLAB simple plant
%   T = compare_runs(2, out)               % + your Simscape run (out from Simulink)
%   T = compare_runs(2, out, R)            % + gazebo_drive run (MATLAB driving Gazebo)
%   T = compare_runs(2, [], R)             % skip Simscape
%
% Curves:
%   Gazebo + Python  - team's validated run (validation/*_nominal_1.csv)
%   MATLAB model     - mission_step on amr_plant (sim_mission)
%   Simscape         - Chassis3 run, from out.pose_log
%   Gazebo + MATLAB  - gazebo_drive: mission_step driving the Gazebo robot
% All in the MATLAB track frame (x along course, right-lane centre y = 0),
% time 0 = the moment the robot starts moving.

if nargin < 1, task = 2; end
if nargin < 2, out_simscape = []; end
if nargin < 3, R_gazebo = []; end
[~, c] = amr_params;  c.task = task;
runs = {};

% ---- 1) Gazebo + Python controller (team validation data)
here = fileparts(mfilename('fullpath'));
csv  = fullfile(here, '..', '..', 'Simulation', 'ros_integration', 'validation', ...
    sprintf('task%d_adaptive_0.77_trigger_1.10_final_validation_nominal_1.csv', task));
G = readtable(csv);
y_off = 0.2*(task == 2);                   % Gazebo right lane is y = -0.2 in Task 2
runs{end+1} = make_run('Gazebo + Python', G.sim_time_s, G.true_x_m, ...
    G.true_y_m + y_off, G.measured_speed_m_s, G.range_m, G.measured_peak_rpm);

% ---- 2) MATLAB controller on the simple dynamic model
S = sim_mission(task, false);
L = S.log;
runs{end+1} = make_run('MATLAB model', L.t, L.X, L.Y, [], L.d, L.wheel_rpm);

% ---- 3) Simscape (Chassis3)
if ~isempty(out_simscape)
    v = out_simscape.pose_log.signals.values;
    if ndims(v) == 3, v = squeeze(v)'; end
    t = out_simscape.pose_log.time;
    d = [];
    if any(strcmp(out_simscape.who, 'd_log'))      % optional To Workspace on d
        [td, dv] = read_log(out_simscape.d_log);
        [td, iu] = unique(td);
        d = interp1(td, dv(iu), t, 'previous', 'extrap');
    end
    runs{end+1} = make_run('Simscape', t, v(:,1), v(:,2), [], d, []);
end

% ---- 4) MATLAB controller driving Gazebo
if ~isempty(R_gazebo)
    L = R_gazebo.log;
    runs{end+1} = make_run('Gazebo + MATLAB', L.t, L.X, L.Y, [], L.d, []);
end

% ---------------- plots ----------------
cols = lines(numel(runs));
figure('Name', sprintf('Task %d: MATLAB vs Gazebo', task), 'Color', 'w', ...
       'Position', [80 80 1100 800]);
tiledlayout(3, 1, 'TileSpacing', 'compact');

% Path
nexttile; hold on; box on; grid on
tapes = [-0.2 0.2] + [0 0];
if task == 2, tapes = [-0.2 0.2 0.6]; end
for yt = tapes, plot([0 10], [yt yt], 'k-', 'LineWidth', 2, 'HandleVisibility', 'off'); end
if task == 2
    for k = 1:size(c.obs, 1)
        rectangle('Position', [c.obs(k,1), c.obs(k,2) - c.obs_size(2)/2, c.obs_size], ...
                  'FaceColor', [1 0.5 0], 'EdgeColor', 'none');
    end
end
for i = 1:numel(runs)
    plot(runs{i}.x, runs{i}.y, 'Color', cols(i,:), 'LineWidth', 1.5, 'DisplayName', runs{i}.name);
end
xlabel('x along course [m]'); ylabel('y [m]'); title('Path (rear axle)');
legend('Location', 'best'); xlim([0 10.3]); ylim([min(tapes)-0.1, max(tapes)+0.1]);

% Speed
nexttile; hold on; box on; grid on
for i = 1:numel(runs)
    plot(runs{i}.t, runs{i}.v, 'Color', cols(i,:), 'LineWidth', 1.3, 'DisplayName', runs{i}.name);
end
xlabel('time since start [s]'); ylabel('speed [m/s]'); title('Forward speed');
legend('Location', 'best');

% Obstacle range (Task 2) or lateral error (Task 1)
nexttile; hold on; box on; grid on
if task == 2
    for i = 1:numel(runs)
        if ~isempty(runs{i}.d)
            dd = runs{i}.d;  dd(~isfinite(dd)) = NaN;
            plot(runs{i}.t, dd, 'Color', cols(i,:), 'LineWidth', 1.3, 'DisplayName', runs{i}.name);
        end
    end
    yline(c.g.switch_distance, 'k--', 'lane-change trigger 1.10 m', 'HandleVisibility', 'off');
    ylabel('ToF range [m]'); title('Front distance sensor');
else
    for i = 1:numel(runs)
        plot(runs{i}.t, 100*runs{i}.y, 'Color', cols(i,:), 'LineWidth', 1.3, 'DisplayName', runs{i}.name);
    end
    ylabel('lateral offset [cm]'); title('Distance from lane centre');
end
xlabel('time since start [s]'); legend('Location', 'best');

% ---------------- summary table ----------------
n = numel(runs);
Name = strings(n,1); Time_s = nan(n,1); Final_x_m = nan(n,1); Final_y_cm = nan(n,1);
Peak_speed = nan(n,1); Peak_rpm = nan(n,1); Max_offset_cm = nan(n,1);
for i = 1:n
    r = runs{i};
    Name(i) = r.name;
    Time_s(i) = r.t_stop;
    Final_x_m(i) = r.x(end);
    Final_y_cm(i) = 100*r.y(end);
    Peak_speed(i) = max(r.v);
    if ~isempty(r.rpm), Peak_rpm(i) = max(r.rpm); end
    % worst distance from the nearest lane centre while lane-keeping
    if task == 1
        off = abs(r.y);
    else
        off = min(abs(r.y), abs(r.y - 0.4));
        off(abs(r.y - 0.2) < 0.15) = NaN;          % ignore the lane-change crossings
    end
    Max_offset_cm(i) = 100*max(off, [], 'omitnan');
end
T = table(Name, Time_s, Final_x_m, Final_y_cm, Peak_speed, Peak_rpm, Max_offset_cm);
disp(T)
end

% =====================================================================
function [t, v] = read_log(L)
% To Workspace data in any save format: timeseries, structure with time, array
if isa(L, 'timeseries')
    t = L.Time;  v = squeeze(L.Data);
elseif isstruct(L)
    t = L.time;  v = squeeze(L.signals.values);
else
    t = (0:numel(L)-1)'*0.02;  v = L;
end
t = t(:);  v = v(:);
end

function r = make_run(name, t, x, y, v, d, rpm)
t = t(:); x = x(:); y = y(:);
if isempty(v) && numel(t) > 2 && max(diff(t)) > 5*median(diff(t))
    % variable-step log (Simscape): resample to a uniform 0.01 s grid first
    [t, iu] = unique(t);  x = x(iu);  y = y(iu);
    tu = (t(1):0.01:t(end))';
    if ~isempty(d), d = d(:); d = interp1(t, d(iu), tu, 'previous'); end
    x = interp1(t, x, tu);  y = interp1(t, y, tu);  t = tu;
end
i0 = find(x > x(1) + 0.005, 1);                    % starts moving
if isempty(i0), i0 = 1; end
i0 = max(i0 - 1, 1);
t0 = t(i0);
ist = find(abs(x - x(end)) < 1e-3, 1);             % reaches its final position
r.name = string(name);
r.t = t - t0;  r.x = x;  r.y = y;
if isempty(v)                                      % speed from the path
    ds = hypot(gradient(x), gradient(y));
    v  = ds ./ max(gradient(t), eps);
    v  = movmean(v, max(1, round(0.1/median(diff(t)))));
end
r.v = v(:);
r.d = d(:);  r.rpm = rpm(:);
r.t_stop = t(ist) - t0;
end
