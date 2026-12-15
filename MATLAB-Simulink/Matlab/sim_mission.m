function R = sim_mission(task, show)
% SIM_MISSION  Quick check of mission_step on the simple dynamic plant
% (amr_plant.m), without Simulink.  Same controller and settings as the
% Simscape model and gazebo_drive.
%
%   R = sim_mission(1);   R = sim_mission(2);
%   R = sim_mission(2, false)   % no plot

if nargin < 1, task = 2; end
if nargin < 2, show = true; end
[p, c] = amr_params;
c.task = task;

z  = c.z0;  ms = c.ls0;  ss = c.cs0;
nC = round(c.dt_ctrl/c.dt);              % plant steps per control step
N  = round(c.T_end/c.dt_ctrl);
L  = nan(N, 9);
names = {'cruise','lane change','recenter','finish','finished','blocked'};
mode_prev = 0;
for k = 1:N
    t = (k-1)*c.dt_ctrl;
    [cmd, ms, ss, d, info] = mission_step(z(1:3), ms, ss, p, c);
    L(k, :) = [t, z(1:3)', d, info(2), info(1), cmd(1), info(4)];
    if info(1) ~= mode_prev && show
        fprintf('  t = %5.2f s  x = %5.2f m  y = %+.3f  -> %s\n', t, z(1), z(2), names{info(1)+1});
    end
    mode_prev = info(1);
    if info(1) >= 4 && abs(z(4)) < 1e-3, break, end
    for j = 1:nC                         % RK4 on the plant
        k1 = amr_plant(z, cmd, p);
        k2 = amr_plant(z + c.dt/2*k1, cmd, p);
        k3 = amr_plant(z + c.dt/2*k2, cmd, p);
        k4 = amr_plant(z + c.dt*k3, cmd, p);
        z  = z + c.dt/6*(k1 + 2*k2 + 2*k3 + k4);
    end
end
L = L(1:k, :);
t_move = L(find(L(:,8) > 0, 1), 1);
t_fin  = L(find(L(:,7) == 4, 1), 1);
fprintf('Task %d: %s, time %.2f s, final x = %.3f, y = %+.3f, peak wheel %.0f rpm, peak v %.2f m/s\n', ...
        task, names{L(end,7)+1}, t_fin - t_move, L(end,2), L(end,3), max(L(:,9)), max(L(:,8)));
if show
    R = check_lane(L(:,1), L(:,2:4), p, c);
else
    R = struct();
end
R.log = array2table(L, 'VariableNames', ...
    {'t','X','Y','theta','d','lane_state','mode','v_cmd','wheel_rpm'});
R.time = t_fin - t_move;
end
