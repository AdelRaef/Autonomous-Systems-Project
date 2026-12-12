function [ls_new, lane_state] = lane_logic(pose, d_us, ls, c)
% LANE_LOGIC  Obstacle-triggered lane switching (Task 2).
%   ls = [y_from; y_to; x_start; changing]  memory, fed back through a
%        Unit Delay in Simulink (no persistent variables).
%   lane_state: 0 keep right, 1 change to left, 2 keep left, 3 change to right
% The lane change is started ONLY by the sensor reading d_us < d_thresh,
% never by a hard-coded x position (spec Section 4.2).
X = pose(1);
ls_new = ls;
if ls(4) > 0.5                              % a change is in progress
    if X >= ls(3) + c.Lc                    % finished
        ls_new(1) = ls(2);
        ls_new(4) = 0;
    end
elseif c.task == 2 && d_us < c.d_thresh     % obstacle ahead in my lane
    ls_new(1) = ls(2);                      % from the current lane
    if abs(ls(2) - c.y_right) < 1e-6
        ls_new(2) = c.y_left;
    else
        ls_new(2) = c.y_right;
    end
    ls_new(3) = X;
    ls_new(4) = 1;
end

if ls_new(4) > 0.5                          % changing
    if ls_new(2) > ls_new(1), lane_state = 1; else, lane_state = 3; end
else                                        % keeping a lane
    if abs(ls_new(2) - c.y_left) < 1e-6, lane_state = 2; else, lane_state = 0; end
end
end
