clear; clc; close all;

% Slowdown factor (increase this to make it slower)
slowdown_factor = 1;

%% TRAJECTORY 

% Load the kinematics exported from the IMU processing script
load('Results/tracked_kinematics.mat'); % Loads Q1, Q2, t, a1, a2, task_name
fprintf('Loaded real IMU tracking data for task: %s\n', task_name);

% Compute forward kinematics for ALL modes
[P1, P2, R01, R12, R02] = planar_arm_2dof_fk(a1, a2, Q1, Q2);

% Extract P_traj from the final end-effector position if using tracked or joint modes
P_traj = P2(1:2, :); % Extract X and Y rows from the end-effector position

%% PLOT TRAJECTORIES

figure('Name', 'Trajectory Plots', 'Color', 'w');

% Joint (in degrees)
subplot(2,1,1);
plot(t, rad2deg(Q1), 'r', 'LineWidth', 2); hold on;
plot(t, rad2deg(Q2), 'g', 'LineWidth', 2);
xlabel('Time [s]');
ylabel('Joint Angles [degrees]');
title('Joint Space Trajectories (tracked mode)');
legend('Q1 (Shoulder)', 'Q2 (Elbow)', 'Location', 'best');
grid on;

% Cartesian
subplot(2,1,2);
plot(t, P_traj(1,:), 'b', 'LineWidth', 2); hold on;
plot(t, P_traj(2,:), 'm', 'LineWidth', 2);
xlabel('Time [s]');
ylabel('Cartesian Position [m]');
title('Cartesian Space Trajectories (tracked mode)');
legend('X Position', 'Y Position', 'Location', 'best');
grid on;


%% ANIMATION 

% Length of arrows in FoR
scale = 0.3; 

figure('Name', 'Planar Arm Animation', 'Color', 'w');
hold on; grid on; axis equal;
xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');

%%%%%%%%%%% ARM %%%%%%%%%%% 
hLink1 = plot3([0, 0], [0, 0], [0, 0], 'c-o', 'LineWidth', 3, 'MarkerSize', 4);
hLink2 = plot3([0, 0], [0, 0], [0, 0], 'g-o', 'LineWidth', 3, 'MarkerSize', 4);
hTrace = animatedline('Color', 'k', 'LineStyle', ':', 'LineWidth', 1);

%%%%%%%%%%% FRAMES OF REFERENCE %%%%%%%%%%% 
quiver3(0,0,0, 1*scale, 0, 0, 'r', 'LineWidth', 2); 
quiver3(0,0,0, 0, 1*scale, 0, 'b', 'LineWidth', 2);

hX1 = quiver3(0,0,0, 0,0,0, 'r', 'LineWidth', 1.5, 'AutoScale', 'off');
hY1 = quiver3(0,0,0, 0,0,0, 'b', 'LineWidth', 1.5, 'AutoScale', 'off');
hX2 = quiver3(0,0,0, 0,0,0, 'r', 'LineWidth', 1.5, 'AutoScale', 'off');
hY2 = quiver3(0,0,0, 0,0,0, 'b', 'LineWidth', 1.5, 'AutoScale', 'off');

limit = a1 + a2 + 0.2;
xlim([-limit, limit]); ylim([-limit, limit]);
view(0, 90);

% Determine dynamic dt for pause based on actual time vector
if length(t) > 1
    dt_anim = t(2) - t(1);
else
    dt_anim = 0.01;
end

for i = 1:length(t)
    % Update links
    set(hLink1, 'XData', [0, P1(1,i)], 'YData', [0, P1(2,i)], 'ZData', [0, P1(3,i)]);
    set(hLink2, 'XData', [P1(1,i), P2(1,i)], 'YData', [P1(2,i), P2(2,i)], 'ZData', [P1(3,i), P2(3,i)]);
    
    addpoints(hTrace, P2(1,i), P2(2,i), P2(3,i));

    % Update upper arm FoR
    set(hX1, 'XData', P1(1,i), 'YData', P1(2,i), 'ZData', P1(3,i), 'UData', R01(1,1,i)*scale, 'VData', R01(2,1,i)*scale, 'WData', R01(3,1,i)*scale);
    set(hY1, 'XData', P1(1,i), 'YData', P1(2,i), 'ZData', P1(3,i), 'UData', R01(1,2,i)*scale, 'VData', R01(2,2,i)*scale, 'WData', R01(3,2,i)*scale);

    % Update forearm FoR
    set(hX2, 'XData', P2(1,i), 'YData', P2(2,i), 'ZData', P2(3,i), 'UData', R02(1,1,i)*scale, 'VData', R02(2,1,i)*scale, 'WData', R02(3,1,i)*scale);
    set(hY2, 'XData', P2(1,i), 'YData', P2(2,i), 'ZData', P2(3,i), 'UData', R02(1,2,i)*scale, 'VData', R02(2,2,i)*scale, 'WData', R02(3,2,i)*scale);
    
    drawnow;
    pause(dt_anim * slowdown_factor);
end