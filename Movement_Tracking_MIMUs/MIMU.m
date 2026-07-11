clear; clc; close all;

%% Parameters

fs = 120;  % Sampling frequency (Hz)
dt = 1/fs; % Sampling period (s)

% ARM PARAMETERS
a1 = 1;  
a2 = 0.8;

%% Gyroscope Calibration (Compute Bias)
% To minimize angular drift from integration error, we compute the constant
% offset (bias) of the gyroscopes. This calibration is done while the sensors
% are completely stationary (trial 16). The mean of the stationary signal is
% subtracted from the movement data.

% Load stationary calibration data for forearm and upper arm sensors
foreArm  = readtable("IMU - Group 2/MT_01210D76_016-000_10B4157C.csv", 'VariableNamingRule', 'preserve');
upperArm = readtable("IMU - Group 2/MT_01210D76_016-000_10B415B5.csv", 'VariableNamingRule', 'preserve');

% Calculate the average angular velocity (bias) across all three axes (X, Y, Z)
FArm_gyro_bias = mean(foreArm{:, {'Gyr_X', 'Gyr_Y', 'Gyr_Z'}}, 1);
UArm_gyro_bias = mean(upperArm{:, {'Gyr_X', 'Gyr_Y', 'Gyr_Z'}}, 1);

clear foreArm upperArm

%% Anatomical Calibration (T-Pose)
% During the T-pose (trial 0), we find the sensor-to-body segment alignment. 
% Assuming the segment frames align with the global frame (R_BG0 = identity),
% we compute the sensor orientation in the global frame using accelerometer (gravity)
% and magnetometer (magnetic north) data, then define the calibration quaternions.

% Load T-pose calibration data
foreArm  = readtable("IMU - Group 2/MT_01210D76_000-000_10B4157C.csv", "VariableNamingRule", "preserve");
upperArm = readtable("IMU - Group 2/MT_01210D76_000-000_10B415B5.csv", "VariableNamingRule", "preserve");

% Rotation matrix to express body in base frame (during T-Pose)
R_BG0 = [1, 0, 0; 0, 1, 0; 0, 0, 1];

%%%%%% Upper arm MIMU in ENU frame %%%%%%
% Compute average of acceleration and magnetic vectors during T-pose
UArm_acc0 = mean(upperArm{:, {'Acc_X', 'Acc_Y', 'Acc_Z'}}, 1); 
UArm_mag0 = mean(upperArm{:, {'Mag_X', 'Mag_Y', 'Mag_Z'}}, 1); 

% Z-axis (UP) from the accelerometer
Z_up = UArm_acc0 / norm(UArm_acc0);
% X-axis (East) is perpendicular to magnetic north and Z-up
X_east = cross(UArm_mag0, Z_up); X_east = X_east / norm(X_east);
% Y-axis (True North) is the cross-product btn UP and EAST to ensure
% orthogonality
Y_north = cross(Z_up, X_east);

% Sensor-to-Global ENU rotation matrix
R_SG_UArm = [X_east; Y_north; Z_up];

% Compute the calibration rotation matrix (Sensor-to-Body frame R_SB)
R_SB_UArm = R_BG0' * R_SG_UArm;
% Convert R_SB to a quaternion
q_SB_UArm = quat_from_rotmat(R_SB_UArm);

%%%%%% Forearm Orientation %%%%%%
% Repeat the same Sensor-to-Global construction for the forearm segment
FArm_acc0 = mean(foreArm{:, {'Acc_X', 'Acc_Y', 'Acc_Z'}}, 1); 
FArm_mag0 = mean(foreArm{:, {'Mag_X', 'Mag_Y', 'Mag_Z'}}, 1); 

Z_up = FArm_acc0 / norm(FArm_acc0); 
X_east = cross(FArm_mag0, Z_up); X_east = X_east / norm(X_east);
Y_north = cross(Z_up, X_east);

R_SG_FArm = [X_east; Y_north; Z_up];
R_SB_FArm = R_BG0' * R_SG_FArm;
q_SB_FArm = quat_from_rotmat(R_SB_FArm);

clear foreArm upperArm

%% Batch Process Movements Loop
% Loop through all 15 movement trials (Left, Center, and Right reaching movements).
% For each trial, we integrate gyroscopes to find segment orientation, extract 
% planar joint angles, and run forward kinematics to get hand trajectories in the XY plane.

num_trials = 15;
% Pre-allocate results structure to store kinematic data for all trials
results = struct('task', {}, 'theta_shoulder', {}, 'theta_elbow', {}, 'P1_mov', {}, 'P2_mov', {}, 'R01_mov', {}, 'R02_mov', {}, 'N', {});
disp('Processing IMU movement trials...');

for trial = 1:num_trials
    % Classify task condition based on file number
    if trial <= 5
        task_name = 'Right';
    elseif trial <= 10
        task_name = 'Center';
    else
        task_name = 'Left';
    end
    
    % Read movement CSV files dynamically
    foreArm  = readtable(sprintf("IMU - Group 2/MT_01210D76_%03d-000_10B4157C.csv", trial), "VariableNamingRule", "preserve");
    upperArm = readtable(sprintf("IMU - Group 2/MT_01210D76_%03d-000_10B415B5.csv", trial), "VariableNamingRule", "preserve");
    N = length(foreArm.Gyr_X);
    
    % Subtract calibration gyro bias to limit integration drift
    UArm_gyr = [upperArm.Gyr_X, upperArm.Gyr_Y, upperArm.Gyr_Z] - UArm_gyro_bias;
    FArm_gyr = [foreArm.Gyr_X,  foreArm.Gyr_Y,  foreArm.Gyr_Z]  - FArm_gyro_bias;
    
    % Initialize orientation and tracking arrays
    q_SG_UArm_mov = zeros(N, 4); q_SG_FArm_mov = zeros(N, 4);  % IMU wrt Global
    q_BG_UArm_mov = zeros(N, 4); q_BG_FArm_mov = zeros(N, 4);  % Body wrt Global
    theta_shoulder = zeros(N, 1); theta_elbow = zeros(N, 1);   % Shoulder and Elbow angles
    
    %%%%%% Initial Frame 1 Alignment (k = 1) %%%%%%
    % Use accelerometer and magnetometer at sample 1 to orient sensors in global (ENU) frame
    % Upper arm
    Z_up_U1 = [upperArm.Acc_X(1), upperArm.Acc_Y(1), upperArm.Acc_Z(1)]; Z_up_U1 = Z_up_U1 / norm(Z_up_U1);
    X_east_U1 = cross([upperArm.Mag_X(1), upperArm.Mag_Y(1), upperArm.Mag_Z(1)], Z_up_U1); X_east_U1 = X_east_U1 / norm(X_east_U1);
    R_SG_U1 = [X_east_U1; cross(Z_up_U1, X_east_U1); Z_up_U1];
    q_SG_UArm_mov(1,:) = quat_from_rotmat(R_SG_U1);
    
    % Forearm
    Z_up_F1 = [foreArm.Acc_X(1), foreArm.Acc_Y(1), foreArm.Acc_Z(1)]; Z_up_F1 = Z_up_F1 / norm(Z_up_F1);
    X_east_F1 = cross([foreArm.Mag_X(1), foreArm.Mag_Y(1), foreArm.Mag_Z(1)], Z_up_F1); X_east_F1 = X_east_F1 / norm(X_east_F1);
    R_SG_F1 = [X_east_F1; cross(Z_up_F1, X_east_F1); Z_up_F1];
    q_SG_FArm_mov(1,:) = quat_from_rotmat(R_SG_F1);
    
    % Compute the body segment orientations: q_BG = q_SG * conj(q_SB)
    q_BG_UArm_mov(1,:) = quat_mult(q_SG_UArm_mov(1,:), quat_conjugate(q_SB_UArm));
    q_BG_FArm_mov(1,:) = quat_mult(q_SG_FArm_mov(1,:), quat_conjugate(q_SB_FArm));
    
    % Initial shoulder and elbow angles
    theta_shoulder(1) = angles_from_quat(q_BG_UArm_mov(1,:));
    % Relative orientation of forearm frame with respect to upper arm: q_FU = conj(q_BG_UArm) * q_BG_FArm
    q_FU_init = quat_mult(quat_conjugate(q_BG_UArm_mov(1,:)), q_BG_FArm_mov(1,:));
    theta_elbow(1) = angles_from_quat(q_FU_init);
    
    %%%%%% Quaternion Integration Loop %%%%%%
    for k = 1:N-1
        % Compute IMUs orientations wrt to the global frame, integrate
        % angular velocity
        q_SG_UArm_mov(k+1,:) = integration_step(q_SG_UArm_mov(k,:), UArm_gyr(k,:), dt);
        q_SG_FArm_mov(k+1,:) = integration_step(q_SG_FArm_mov(k,:), FArm_gyr(k,:), dt);
        
        % Compute body orientations wrt the global frame
        q_BG_UArm_mov(k+1,:) = quat_mult(q_SG_UArm_mov(k+1,:), quat_conjugate(q_SB_UArm));
        q_BG_FArm_mov(k+1,:) = quat_mult(q_SG_FArm_mov(k+1,:), quat_conjugate(q_SB_FArm));
        
        % Compute shoulder and elbow angles
        theta_shoulder(k+1) = angles_from_quat(q_BG_UArm_mov(k+1,:));
        q_FU_loop = quat_mult(quat_conjugate(q_BG_UArm_mov(k+1,:)), q_BG_FArm_mov(k+1,:));
        theta_elbow(k+1) = angles_from_quat(q_FU_loop);
    end
    
    % Run Forward Kinematics to reconstruct segment and hand positions in
    % Cartesian space
    [P1_mov, P2_mov, R01_mov, R12_mov, R02_mov] = planar_arm_2dof_fk(a1, a2, deg2rad(theta_shoulder)', deg2rad(theta_elbow)');
    
    % Save all trial metrics to the structured results package
    results(trial).task = task_name;
    results(trial).theta_shoulder = theta_shoulder;
    results(trial).theta_elbow = theta_elbow;
    results(trial).P1_mov = P1_mov;
    results(trial).P2_mov = P2_mov;
    results(trial).R01_mov = R01_mov;
    results(trial).R02_mov = R02_mov;
    results(trial).N = N;
end
disp('Processing complete!');

%% Visualization
% Generate comparison plots for Left, Center, and Right movements.

task_list = {'Left', 'Center', 'Right'};
trial_groups = {11:15, 6:10, 1:5}; % Indices mapping to the three reaching tasks
panel_colors = {[0.85, 0.15, 0.15], [0.15, 0.65, 0.15], [0.15, 0.15, 0.85]}; % Red, Green, Blue

%%%%%% Figure I: Joint Angles Profiles over Time %%%%
figure('Name', 'Joint Angle Time-Series Profiles', 'Color', 'w', 'Position', [100, 100, 1200, 450]);
tl_angles = tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'normal');
title(tl_angles, 'Joint Angle Trajectories Across Task Conditions', 'FontSize', 14, 'FontWeight', 'bold');

for i = 1:3
    nexttile(tl_angles); hold on; grid on;
    indices = trial_groups{i};
    
    for t_idx = indices
        t_vec = (0:results(t_idx).N-1) * dt;
        % Plot upper arm (shoulder) and forearm (elbow) joint angles over time
        p_sh = plot(t_vec, results(t_idx).theta_shoulder, 'Color', panel_colors{i}, 'LineWidth', 1.2);
        p_el = plot(t_vec, results(t_idx).theta_elbow, '--', 'Color', panel_colors{i} * 0.6, 'LineWidth', 1.2);
    end
    
    title(sprintf('%s Target Reaches', task_list{i}));
    xlabel('Time [s]'); ylabel('Angle [deg]');
    xlim([0, inf]);
    if i == 1
        legend([p_sh, p_el], '\theta_{shoulder}', '\theta_{elbow}', 'Location', 'southwest');
    end
end
saveas(gcf, 'Results/joint_angle_profiles.png');

%%%%%% Figure II: Cartesian Coordinates Workspace Trajectories %%%%%%
figure('Name', 'Spatial Hand Trajectories', 'Color', 'w', 'Position', [150, 150, 1200, 450]);
tl_space = tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'normal');
title(tl_space, 'End-Effector (Hand) Movement Trajectories in XY Plane', 'FontSize', 14, 'FontWeight', 'bold');

for i = 1:3
    nexttile(tl_space); hold on; grid on; axis equal;
    indices = trial_groups{i};
    
    for t_idx = indices
        % Plot hand positions reconstructed by the corrected forward kinematics function
        plot(results(t_idx).P2_mov(1,:), results(t_idx).P2_mov(2,:), 'Color', panel_colors{i}, 'LineWidth', 1.5);
    end
    
    % Draw a square representing the base/shoulder pivot position at coordinates (0, 0)
    plot(0, 0, 'ks', 'MarkerFaceColor', 'k', 'MarkerSize', 6);
    
    title(sprintf('%s Path Workspace', task_list{i}));
    xlabel('X Coordinate [m]'); ylabel('Y Coordinate [m]');
    xlim([-0.5, 1.5]); ylim([-0.5, 1.8]); % Uniform bounding limits for comparison
end
saveas(gcf, 'Results/spatial_hand_trajectories.png');

%% Kinematics Export 
% Export a trial (Trial 12: Left Reach) to a .mat file to be read by the 
% animation script for demonstration.
trial_to_export = 12; 
export_data = results(trial_to_export);
Q1 = deg2rad(export_data.theta_shoulder)';
Q2 = deg2rad(export_data.theta_elbow)';
t  = (0:export_data.N-1) * dt;
task_name = export_data.task;
save('Results/tracked_kinematics.mat', 'Q1', 'Q2', 't', 'a1', 'a2', 'task_name');
fprintf('Exported %s trial to Results/tracked_kinematics.mat\n', task_name);

%% Local functions

function q_next = integration_step(q_curr, omega, dt)
    % INTEGRATION_STEP implements numerical quaternion integration.
    % Updates current orientation using angular velocity (omega):
    % q_next = q_curr * exp(omega * dt / 2)
    
    norm_w = norm(omega);
    
    if norm_w > 1e-9 % Prevent division by zero if stationary
        phi = norm_w * dt;
        dq = [cos(phi/2), (omega/norm_w) * sin(phi/2)];
    else
        dq = [1, 0, 0, 0]; % Identity quaternion (no rotation change)
    end
    
    % Compute the Hamilton product and normalize to prevent numerical growth
    q_raw = quat_mult(q_curr, dq);
    q_next = quat_normalize(q_raw);
end


function theta = angles_from_quat(q)
    % ANGLES_FROM_QUAT extracts the planar rotation angle (yaw) around Z.
    % Projects the first column of the equivalent rotation matrix onto the
    % global XY plane to extract the yaw angle in degrees.
    
    qw = q(1); qx = q(2); qy = q(3); qz = q(4);
    
    % Extract vx (r11) and vy (r21) from the orientation rotation matrix
    vx = 1 - 2*(qy^2 + qz^2);
    vy = 2*(qx*qy + qw*qz);    
    
    theta_rad = atan2(vy, vx);
    theta     = rad2deg(theta_rad);
end