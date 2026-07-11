# Human Movement Estimation: EMG and MIMU

This repository contains two motion analysis projects developed for the Advanced Human-System Interfaces course at the Università degli Studi di Milano-Bicocca.

While the implementations are separate, both projects share a single technical report: `AHSI_Movement_Estimation.pdf`.

---

## Project 1: EMG-Based Movement Recognition

This project classifies physical gesture movements (reaching Left, Center, or Right) using Electromyography (EMG) signals.

### Features and Methodology
- **Sensors**: EMG signals recorded from the Anterior Deltoid and Medial Deltoid muscles using Shimmer devices.
- **Signal Processing**: Bandpass filtering (20–500 Hz), full-wave rectification, and lowpass filtering (10 Hz) to compute the linear envelope.
- **Normalization**: Resampling to a uniform length (6000 points) and peak amplitude normalization.
- **Classification**: Minimum Distance Classifier based on Correlation Distance evaluated in two scenarios:
  1. **Intra-Subject**: Gesture recognition within the same subject.
  2. **Inter-Subject**: Cross-subject gesture recognition using different training/test subjects.

---

## Project 2: MIMU-Based Reaching Movement Tracking

This project performs joint angle estimation and 2D planar arm trajectory tracking using Magnetic and Inertial Measurement Units (MIMUs).

### Features and Methodology
- **Sensors**: Accel/Gyro/Mag signals collected from forearm and upper arm segments using Shimmer sensors.
- **Sensor Calibration**: Gyroscope bias calibration while stationary and sensor-to-body anatomical calibration during a static T-pose.
- **Sensor Fusion**: Quaternions integrated from angular velocities to track arm segment orientation in the global Earth-Centered, Earth-Fixed (ENU) frame.
- **Kinematic Model**: Joint angle extraction and 2D Forward Kinematics (2-DOF planar model) to map joint angles to spatial hand trajectories.
- **Animation**: MATLAB script to visualize and animate the tracked arm motion.

---

## Repository Structure

- `AHSI_Movement_Estimation.pdf`: Combined technical report detailing the mathematical formulation, implementation, and experimental results for both projects.
- `Movement_Recognition_EMG/`:
  - `EMG.m`: Main gesture classification script.
  - `processEMG.m`, `time_normalization.m`: Utility processing functions.
  - `EMG_15_rec_group_1/`, `EMG_22_rec_group_1/`: Recorded EMG trial files.
  - `Results/`: Generated signal and confusion matrix plots.
- `Movement_Tracking_MIMUs/`:
  - `MIMU.m`: Main joint tracking and kinematics script.
  - `Animate_MIMU.m`: Script to animate arm movement.
  - `planar_arm_2dof_fk.m`, `quat_*.m`: Kinematics and quaternion utilities.
  - `IMU - Group 2/`: Recorded calibration and movement CSV data files.
  - `Results/`: Trajectory plots and joint angle outputs.

## Authors
- Bahenda Yvon Dylan Ntegano
