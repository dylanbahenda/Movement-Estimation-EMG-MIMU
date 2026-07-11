%% EMG Movement Recognition Pipeline
% This script implements a pipeline for recognizing three gesture movements 
% (Left, Center, Right) using EMG signals. It compares classification 
% performance for two scenarios:
%   1) Intra-subject (within the same subject, Group 1)
%   2) Inter-subject (across subjects, Group 1 vs Group 2)

clear; clc; close all;

%% Configuration & Parameter Setup
% Define pipeline dimensions, parameters, and initialize storage for extracted features.

tasks = {'Left', 'Center', 'Right'};
num_reps = 5;
points = 6000;   % Arbitrary choice
num_muscles = 2; % Anterior and Medial Deltoids
vector_len = points * num_muscles; % 12,000 features (concatenated muscles)

% Pre-allocate feature matrices [Features x Repetitions x Tasks]
% Each page of the 3D array corresponds to one task class
data_matrix_g1 = zeros(vector_len, num_reps, length(tasks));
data_matrix_g2 = zeros(vector_len, num_reps, length(tasks));

%% Load, Preprocess, and Stack Data (Groups 1 & 2)
% Load raw EMG signals, apply bandpass filtering, rectification, lowpass filtering, 
% normalize to a uniform length, and scale amplitudes.

fprintf('Loading and preprocessing EMG datasets...\n');

for t_idx = 1:length(tasks)
    task_name = tasks{t_idx};
    
    for rep = 1:num_reps
        % Group 1 Data Loading (My group's data from 15 May)
        file_g1 = sprintf('EMG_15_rec_group_1/%s_%d.mat', task_name, rep);
        raw_g1 = load(file_g1);
        
        % Preprocess: Bandpass filter, rectifying, lowpass filter to get the linear envelope
        env_g1_ch1 = processEMG(raw_g1.Shimmer_8602_EMG_CH1_24BIT_CAL, 1024, [20 500], 10);
        env_g1_ch2 = processEMG(raw_g1.Shimmer_8602_EMG_CH2_24BIT_CAL, 1024, [20 500], 10);
        
        % Normalize in time to a fixed number of points (6000)
        norm_g1_ch1 = time_normalization(env_g1_ch1, points);
        norm_g1_ch2 = time_normalization(env_g1_ch2, points);

        % Peak Normalization (scaling to maximum value of 1)
        norm_g1_ch1 = norm_g1_ch1 / max(norm_g1_ch1);
        norm_g1_ch2 = norm_g1_ch2 / max(norm_g1_ch2);
        
        % Concatenate muscles vertically to build the feature vector
        data_matrix_g1(:, rep, t_idx) = [norm_g1_ch1; norm_g1_ch2];
        
        % Group 2 Data Loading (Another group's data from 22 May)
        file_g2 = sprintf('EMG_22_rec_group_1/%s_%d.mat', task_name, rep); % This will be called group 2 henceforth
        raw_g2 = load(file_g2);
        
        % Repeat preprocessing pipeline for Group 2
        env_g2_ch1 = processEMG(raw_g2.Shimmer_8602_EMG_CH1_24BIT_CAL, 1024, [20 500], 10);
        env_g2_ch2 = processEMG(raw_g2.Shimmer_8602_EMG_CH2_24BIT_CAL, 1024, [20 500], 10);
        
        norm_g2_ch1 = time_normalization(env_g2_ch1, points);
        norm_g2_ch2 = time_normalization(env_g2_ch2, points);

        % Peak Normalization
        norm_g2_ch1 = norm_g2_ch1 / max(norm_g2_ch1);
        norm_g2_ch2 = norm_g2_ch2 / max(norm_g2_ch2);
        
        data_matrix_g2(:, rep, t_idx) = [norm_g2_ch1; norm_g2_ch2];
    end
end
fprintf('Data processing and muscle concatenation complete.\n\n');

%% Classification/Movement Recognition (Intra vs. Inter)
% Perform minimum distance classification. Reference templates are built by averaging 
% all remaining repetitions (leave-one-out cross-validation). Correlation distance is 
% computed for both within-subject (Intra) and cross-subject (Inter) pairs.

num_total_trials = num_reps * length(tasks);
dist_matrix_intra = zeros(num_total_trials, length(tasks));
dist_matrix_inter = zeros(num_total_trials, length(tasks));
row_labels = cell(num_total_trials, 1);

row_counter = 1;

for t_idx = 1:length(tasks)
    for rep = 1:num_reps
        
        % Identify current trial under evaluation (Always from Group 1)
        trial_g1 = data_matrix_g1(:, rep, t_idx);
        row_labels{row_counter} = sprintf('%s Rep %d', tasks{t_idx}, rep);
        
        % Determine cross-validation index split (isolate active trial number to avoid bias)
        remaining_reps = setdiff(1:num_reps, rep);
        
        for template_idx = 1:length(tasks)
            % Construct the reference templates for both groups
            template_g1 = mean(data_matrix_g1(:, remaining_reps, template_idx), 2);
            template_g2 = mean(data_matrix_g2(:, remaining_reps, template_idx), 2);
            
            % Correlation Distance (Intra-Subject / Within Group 1)
            % Compute the distance between trial and the within-subject template
            r_intra = corr(trial_g1, template_g1);
            dist_matrix_intra(row_counter, template_idx) = 1 - r_intra;
             
            % Correlation Distance (Inter-Subject / Group 1 vs Group 2)
            % Compute the distance between the trial and the cross-subject template
            r_inter = corr(trial_g1, template_g2);
            dist_matrix_inter(row_counter, template_idx) = 1 - r_inter;
        end
        
        row_counter = row_counter + 1;
    end
end

%% Compile Tables and Validation Metrics
% Format classification distances into tables and recognition accuracy.

% Build the tables
table_intra = array2table(dist_matrix_intra, 'VariableNames', tasks, 'RowNames', row_labels);
table_inter = array2table(dist_matrix_inter, 'VariableNames', tasks, 'RowNames', row_labels);

disp('Intra-Subject Cosine Distances (Group 1 vs Group 1 Mean)');
disp(table_intra);
disp('Inter-Subject Cosine Distances (Group 1 vs Group 2 Mean)');
disp(table_inter);

% Compute performance accuracies using minimum distance rule
true_labels = repelem(1:length(tasks), num_reps)';

% Intra-subject prediction: find template with minimum distance
[~, pred_intra] = min(dist_matrix_intra, [], 2);
accuracy_intra = (sum(pred_intra == true_labels) / length(true_labels)) * 100;

% Inter-subject prediction: find template with minimum distance
[~, pred_inter] = min(dist_matrix_inter, [], 2);
accuracy_inter = (sum(pred_inter == true_labels) / length(true_labels)) * 100;

fprintf('==========================================\n');
fprintf('Intra-Subject Recognition Accuracy: %.2f%%\n', accuracy_intra);
fprintf('Inter-Subject Recognition Accuracy: %.2f%%\n', accuracy_inter);
fprintf('==========================================\n');

%% Confusion Matrices
% Compute and visualize the confusion matrices to understand misclassification patterns.

task_labels = categorical(tasks);
true_cat = task_labels(true_labels)';
pred_intra_cat = task_labels(pred_intra)';
pred_inter_cat = task_labels(pred_inter)';

confmat_intra = confusionmat(true_cat, pred_intra_cat, 'Order', task_labels);
confmat_inter = confusionmat(true_cat, pred_inter_cat, 'Order', task_labels);

disp('Confusion Matrix: Intra-Subject');
disp(array2table(confmat_intra, 'VariableNames', tasks, 'RowNames', tasks));
disp('Confusion Matrix: Inter-Subject');
disp(array2table(confmat_inter, 'VariableNames', tasks, 'RowNames', tasks));

figure('Name', 'Confusion Matrices', 'Color', 'w', 'Position', [100, 100, 1000, 450]);

% Plot Intra-Subject Confusion Chart
subplot(1, 2, 1);
cm1 = confusionchart(confmat_intra, tasks);
cm1.Title = 'Intra-Subject Confusion Matrix';
cm1.RowSummary = 'row-normalized';
cm1.ColumnSummary = 'column-normalized';

% Plot Inter-Subject Confusion Chart
subplot(1, 2, 2);
cm2 = confusionchart(confmat_inter, tasks);
cm2.Title = 'Inter-Subject Confusion Matrix';
cm2.RowSummary = 'row-normalized';
cm2.ColumnSummary = 'column-normalized';

saveas(cm2, 'Results/confusion_matrices.png')

%% Comparative Heatmap Visualizations
% Generate heatmaps to inspect distance patterns across all trials and classes.

figure('Name', 'EMG Classification Analysis', 'Color', 'w', 'Position', [100, 100, 1100, 500]);

% Left Subplot: Within-Subject
subplot(1, 2, 1);
h1 = heatmap(tasks, row_labels, dist_matrix_intra);
h1.Title = 'Intra-Subject Distances (Group 1)';
h1.XLabel = 'Task Templates (Group 1 Averages)';
h1.YLabel = 'Test Repetitions (Group 1)';
h1.Colormap = parula;
h1.ColorbarVisible = 'on';

% Right Subplot: Cross-Subject
subplot(1, 2, 2);
h2 = heatmap(tasks, row_labels, dist_matrix_inter);
h2.Title = 'Inter-Subject Distances (Group 2)';
h2.XLabel = 'Task Templates (Group 2 Averages)';
h2.YLabel = 'Test Repetitions (Group 1)';
h2.Colormap = parula;
h2.ColorbarVisible = 'on';

% Save the heatmap plot as an image in the Results folder
saveas(gcf, 'Results/classification_heatmaps.png');