function [emgEnvelope] = processEMG(rawData, fs, bpCutoffs, lpCutoff)
% PROCESSEMG Processes raw EMG data: Band-pass -> Full-wave Rectification -> Low-pass
%
% Inputs:
%   rawData   - Vector of raw EMG signals
%   fs        - Sampling frequency (Hz)
%   bpCutoffs - 1x2 vector [low, high] for Band-pass filter
%   lpCutoff  - Scalar for Low-pass filter cutoff
%
% Output:
%   emgEnvelope - The resulting linear envelope of the EMG signal

    % Bandpass Filter using butter
    [b_bp, a_bp] = butter(4, bpCutoffs / (fs/2), 'bandpass');
    filteredSignal = filtfilt(b_bp, a_bp, rawData);

    % Apply absolute value to get positive signal
    absFilteredSignal = abs(filteredSignal);

    % Low-pass Filter extracts the signal envelope (smoothing)
    [b_lp, a_lp] = butter(4, lpCutoff / (fs/2), 'low');
    emgEnvelope = filtfilt(b_lp, a_lp, absFilteredSignal);

end
