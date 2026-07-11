function env_interp = time_normalization(env, n_points)
% TIME_NORMALIZATION transforms a data matrix of N samples into a data
% matrix of n-points sample.
%
% env        : data to be time-normalized NxM (N samples, M channels)
% n_points   : desired number of samples
% env_interp : time-normalized data n_points x M

N = size(env,1);

% original and normalized time vectors
t_orig = linspace(0,1,N);
t_norm = linspace(0,1,n_points);

env_interp = zeros(n_points, size(env,2));

for m = 1:size(env,2)
    env_interp(:,m) = interp1(t_orig, env(:,m), t_norm, 'linear');
end

end