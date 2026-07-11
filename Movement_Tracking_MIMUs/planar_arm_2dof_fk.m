function [P1, P2, R01, R12, R02] = planar_arm_2dof_fk(a1, a2, q1, q2)
    % PLANAR_ARM_2DOF_FK Calculates segment positions and orientations from joint trajectories.
    %
    % Inputs:
    %   a1, a2 : Length of the segments
    %   q1, q2: (1xn), where n is the number of samples in the trajectory
    %
    % Outputs:
    %   P1, P2 : 3xN matrices of positions for each sample
    %   R01 : 3x3xN Rotation matrices from frame 0 to frame 1, for each sample
    %   R12 : 3x3xN Rotation matrices from frame 1 to frame 2, for each sample
    %   R02 : 3x3xN Rotation matrices from frame 0 to frame 2, for each sample
    
    % Number of samples in the trajectory
    n = length(q1);
    
    % Initialize output matrices (3 rows for x,y,z; n columns for time steps)
    P1 = NaN (3, n);
    P2 = NaN (3, n);

    % Initialize output rotation matrices (3x3; n samples in 3rd dimension)
    R01 = NaN(3,3,n);
    R12 = NaN(3,3,n);
    R02 = NaN(3,3,n);
    
    for i = 1:n
        c1 = cos( q1(i) ); 
        s1 = sin( q1(i) );
        c2 = cos( q2(i) ); 
        s2 = sin( q2(i) );
        
        % Homogeneous Matrix A01
        % Rotation around z by q1 and translation along x by a1
        A01 = [c1 -s1 0 a1*c1; s1 c1 0 a1*s1; 0 0 1 0; 0 0 0 1];
       
        % Matrix A12
        % Rotation around z by q2 and translation along x by a2
        A12 = [c2 -s2 0 a2*c2; s2 c2 0 a2*s2; 0 0 1 0; 0 0 0 1];

        % Composed Matrix T02
        T02 = A01*A12;

        % End of segments
        P1(:, i) = A01(1:3, 4);
        P2(:, i) = T02(1:3, 4);

        % Rotation matrices
        R01(:,:,i) = A01(1:3, 1:3);
        R12(:,:,i) = A12(1:3, 1:3);
        R02(:,:,i) = T02(1:3, 1:3);

    end    

end