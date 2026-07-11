function q_out = quat_mult(q1, q2)
% QUAT_MULT Computes the Hamilton product of two quaternions.
%   Q_OUT = QUAT_MULT(Q1, Q2) multiplies two quaternions Q1 and Q2.
%   Quaternions must be provided as 1x4 vectors [w, x, y, z].
%
%   Author: Cristiano Alessandro (2026)

    w1 = q1(1); x1 = q1(2); y1 = q1(3); z1 = q1(4);
    w2 = q2(1); x2 = q2(2); y2 = q2(3); z2 = q2(4);
    q_out = [w1*w2 - x1*x2 - y1*y2 - z1*z2, ...
             w1*x2 + x1*w2 + y1*z2 - z1*y2, ...
             w1*y2 - x1*z2 + y1*w2 + z1*x2, ...
             w1*z2 + x1*y2 - y1*x2 + z1*w2];
end