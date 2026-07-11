function q_conj = quat_conjugate(q)
% QUAT_CONJUGATE Computes the conjugate of a quaternion.
%   Q_CONJ = QUAT_CONJUGATE(Q) returns the conjugate of quaternion Q.
%   For a quaternion [w, x, y, z], the conjugate is [w, -x, -y, -z].
%
%   Author: Cristiano Alessandro (2026)

    q_conj = [q(1), -q(2), -q(3), -q(4)];
end