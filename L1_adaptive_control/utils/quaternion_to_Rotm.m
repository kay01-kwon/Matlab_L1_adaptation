function rotm = quaternion_to_Rotm(q)
%QUATERNION_TO_ROTM 이 함수의 요약 설명 위치
% q(1:4): qw, qx, qy, qz

qw = q(1);
qx = q(2);
qy = q(3);
qz = q(4);

rotm = [1-2*(qy*qy + qz*qz), 2*(qx*qy-qw*qz),   2*(qx*qz+qw*qy);
        2*(qy*qx+qw*qz),     1-2*(qx*qx+qz*qz), 2*(qy*qz-qw*qx);
        2*(qz*qx-qw*qy),     2*(qz*qy+qw*qx),   1-2*(qx*qx+qy*qy)];
end