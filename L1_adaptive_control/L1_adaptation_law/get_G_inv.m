function G_inv = get_G_inv(q, Param)
%GET_G_INV 이 함수의 요약 설명 위치
%   자세한 설명 위치
R_B_I = quaternion_to_Rotm(q);

e_x_B = R_B_I(:,1);
e_y_B = R_B_I(:,2);
e_z_B = R_B_I(:,3);

m = Param.m;
J = Param.J;

G_inv = [m*e_z_B', zeros(1,3);
        zeros(3,3), J;
        m*e_x_B', zeros(1,3);
        m*e_y_B', zeros(1,3)];

end

