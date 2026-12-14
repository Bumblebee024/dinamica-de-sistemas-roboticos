function [pose, T, Tj] = hope_cd(q, p)
%HOPE_CD Cinematica direta do manipulador R-P-R (sem funcoes da toolbox).
%   [pose, T, Tj] = hope_cd(q, p)
%   q    = [q1; q2; q3]  (rad, m, rad)
%   pose = [xP; yP; phi] no referencial da plataforma {B}
%   T    = transformacao homogenea B_T_P (4x4)
%   Tj   = cell {B_T_1, B_T_2, B_T_3} com os referenciais intermediarios
%
%   Tabela DH (classica):
%     junta  theta        d        a    alpha
%      J1    q1           0        0    +pi/2
%      J2    0            L+q2     0    -pi/2
%      J3    q3-pi/2      0        L3    0
    TB0 = [1 0 0 0; 0 1 0 p.h; 0 0 1 0; 0 0 0 1];   % J1 a altura h
    A1 = hope_dh(q(1),        0,          0,     pi/2);
    A2 = hope_dh(0,           p.L + q(2), 0,    -pi/2);
    A3 = hope_dh(q(3) - pi/2, 0,          p.L3,  0);
    T1 = TB0*A1;  T2 = T1*A2;  T = T2*A3;
    Tj = {T1, T2, T};
    % Orientacao planar: x_P = [cos(phi); sin(phi)] -> phi = atan2(R21, R11)
    pose = [T(1,4); T(2,4); atan2(T(2,1), T(1,1))];
end
