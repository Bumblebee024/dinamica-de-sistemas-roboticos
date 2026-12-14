function Tm = hope_mesh_transformacoes(q, p)
%HOPE_MESH_TRANSFORMACOES Pose (4x4, em {B}) de cada peca movel do CAD.
%   Calculada a partir da cinematica direta propria (hope_cd). As pecas foram
%   modeladas no CAD com origem no eixo da sua junta e eixo +y oposto ao
%   sentido J1->J3 (ver relatorio). Ordem: braco, haste, suporte, pino J3.
    [~, ~, Tj] = hope_cd(q, p);
    pJ3 = Tj{2}(1:3,4);                 % origem de {2} = centro de J3
    Rz = @(a) [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
    H  = @(R, o) [R, o(:); 0 0 0 1];
    Tm = { H(Rz(q(1)), [0; p.h; 0]), ...         % 04 braco fixo (elo 1)
           H(Rz(q(1)), pJ3), ...                 % 05 haste telescopica (elo 2)
           H(Rz(q(1)+q(3)), pJ3), ...            % 06 suporte do esguicho (elo 3)
           H(Rz(q(1)+q(3)), pJ3) };              % 08 pino de J3
end
