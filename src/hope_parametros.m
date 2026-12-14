function p = hope_parametros()
%HOPE_PARAMETROS Parametros geometricos e inerciais do manipulador R-P-R HOPE.
%   p = hope_parametros() devolve uma struct com todos os parametros em SI.
%   Os valores geometricos conferem com o CAD (HOPE_CAD / HOPE_STL).
%   Os parametros inerciais sao estimativas de projeto (corpos equivalentes).

    % ---------------- Geometria [m] ----------------
    p.h     = 0.42;   % altura do eixo J1 acima do topo da plataforma
    p.L     = 0.18;   % distancia J1-J3 com a haste recolhida (q2 = 0)
    p.q2max = 0.32;   % curso maximo da junta prismatica J2
    p.L3    = 0.10;   % distancia J3 - ponto do esguicho P

    % ---------------- Limites das juntas ----------------
    p.qmin = [-pi; 0;       -pi];   % [rad; m; rad]
    p.qmax = [ pi; p.q2max;  pi];

    % ---------------- Dinamica ----------------
    p.g  = 9.81;      % [m/s^2], gravidade no sentido -yB
    % Conjunto 1: braco fixo (gira com q1). CG a r1 de J1, na direcao do braco.
    p.m1 = 1.80;  p.r1 = 0.09;  p.I1 = 0.015;
    % Conjunto 2: haste telescopica. CG a r2 de J3, recuado em direcao a J1.
    p.m2 = 1.20;  p.r2 = 0.08;  p.I2 = 0.008;
    % Conjunto 3: suporte do esguicho/atuador terminal. CG a r3 de J3.
    p.m3 = 0.75;  p.r3 = 0.04;  p.I3 = 0.003;
    % Ii = momento de inercia em torno do eixo normal ao plano, no CG [kg.m^2]

    % ---------------- Simulacao ----------------
    p.tMov     = 3.0;    % [s] duracao de um movimento de CD/CI
    p.dt       = 0.02;   % [s] passo de amostragem
    p.passoAnim = 2;     % desenha 1 a cada passoAnim quadros
    p.usarMesh = true;   % desenha as malhas STL do CAD sobre o modelo da toolbox
    p.yMinSeguro = 0.02; % [m] altura minima do esguicho (evitar a plataforma)
end
