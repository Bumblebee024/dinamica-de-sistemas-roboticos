function robo = hope_criar_robo(p)
%HOPE_CRIAR_ROBO Cria o modelo SerialLink (Robotics Toolbox, P. Corke) do HOPE
%   com parametros DH, massas, centros de massa e tensores de inercia.
%
%   IMPORTANTE: a junta prismatica NAO usa 'offset'. A variavel da toolbox
%   e d2 = L + q2 (ver hope_qRTB). Com 'offset' = L, o rne em codigo M
%   (rne_dh.m) usaria d = q2 e erraria a dinamica (diferencas de ate ~4 N).
%
%   Referenciais (DH classica), CG (r) e inercia (I) no referencial do elo:
%   {1}: z1 ao longo do braco (sentido J1->J3); eixo normal ao plano = y1
%   {2}: origem em J3; braco ao longo de -y2;    eixo normal ao plano = z2
%   {3}: origem em P;  ultimo elo ao longo de x3; eixo normal ao plano = z3

    k = 0.1;   % razao inercia axial / inercia transversal (barras esbeltas)

    L1 = Link('revolute', 'd', 0, 'a', 0, 'alpha', pi/2, 'standard');
    L1.qlim = [p.qmin(1) p.qmax(1)];
    L1.m = p.m1;
    L1.r = [0 0 p.r1];                         % CG a r1 de J1 ao longo do braco
    L1.I = diag([p.I1, p.I1, k*p.I1]);         % Iyy = I1 (eixo normal ao plano)

    L2 = Link('prismatic', 'theta', 0, 'a', 0, 'alpha', -pi/2, 'standard');
    L2.qlim = [p.L, p.L + p.q2max];            % d2 = L + q2 (sem offset!)
    L2.m = p.m2;
    L2.r = [0 p.r2 0];                         % CG recuado r2 de J3, rumo a J1
    L2.I = diag([p.I2, k*p.I2, p.I2]);         % Izz = I2

    L3 = Link('revolute', 'd', 0, 'a', p.L3, 'alpha', 0, 'offset', -pi/2, 'standard');
    L3.qlim = [p.qmin(3) p.qmax(3)];
    L3.m = p.m3;
    L3.r = [p.r3 - p.L3, 0, 0];                % CG a r3 de J3 (origem {3} esta em P)
    L3.I = diag([k*p.I3, p.I3, p.I3]);         % Izz = I3

    links = [L1 L2 L3];
    for j = 1:3                                 % sem motor, atrito ou reducao
        links(j).Jm = 0; links(j).B = 0; links(j).Tc = [0 0]; links(j).G = 1;
    end

    robo = SerialLink(links, 'name', 'HOPE RPR');
    robo.base = transl(0, p.h, 0);              % J1 a altura h, no referencial {B}
    robo.gravity = [0; p.g; 0];                 % gravidade no sentido -yB
end
