function [poses, duracoes] = hope_missao()
%HOPE_MISSAO Pontos de passagem da trajetoria cartesiana de combate a incendio.
%   P0: posicao de transporte (q = 0): esguicho recolhido, apontado para baixo
%   P1: avanco horizontal do esguicho, ainda para baixo (sai de junto da torre)
%   P2: esguicho elevado a altura de J1 e apontado na horizontal (ataque)
%   P3: esguicho erguido, inclinado 25 graus para cima (jato de longo alcance)
%   P4: varredura descendente, 20 graus para baixo (base das chamas)
%   P5: retorno a P2 (fim do ciclo de varredura)
%   Segmentos retilineos no plano (x, y), com phi interpolado linearmente.
%   Colunas: [x [m]; y [m]; phi [graus]]
    P = [ 0.00   0.30   0.55   0.50   0.55   0.55;
          0.14   0.14   0.42   0.65   0.25   0.42;
          -90    -90      0     25    -20      0 ];
    poses = [P(1:2,:); P(3,:)*pi/180];
    duracoes = [2.5 2.5 2.5 3.0 2.5];   % [s] por segmento (total 13 s)
end
