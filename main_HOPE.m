%% PROJETO HOPE - Manipulador R-P-R (3 GDL) - Simulacao na Robotics Toolbox
%  SEM0590 - Dinamica de Sistemas Roboticos - EESC/USP
%
%  Menu no terminal (Command Window):
%   1 - Cinematica DIRETA : digita q1, q2, q3 -> robo vai a pose e imprime x, y, phi
%   2 - Cinematica INVERSA: digita x, y, phi  -> robo vai a pose e imprime q1, q2, q3
%   3 - Trajetoria CARTESIANA da missao de combate (graficos de q, qd, qdd, tau)
%   4 - Trajetoria CARTESIANA em linha reta ate uma pose digitada
%   5 - Validacao com a toolbox (fkine, jacob0, rne)
%   0 - Sair
%
%  CD, CI, jacobiano e dinamica sao implementados em src/ SEM funcoes prontas
%  da toolbox. A toolbox e usada para o modelo SerialLink com massas e
%  inercias, para a animacao (plot/animate) e para conferencia (fkine,
%  jacob0, rne).  Requer: Robotics Toolbox for MATLAB (Peter Corke), v10.x.

clearvars; close all; clc;
raiz = fileparts(mfilename('fullpath'));
if isempty(raiz), raiz = pwd; end
addpath(fullfile(raiz, 'src'));

if ~exist('SerialLink', 'class') && ~exist('SerialLink', 'file')
    error(['Robotics Toolbox (Peter Corke) nao encontrada. Instale-a e ' ...
           'execute startup_rvc antes deste script (ver TUTORIAL).']);
end

p    = hope_parametros();
robo = hope_criar_robo(p);
qAtual = [0; 0; 0];
cena = hope_cena(robo, p, qAtual);
pastaRes = fullfile(raiz, 'resultados');

fprintf('==============================================================\n');
fprintf('  PROJETO HOPE - manipulador R-P-R de 3 GDL (Robotics Toolbox)\n');
fprintf('==============================================================\n');
fprintf(' J1: rotacao [graus] | J2: prismatica [m], 0 a %.2f | J3: rotacao [graus]\n', p.q2max);
fprintf(' Referencial {B}: x horizontal, y vertical para cima, origem no topo da plataforma\n');
disp(robo);

while true
    fprintf('\n------------------------ MENU ------------------------\n');
    fprintf(' 1 - Cinematica DIRETA  (q1, q2, q3 -> x, y, phi)\n');
    fprintf(' 2 - Cinematica INVERSA (x, y, phi -> q1, q2, q3)\n');
    fprintf(' 3 - Trajetoria cartesiana da missao + graficos\n');
    fprintf(' 4 - Trajetoria cartesiana em linha reta ate pose digitada + graficos\n');
    fprintf(' 5 - Validacao com a toolbox (fkine, jacob0, rne)\n');
    fprintf(' 0 - Sair\n');
    op = strtrim(input('Opcao: ', 's'));
    switch op
        case '0'
            fprintf('Fim da simulacao.\n'); break;

        case '1'
            q1 = hope_ler_numero('q1 [graus]: ');
            q2 = hope_ler_numero(sprintf('q2 [m] (0 a %.2f): ', p.q2max));
            q3 = hope_ler_numero('q3 [graus]: ');
            qAlvo = [q1*pi/180; q2; q3*pi/180];
            if any(qAlvo < p.qmin - 1e-9) || any(qAlvo > p.qmax + 1e-9)
                fprintf(2, 'ERRO: juntas fora dos limites.\n'); continue;
            end
            [pose, T] = hope_cd(qAlvo, p);
            tr = hope_traj_juntas(qAtual, qAlvo, p.tMov, p);
            cena = hope_animar(robo, cena, tr, p, 'Cinematica direta');
            fprintf('\n>> RESULTADO DA CINEMATICA DIRETA\n');
            fprintf('   x   = %+.5f m\n   y   = %+.5f m\n   z   = %+.5f m\n   phi = %+.3f graus\n', ...
                    pose(1), pose(2), T(3,4), pose(3)*180/pi);
            fprintf('   Matriz B_T_P:\n'); disp(T);
            qAtual = qAlvo;

        case '2'
            xd = hope_ler_numero('x [m]: ');
            yd = hope_ler_numero('y [m]: ');
            ph = hope_ler_numero('phi [graus] (0 = esguicho na horizontal, -90 = para baixo): ');
            [qAlvo, msg] = hope_ci([xd; yd; ph*pi/180], p, qAtual);
            if isempty(qAlvo), fprintf(2, 'POSE INALCANCAVEL: %s\n', msg); continue; end
            tr = hope_traj_juntas(qAtual, qAlvo, p.tMov, p);
            cena = hope_animar(robo, cena, tr, p, 'Cinematica inversa');
            poseV = hope_cd(qAlvo, p);
            fprintf('\n>> RESULTADO DA CINEMATICA INVERSA\n');
            fprintf('   q1 = %+.4f graus\n   q2 = %+.5f m\n   q3 = %+.4f graus\n', ...
                    qAlvo(1)*180/pi, qAlvo(2), qAlvo(3)*180/pi);
            fprintf('   Conferencia pela CD: x = %.5f m, y = %.5f m, phi = %.3f graus\n', ...
                    poseV(1), poseV(2), poseV(3)*180/pi);
            qAtual = qAlvo;

        case {'3', '4'}
            if strcmp(op, '3')
                [poses, dur] = hope_missao();
                if norm(qAtual) > 1e-9      % primeiro volta a configuracao inicial
                    tr0 = hope_traj_juntas(qAtual, [0;0;0], p.tMov, p);
                    cena = hope_animar(robo, cena, tr0, p, 'Retorno ao inicio');
                    qAtual = [0;0;0];
                end
                titulo = 'Missao de combate (cartesiana)';
            else
                X0 = hope_cd(qAtual, p);
                xd = hope_ler_numero('x final [m]: ');
                yd = hope_ler_numero('y final [m]: ');
                ph = hope_ler_numero('phi final [graus]: ');
                T  = hope_ler_numero('duracao [s]: ');
                poses = [X0, [xd; yd; ph*pi/180]]; dur = T;
                titulo = 'Linha reta (cartesiana)';
            end
            try
                tr = hope_traj_cartesiana(poses, dur, p, qAtual);
            catch err
                fprintf(2, '%s\n', err.message); continue;
            end
            [tauEL, tauRTB] = hope_esforcos(robo, tr, p);
            cena = hope_animar(robo, cena, tr, p, titulo);
            hope_graficos(tr, tauEL, tauRTB, p, titulo, pastaRes);
            fprintf('\n>> TRAJETORIA CONCLUIDA (%.1f s, %d amostras)\n', tr.t(end), numel(tr.t));
            fprintf('   Erro maximo de posicao (CI->CD): %.2e m\n', max(tr.erroPos));
            fprintf('   Diferenca maxima Euler-Lagrange x rne: %.2e\n', max(abs(tauEL(:) - tauRTB(:))));
            fprintf('   Pico |tau1| = %.3f N.m | |f2| = %.3f N | |tau3| = %.3f N.m\n', ...
                    max(abs(tauEL(1,:))), max(abs(tauEL(2,:))), max(abs(tauEL(3,:))));
            fprintf('   Juntas finais: q1 = %.2f graus, q2 = %.4f m, q3 = %.2f graus\n', ...
                    tr.q(1,end)*180/pi, tr.q(2,end), tr.q(3,end)*180/pi);
            fprintf('   Figuras salvas em %s\n', pastaRes);
            qAtual = tr.q(:, end);

        case '5'
            hope_validacao(robo, p, 200);

        otherwise
            fprintf('Opcao invalida.\n');
    end
end
