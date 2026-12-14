%% Execucao direta (sem menu) da trajetoria cartesiana da missao HOPE.
%  Gera animacao, graficos e figuras em resultados/. Util para o video.
clearvars; close all; clc;
raiz = fileparts(mfilename('fullpath')); if isempty(raiz), raiz = pwd; end
addpath(fullfile(raiz, 'src'));
p = hope_parametros();
robo = hope_criar_robo(p);
[poses, dur] = hope_missao();
tr = hope_traj_cartesiana(poses, dur, p, [0;0;0]);
[tauEL, tauRTB] = hope_esforcos(robo, tr, p);
cena = hope_cena(robo, p, tr.q(:,1));
hope_animar(robo, cena, tr, p, 'Missao de combate (cartesiana)');
hope_graficos(tr, tauEL, tauRTB, p, 'Missao de combate', fullfile(raiz, 'resultados'));
fprintf('Erro max. de posicao: %.2e m | max |EL - rne| = %.2e\n', ...
        max(tr.erroPos), max(abs(tauEL(:) - tauRTB(:))));
