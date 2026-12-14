%% (OPCIONAL) Carrega o URDF do HOPE na Robotics System Toolbox da MathWorks.
%  Nao e necessario para o trabalho (que usa a toolbox de Peter Corke); serve
%  para visualizar o modelo URDF com as malhas e conferir a dinamica.
raiz = fileparts(mfilename('fullpath')); if isempty(raiz), raiz = pwd; end
addpath(fullfile(raiz, 'src'));
r = importrobot(fullfile(raiz, 'urdf', 'hope.urdf'));
r.DataFormat = 'column';
r.Gravity = [0 -9.81 0];
q = [pi/6; 0.15; -pi/12]; qd = [0.1; 0.05; -0.05]; qdd = [0.5; 0.1; 0.2];
figure; show(r, q, 'Frames', 'off'); view(0, 90); camup([0 1 0]);
tauURDF = inverseDynamics(r, q, qd, qdd);
tauEL = hope_dinamica_EL(q, qd, qdd, hope_parametros());
disp(table(tauURDF, tauEL));
