function cena = hope_cena(robo, p, q)
%HOPE_CENA Abre a figura de simulacao: modelo SerialLink (robo.plot) e,
%   se p.usarMesh, as malhas STL do CAD (plataforma, torre e elos moveis).
    qR = hope_qRTB(q(:).', p);
    cena.fig = figure('Name', 'HOPE - simulacao (Robotics Toolbox)', 'Color', 'w');
    W = [-0.45 0.85 -0.20 1.05 -0.35 0.35];
    robo.plot(qR, 'workspace', W, 'notiles', 'noshadow', 'nowrist', 'nobase', ...
              'noname', 'jointdiam', 1.5, 'linkcolor', [0.15 0.3 0.7], 'delay', 0);
    cena.ax = gca; hold(cena.ax, 'on');
    view(cena.ax, [0.30 0.35 1]); camup(cena.ax, [0 1 0]);
    xlabel(cena.ax, 'x_B [m]'); ylabel(cena.ax, 'y_B [m]'); zlabel(cena.ax, 'z_B [m]');
    cena.hg = {};
    cena.trilha = plot3(cena.ax, nan, nan, nan, 'r-', 'LineWidth', 1.5);
    cena.trilhaXY = zeros(2,0);
    if ~p.usarMesh, return; end
    pasta = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'meshes');
    s = 1e-3;                                        % STL em mm -> m
    Sc = diag([s s s 1]);
    % ---- partes fixas (referencial {B} = topo da plataforma) ----
    fixas = {'01_Plataforma_Movel', eye(4), [0.55 0.55 0.58];
             '03_Torre_Base_J1',    eye(4), [0.80 0.20 0.15];
             '07_Pino_Mancal_J1',   [eye(3) [0; p.h; 0]; 0 0 0 1], [0.3 0.3 0.3]};
    rodas = [-0.175 -0.065 -0.195; -0.175 -0.065 0.195; 0.175 -0.065 -0.195; 0.175 -0.065 0.195];
    for i = 1:4
        fixas(end+1, :) = {'02_Roda', [eye(3) rodas(i,:).'; 0 0 0 1], [0.15 0.15 0.15]}; %#ok<AGROW>
    end
    for i = 1:size(fixas, 1)
        [F, V] = hope_ler_stl(fullfile(pasta, [fixas{i,1} '.stl']));
        t = hgtransform('Parent', cena.ax, 'Matrix', fixas{i,2}*Sc);
        patch('Faces', F, 'Vertices', V, 'Parent', t, 'FaceColor', fixas{i,3}, ...
              'EdgeColor', 'none', 'FaceAlpha', 0.9, 'FaceLighting', 'gouraud');
    end
    % ---- partes moveis ----
    moveis = {'04_Braco_Fixo_Elo1', [0.95 0.55 0.10];
              '05_Haste_Telescopica_Elo2', [0.85 0.85 0.88];
              '06_Suporte_Esguicho_Elo3', [0.95 0.75 0.10];
              '08_Pino_J3', [0.3 0.3 0.3]};
    Tm = hope_mesh_transformacoes(q, p);
    for i = 1:size(moveis, 1)
        [F, V] = hope_ler_stl(fullfile(pasta, [moveis{i,1} '.stl']));
        cena.hg{i} = hgtransform('Parent', cena.ax, 'Matrix', Tm{i}*Sc);
        patch('Faces', F, 'Vertices', V, 'Parent', cena.hg{i}, 'FaceColor', moveis{i,2}, ...
              'EdgeColor', 'none', 'FaceAlpha', 0.55, 'FaceLighting', 'gouraud');
    end
    cena.Sc = Sc;
    camlight(cena.ax, 'headlight'); lighting(cena.ax, 'gouraud');
end
