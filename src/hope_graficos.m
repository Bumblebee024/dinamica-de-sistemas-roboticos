function figs = hope_graficos(tr, tauEL, tauRTB, p, titulo, pastaSaida)
%HOPE_GRAFICOS Graficos de posicao, velocidade, aceleracao e esforco de cada
%   junta (figura 1) e da trajetoria cartesiana do esguicho (figura 2).
    if nargin < 6, pastaSaida = ''; end
    c = 180/pi;  fat = [c 1 c];          % rad -> graus nas juntas rotativas
    un = {{'q_1 [graus]', 'q_2 [m]', 'q_3 [graus]'}, ...
          {'dq_1/dt [graus/s]', 'dq_2/dt [m/s]', 'dq_3/dt [graus/s]'}, ...
          {'d^2q_1/dt^2 [graus/s^2]', 'd^2q_2/dt^2 [m/s^2]', 'd^2q_3/dt^2 [graus/s^2]'}, ...
          {'\tau_1 [N.m]', 'f_2 [N]', '\tau_3 [N.m]'}};
    nomes = {'Posicao', 'Velocidade', 'Aceleracao', 'Esforco'};
    dados = {tr.q, tr.qd, tr.qdd, tauEL};
    figs(1) = figure('Name', ['Juntas - ' titulo], 'Color', 'w', 'Position', [40 40 1250 850]);
    for lin = 1:4
        for j = 1:3
            subplot(4, 3, (lin-1)*3 + j);
            y = dados{lin}(j,:);
            if lin < 4, y = y*fat(j); end
            plot(tr.t, y, 'LineWidth', 1.6, 'Color', [0.10 0.35 0.75]); hold on;
            if lin == 4 && ~isempty(tauRTB)
                plot(tr.t, tauRTB(j,:), '--', 'LineWidth', 1.4, 'Color', [0.85 0.33 0.10]);
                if j == 1, legend('Euler-Lagrange', 'Toolbox rne', 'Location', 'best'); end
            end
            grid on; xlim([tr.t(1) tr.t(end)]);
            title(sprintf('J%d - %s', j, nomes{lin})); ylabel(un{lin}{j});
            if lin == 4, xlabel('t [s]'); end
        end
    end
    figs(2) = figure('Name', ['Cartesiano - ' titulo], 'Color', 'w', 'Position', [80 80 1100 650]);
    subplot(2, 2, [1 3]);
    plot(tr.X(1,:), tr.X(2,:), 'r-', 'LineWidth', 2); hold on; axis equal; grid on;
    for k = round(linspace(1, numel(tr.t), 7))
        [~, ~, Tj] = hope_cd(tr.q(:,k), p);
        pts = [[0; p.h], Tj{2}(1:2,4), Tj{3}(1:2,4)];
        plot(pts(1,:), pts(2,:), '-o', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.2, 'MarkerSize', 4);
    end
    plot(tr.poses(1,:), tr.poses(2,:), 'ks', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
    plot([-0.3 0.3], [0 0], 'k-', 'LineWidth', 4);
    xlabel('x_B [m]'); ylabel('y_B [m]'); title('Caminho do esguicho P');
    subplot(2, 2, 2);
    plot(tr.t, tr.X(1,:), tr.t, tr.X(2,:), tr.t, tr.X(3,:)*c/100, 'LineWidth', 1.5); grid on;
    legend('x_P [m]', 'y_P [m]', '\phi [graus/100]', 'Location', 'best'); xlabel('t [s]');
    title('Pose desejada do esguicho');
    subplot(2, 2, 4);
    semilogy(tr.t, max(tr.erroPos, 1e-18), 'LineWidth', 1.5); grid on; xlabel('t [s]');
    ylabel('|P_{CD}(q) - P_{des}| [m]'); title('Erro de posicao (CI -> CD)');
    if ~isempty(pastaSaida)
        if ~exist(pastaSaida, 'dir'), mkdir(pastaSaida); end
        saveas(figs(1), fullfile(pastaSaida, 'graficos_juntas.png'));
        saveas(figs(2), fullfile(pastaSaida, 'trajetoria_cartesiana.png'));
    end
end
