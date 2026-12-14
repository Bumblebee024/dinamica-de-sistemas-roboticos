function cena = hope_animar(robo, cena, tr, p, titulo)
%HOPE_ANIMAR Anima o manipulador ao longo de tr.q (coordenadas do modelo):
%   o SerialLink e movido com robo.animate e as malhas seguem a CD propria.
    if ~ishandle(cena.fig), cena = hope_cena(robo, p, tr.q(:,1)); end
    figure(cena.fig);
    N = size(tr.q, 2);
    idx = unique([1:p.passoAnim:N, N]);
    cena.trilhaXY = zeros(2,0);
    for k = idx
        if ~ishandle(cena.fig), return; end
        qk = tr.q(:,k);
        robo.animate(hope_qRTB(qk.', p));
        if ~isempty(cena.hg)
            Tm = hope_mesh_transformacoes(qk, p);
            for i = 1:numel(cena.hg), set(cena.hg{i}, 'Matrix', Tm{i}*cena.Sc); end
        end
        X = hope_cd(qk, p);
        cena.trilhaXY(:, end+1) = X(1:2);
        set(cena.trilha, 'XData', cena.trilhaXY(1,:), 'YData', cena.trilhaXY(2,:), ...
            'ZData', zeros(1, size(cena.trilhaXY,2)));
        title(cena.ax, sprintf(['%s  |  t = %.2f s\nq = [%.1f^o, %.3f m, %.1f^o]   ' ...
              'P = (%.3f, %.3f) m, \\phi = %.1f^o'], titulo, tr.t(k), ...
              qk(1)*180/pi, qk(2), qk(3)*180/pi, X(1), X(2), X(3)*180/pi));
        drawnow;
        if k < N, pause(p.dt*p.passoAnim*0.5); end
    end
end
