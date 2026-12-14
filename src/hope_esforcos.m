function [tauEL, tauRTB] = hope_esforcos(robo, tr, p)
%HOPE_ESFORCOS Esforcos nas juntas ao longo da trajetoria:
%   tauEL  : modelo analitico de Euler-Lagrange (hope_dinamica_EL)
%   tauRTB : Newton-Euler recursivo da Robotics Toolbox (robo.rne)
    N = numel(tr.t);
    tauEL = zeros(3, N);
    for k = 1:N
        tauEL(:,k) = hope_dinamica_EL(tr.q(:,k), tr.qd(:,k), tr.qdd(:,k), p);
    end
    if nargout > 1 && ~isempty(robo)
        tauRTB = robo.rne(hope_qRTB(tr.q.', p), tr.qd.', tr.qdd.').';
    else
        tauRTB = [];
    end
end
