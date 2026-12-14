function [q, msg] = hope_ci(pose, p, qRef)
%HOPE_CI Cinematica inversa analitica do manipulador R-P-R (sem toolbox).
%   [q, msg] = hope_ci([xd; yd; phid], p, qRef)
%   Devolve q = [q1; q2; q3]. Se a pose for inalcancavel, q = [] e msg
%   descreve o motivo. qRef (opcional) escolhe o ramo angular (multiplos
%   de 2*pi) mais proximo da configuracao atual.
    if nargin < 3, qRef = [0; 0; 0]; end
    msg = '';
    theta = pose(3) + pi/2;                 % theta = q1 + q3
    X = pose(1) - p.L3*sin(theta);          % posicao de J3 relativa a J1
    Y = p.h - pose(2) - p.L3*cos(theta);
    r = hypot(X, Y);                        % r = L + q2
    tol = 1e-9;
    if r < p.L - tol || r > p.L + p.q2max + tol
        q = [];
        msg = sprintf(['distancia J1-J3 necessaria = %.4f m, fora do ' ...
                       'intervalo admissivel [%.3f, %.3f] m'], r, p.L, p.L + p.q2max);
        return;
    end
    q2 = min(p.q2max, max(0, r - p.L));
    q1 = atan2(X, Y);
    q1 = qRef(1) + angulo_curto(q1 - qRef(1));
    q3 = qRef(3) + angulo_curto(theta - q1 - qRef(3));
    q = [q1; q2; q3];
    % limites das juntas rotativas: tenta o ramo equivalente dentro do limite
    for j = [1 3]
        if q(j) > p.qmax(j), q(j) = q(j) - 2*pi; end
        if q(j) < p.qmin(j), q(j) = q(j) + 2*pi; end
        if q(j) > p.qmax(j) + tol || q(j) < p.qmin(j) - tol
            msg = sprintf('q%d = %.1f graus fora dos limites', j, q(j)*180/pi);
            q = []; return;
        end
    end
end

function a = angulo_curto(a)
    a = atan2(sin(a), cos(a));
end
