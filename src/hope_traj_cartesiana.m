function tr = hope_traj_cartesiana(poses, duracoes, p, qInicial)
%HOPE_TRAJ_CARTESIANA Trajetoria no ESPACO CARTESIANO por pontos de passagem.
%   tr = hope_traj_cartesiana(poses, duracoes, p, qInicial)
%   poses    : 3xK, cada coluna [x; y; phi] (m, m, rad). A 1a coluna e o inicio.
%   duracoes : 1x(K-1), duracao [s] de cada segmento retilineo.
%   Cada segmento e uma reta no plano (x,y) com variacao linear de phi,
%   parametrizada por um perfil quintico s(t) (para em cada ponto de passagem).
%   Em cada instante: q pela CI propria, qd = Jpl\Xd e
%   qdd = Jpl\(Xdd - Jpl_dot*qd) (cinematica diferencial).
    K = size(poses, 2);
    t = []; X = []; Xd = []; Xdd = []; seg = [];
    t0 = 0;
    for i = 1:K-1
        T = duracoes(i);
        ti = 0:p.dt:T;  if ti(end) < T, ti(end+1) = T; end
        if i > 1, ti = ti(2:end); end      % evita amostra repetida
        [s, sd, sdd] = hope_quintico(ti, T);
        dX = poses(:,i+1) - poses(:,i);
        dX(3) = atan2(sin(dX(3)), cos(dX(3)));   % menor rotacao de phi
        t   = [t, t0 + ti];                          %#ok<AGROW>
        X   = [X, poses(:,i)*ones(size(s)) + dX*s];  %#ok<AGROW>
        Xd  = [Xd, dX*sd];                           %#ok<AGROW>
        Xdd = [Xdd, dX*sdd];                         %#ok<AGROW>
        seg = [seg, i*ones(size(s))];                %#ok<AGROW>
        t0 = t0 + T;
    end
    N = numel(t);
    q = zeros(3,N); qd = q; qdd = q; erro = zeros(1,N);
    qRef = qInicial(:);
    for k = 1:N
        [qk, msg] = hope_ci(X(:,k), p, qRef);
        if isempty(qk)
            error('HOPE:trajetoria', 'Ponto %d da trajetoria inalcancavel: %s', k, msg);
        end
        [Jpl, ~] = hope_jacobiano(qk, p);
        qdk = Jpl \ Xd(:,k);
        [~, ~, Jdot] = hope_jacobiano(qk, p, qdk);
        q(:,k) = qk; qd(:,k) = qdk;
        qdd(:,k) = Jpl \ (Xdd(:,k) - Jdot*qdk);
        Xr = hope_cd(qk, p);
        e = Xr - X(:,k); e(3) = atan2(sin(e(3)), cos(e(3)));
        erro(k) = norm(e(1:2));
        if Xr(2) < p.yMinSeguro
            warning('HOPE:altura', 'Esguicho abaixo da altura segura em t = %.2f s', t(k));
        end
        qRef = qk;
    end
    tr = struct('t', t, 'X', X, 'Xd', Xd, 'Xdd', Xdd, 'q', q, 'qd', qd, ...
                'qdd', qdd, 'erroPos', erro, 'segmento', seg, 'poses', poses);
end
