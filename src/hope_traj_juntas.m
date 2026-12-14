function tr = hope_traj_juntas(q0, qf, T, p)
%HOPE_TRAJ_JUNTAS Movimento ponto a ponto no espaco das juntas (usado em CD/CI).
    tr.t = 0:p.dt:T;
    if tr.t(end) < T, tr.t(end+1) = T; end
    [s, sd, sdd] = hope_quintico(tr.t, T);
    dq = qf(:) - q0(:);
    tr.q   = q0(:)*ones(size(s)) + dq*s;
    tr.qd  = dq*sd;
    tr.qdd = dq*sdd;
    N = numel(tr.t);
    tr.X = zeros(3, N);
    for k = 1:N, tr.X(:,k) = hope_cd(tr.q(:,k), p); end
end
