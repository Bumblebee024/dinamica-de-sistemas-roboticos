function res = hope_validacao(robo, p, nAmostras)
%HOPE_VALIDACAO Confronta as implementacoes proprias com a Robotics Toolbox
%   (fkine, jacob0, rne) em configuracoes aleatorias e verifica CD<->CI.
%   Tambem mostra o erro causado pelo 'offset' na junta prismatica.
    if nargin < 3, nAmostras = 200; end
    rng(1);
    eCD = 0; eCI = 0; eJ = 0; eJnum = 0; eDin = 0;
    for k = 1:nAmostras
        q   = [ (2*rand-1)*pi*0.9; rand*p.q2max; (2*rand-1)*pi*0.9 ];
        qd  = randn(3,1);  qdd = randn(3,1);
        qR  = hope_qRTB(q.', p);
        % --- cinematica direta ---
        [pose, T] = hope_cd(q, p);
        Tt = robo.fkine(qR); if isobject(Tt), Tt = Tt.T; end
        eCD = max(eCD, norm(T - Tt, 'fro'));
        % --- cinematica inversa (ida e volta) ---
        qi = hope_ci(pose, p, q);
        eCI = max(eCI, norm(qi - q));
        % --- jacobiano: toolbox e diferencas finitas ---
        [Jpl, J] = hope_jacobiano(q, p);
        eJ = max(eJ, norm(J - robo.jacob0(qR), 'fro'));
        Jn = zeros(3); hh = 1e-6;
        for j = 1:3
            e = zeros(3,1); e(j) = hh;
            d = hope_cd(q+e, p) - hope_cd(q-e, p); d(3) = atan2(sin(d(3)), cos(d(3)));
            Jn(:,j) = d/(2*hh);
        end
        eJnum = max(eJnum, norm(Jpl - Jn, 'fro'));
        % --- dinamica: Euler-Lagrange x Newton-Euler (rne) ---
        tEL = hope_dinamica_EL(q, qd, qdd, p);
        tNE = robo.rne(qR, qd.', qdd.').';
        eDin = max(eDin, norm(tEL - tNE, inf));
    end
    % --- demonstracao do erro com 'offset' na prismatica ---
    % Robo identico, mas com offset = L na junta 2 e q2 passado "cru".
    % 'slow' forca o rne em codigo M (rne_dh.m), que ignora esse offset.
    roboOff = hope_criar_robo(p);
    roboOff.links(2).offset = p.L;
    roboOff.links(2).qlim = [0 p.q2max];
    q = [pi/6; 0.15; -pi/12]; qd = [0.1; 0.05; -0.05]; qdd = [0.5; 0.1; 0.2];
    tEL  = hope_dinamica_EL(q, qd, qdd, p);
    tOK  = robo.rne(hope_qRTB(q.', p), qd.', qdd.').';
    tOff = roboOff.rne(q.', qd.', qdd.', 'slow').';
    res = struct('eCD', eCD, 'eCI', eCI, 'eJ', eJ, 'eJnum', eJnum, 'eDin', eDin, ...
                 'tauEL', tEL, 'tauRTB', tOK, 'tauOffset', tOff);
    fprintf('\n=========== VALIDACAO (%d configuracoes aleatorias) ===========\n', nAmostras);
    fprintf('CD propria  x  fkine          : erro max = %.2e\n', eCD);
    fprintf('CI propria  -> CD (ida/volta) : erro max = %.2e\n', eCI);
    fprintf('Jacobiano   x  jacob0         : erro max = %.2e\n', eJ);
    fprintf('Jacobiano   x  dif. finitas   : erro max = %.2e\n', eJnum);
    fprintf('Euler-Lagrange x rne          : erro max = %.2e N ou N.m\n', eDin);
    fprintf('\nCaso q=[30 graus, 0.15 m, -15 graus] (relatorio):\n');
    fprintf('  tau EL             = [%9.5f %9.5f %9.5f]\n', tEL);
    fprintf('  tau rne (d=L+q2)   = [%9.5f %9.5f %9.5f]\n', tOK);
    fprintf('  tau rne com offset = [%9.5f %9.5f %9.5f]  <- forma antiga (errada se rne_dh.m)\n', tOff);
    ok = all([eCD eCI eJ eJnum] < 1e-6) && eDin < 1e-8;
    if ok, fprintf('\nRESULTADO: TODOS OS TESTES PASSARAM.\n');
    else,  fprintf(2, '\nRESULTADO: HA DIVERGENCIAS - verificar.\n'); end
end
