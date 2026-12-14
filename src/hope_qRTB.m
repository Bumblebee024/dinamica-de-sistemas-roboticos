function qR = hope_qRTB(q, p)
%HOPE_QRTB Converte coordenadas do modelo para as coordenadas da toolbox.
%   No modelo, q2 = 0 corresponde a haste recolhida e a distancia J1-J3 e
%   L + q2. Na toolbox a junta prismatica e criada SEM 'offset', porque
%   SerialLink/rne_dh.m usa d = q(j) e ignora o offset de juntas
%   prismaticas (fkine usa d = q + offset). Assim, passamos d = q2 + L.
%
%   q pode ser 3x1, 3xN ou Nx3; o formato de saida e o mesmo da entrada.
    qR = q;
    if size(q,1) == 3
        qR(2,:) = q(2,:) + p.L;
    else
        qR(:,2) = q(:,2) + p.L;
    end
end
