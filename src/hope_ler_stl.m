function [F, V] = hope_ler_stl(arquivo)
%HOPE_LER_STL Leitor simples de STL binario (dispensa stlread / toolboxes).
%   Devolve faces F (Mx3) e vertices V (3Mx3) na unidade do arquivo.
    fid = fopen(arquivo, 'r', 'ieee-le');
    if fid < 0, error('Nao foi possivel abrir %s', arquivo); end
    fread(fid, 80, 'uint8=>uint8');                 % cabecalho
    nTri = fread(fid, 1, 'uint32');
    dados = fread(fid, [12, nTri], '12*float32', 2); % normal + 3 vertices
    fclose(fid);
    V = reshape(dados(4:12, :), 3, []).';
    F = reshape(1:3*nTri, 3, []).';
end
