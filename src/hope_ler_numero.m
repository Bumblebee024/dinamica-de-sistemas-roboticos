function v = hope_ler_numero(pergunta)
%HOPE_LER_NUMERO Le um numero real pelo terminal (aceita virgula decimal).
    while true
        r = strrep(strtrim(input(pergunta, 's')), ',', '.');
        v = str2double(r);
        if ~isempty(r) && isreal(v) && isfinite(v), return; end
        fprintf('Entrada invalida. Digite um numero (ex.: 0.25).\n');
    end
end
