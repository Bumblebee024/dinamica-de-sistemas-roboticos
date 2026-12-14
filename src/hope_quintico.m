function [s, sd, sdd] = hope_quintico(t, T)
%HOPE_QUINTICO Perfil polinomial de 5a ordem (3-4-5) de 0 a 1 em T segundos,
%   com velocidade e aceleracao nulas nos extremos.
    u = t/T;
    s   = 10*u.^3 - 15*u.^4 + 6*u.^5;
    sd  = (30*u.^2 - 60*u.^3 + 30*u.^4)/T;
    sdd = (60*u - 180*u.^2 + 120*u.^3)/T^2;
end
