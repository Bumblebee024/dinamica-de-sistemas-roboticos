function A = hope_dh(theta, d, a, alpha)
%HOPE_DH Matriz homogenea de Denavit-Hartenberg classica (implementacao propria).
%   A = Rotz(theta) * Transz(d) * Transx(a) * Rotx(alpha)
    ct = cos(theta); st = sin(theta);
    ca = cos(alpha); sa = sin(alpha);
    A = [ct, -st*ca,  st*sa, a*ct;
         st,  ct*ca, -ct*sa, a*st;
          0,     sa,     ca,    d;
          0,      0,      0,    1];
end
