function [Jpl, J, Jpl_dot] = hope_jacobiano(q, p, qd)
%HOPE_JACOBIANO Jacobianos do manipulador R-P-R (implementacao propria).
%   Jpl     : jacobiano planar 3x3, [vx; vy; wz] = Jpl*qd
%   J       : jacobiano geometrico 6x3, [v; w] = J*qd (referencial {B})
%   Jpl_dot : derivada temporal de Jpl (exige qd), usada na aceleracao
%             Xdd = Jpl*qdd + Jpl_dot*qd
    R = p.L + q(2);
    s1 = sin(q(1)); c1 = cos(q(1));
    s13 = sin(q(1)+q(3)); c13 = cos(q(1)+q(3));
    Jpl = [R*c1 + p.L3*c13,  s1, p.L3*c13;
           R*s1 + p.L3*s13, -c1, p.L3*s13;
           1,                 0, 1];
    J = [Jpl(1:2,:); 0 0 0; 0 0 0; 0 0 0; 1 0 1];
    if nargout > 2
        d1 = qd(1); d2 = qd(2); w13 = qd(1) + qd(3);
        Jpl_dot = [d2*c1 - R*s1*d1 - p.L3*s13*w13, c1*d1, -p.L3*s13*w13;
                   d2*s1 + R*c1*d1 + p.L3*c13*w13, s1*d1,  p.L3*c13*w13;
                   0,                               0,      0];
    end
end
