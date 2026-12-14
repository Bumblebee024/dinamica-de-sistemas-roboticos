function [tau, M, V, G] = hope_dinamica_EL(q, qd, qdd, p)
%HOPE_DINAMICA_EL Dinamica inversa por Euler-Lagrange (forma fechada).
%   tau = M(q)*qdd + V(q,qd) + G(q)
%   tau = [torque J1 (N.m); forca J2 (N); torque J3 (N.m)]
    q2 = q(2); d1 = qd(1); d2 = qd(2); d3 = qd(3);
    R = p.L + q2;  a = R - p.r2;
    s1 = sin(q(1)); c1 = cos(q(1));
    s3 = sin(q(3)); c3 = cos(q(3));
    s13 = sin(q(1)+q(3));

    M11 = p.I1 + p.I2 + p.I3 + p.m1*p.r1^2 + p.m2*a^2 + ...
          p.m3*(R^2 + p.r3^2 + 2*R*p.r3*c3);
    M12 = -p.m3*p.r3*s3;
    M13 = p.I3 + p.m3*(p.r3^2 + R*p.r3*c3);
    M22 = p.m2 + p.m3;
    M23 = -p.m3*p.r3*s3;
    M33 = p.I3 + p.m3*p.r3^2;
    M = [M11 M12 M13; M12 M22 M23; M13 M23 M33];

    B = p.m2*a + p.m3*(R + p.r3*c3);
    V = [2*B*d1*d2 - p.m3*R*p.r3*s3*(2*d1*d3 + d3^2);
         -B*d1^2 - p.m3*p.r3*c3*(2*d1*d3 + d3^2);
         p.m3*R*p.r3*s3*d1^2 + 2*p.m3*p.r3*c3*d1*d2];

    G = [p.g*(p.m1*p.r1 + p.m2*a + p.m3*R)*s1 + p.m3*p.g*p.r3*s13;
         -(p.m2 + p.m3)*p.g*c1;
         p.m3*p.g*p.r3*s13];

    tau = M*qdd(:) + V + G;
end
