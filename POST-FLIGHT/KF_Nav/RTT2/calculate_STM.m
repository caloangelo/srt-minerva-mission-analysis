clc, clear all

syms sigma [1 3]
assume(sigma, 'real')

C_BI = MRP2C(sigma);
f = (eye(3) + delta_a + delta_S_a)*y_a' - b_a;
g = [0; 0; 9.806255]; % ma che sistema di riferimento inerziale stiamo prendendo?
a = C_BI'*f-g;

dg_dr = -mu/r^3*eye(3);
dya_dr = (eye(3) - delta_a - delta_S_a)*C_BI*dg_dr;

da_dr = C_BI'*(eye(3) + delta_a + delta_S_a)*dya_dr - dg_dr;

function C = MRP2C(sigma)
    P = 1-sum(sigma.^2);
    Q = (1+sum(sigma.^2))^2;
    R = [4*(sigma(1)^2-sigma(2)^2-sigma(3)^2)+P^2,          8*sigma(1)*sigma(2)+4*sigma(3)*P,           8*sigma(1)*sigma(3)-4*sigma(2)*P;
                 8*sigma(2)*sigma(1)-4*sigma(3)*P,  4*(-sigma(1)^2+sigma(2)^2-sigma(3)^2)+P^2,           8*sigma(2)*sigma(3)+4*sigma(1)*P;
                 8*sigma(3)*sigma(1)+4*sigma(2)*P,          8*sigma(3)*sigma(2)-4*sigma(1)*P,   4*(-sigma(1)^2-sigma(2)^2+sigma(3)^2)+P^2];
    C = R/Q;
end