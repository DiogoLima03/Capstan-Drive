function [Y_dTheta, Y_d, theta, Y_dTheta_validation, Dif_validation] = Y_d_derivation()
    % Symbolic equations
    % symbolic variables
    syms I1 I2 m1 m2 l1 l2 lc1 lc2 D1 D2 real
    alpha = sym('alpha', 'real');
    syms q1 q2 dot_q1 dot_q2 ddot_q1 ddot_q2 u1 u2 real
    
    g = 9.81; % m/s^2
    
    % Mass matrix M(q)
    M = [ I1 + I2 + l1^2*m2 + lc1^2*m1 + lc2^2*m2 + 2*l1*lc2*m2*cos(q2), ...
          I2 + lc2^2*m2 + l1*lc2*m2*cos(q2);
          I2 + lc2^2*m2 + l1*lc2*m2*cos(q2), ...
          I2 + lc2^2*m2 ];
    
    % Coriolis/centrifugal vector c(q,qdot)
    c = [ -dot_q2*(2*dot_q1 + dot_q2)*l1*lc2*m2*sin(q2);
           dot_q1^2*l1*lc2*m2*sin(q2) ];
    
    D = diag([D1, D2]);
    
    % Gravity vector G(q)
    G = [ g*(l1*m2 + lc1*m1)*sin(alpha - q1) - g*lc2*m2*sin(q1 - alpha + q2);
         -g*lc2*m2*sin(q1 - alpha + q2) ];
    
    % States
    
    % states
    x = [q1;
         q2;
         dot_q1;
         dot_q2];
    
    q = [q1;
         q2];
    
    dot_q = [dot_q1;
             dot_q2];

    ddot_q = [ddot_q1;
              ddot_q2];

    % results in
    Y_dTheta = simplify(M*ddot_q + c + G + D*dot_q);
    
    Y_d = [ ...
        ddot_q1, ...
        ddot_q1 + ddot_q2, ...
        2*cos(q2)*ddot_q1 + cos(q2)*ddot_q2 - sin(q2)*(2*dot_q1*dot_q2 + dot_q2^2), ...
        sin(alpha - q1), ...
        -sin(q1 - alpha + q2), ...
        dot_q1, ...
        0;
        ...
        0, ...
        ddot_q1 + ddot_q2, ...
        cos(q2)*ddot_q1 + sin(q2)*dot_q1^2, ...
        0, ...
        -sin(q1 - alpha + q2), ...
        0, ...
        dot_q2];

    theta = [ ...
        I1 + m1*lc1^2 + m2*l1^2;
        I2 + m2*lc2^2;
        m2*l1*lc2;
        g*(l1*m2 + lc1*m1);
        g*lc2*m2;
        D1;
        D2];

    Y_dTheta_validation = simplify(Y_d*theta);

    Dif_validation  = simplify(expand(Y_dTheta) - expand(Y_dTheta_validation));
end

