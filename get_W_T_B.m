function W_T_B = get_W_T_B(R, p, g, a, n_wh)
    % GET transformation matrix
    W_T_B = zeros(n_wh, 3);
    
    for w_i = 1: n_wh
        p_x = p(1,w_i);
        p_y = p(2,w_i);
        g_i = g(w_i);
        a_i = a(w_i);
      
        M3 = [1 cot(a_i)];
        M2 = [cos(g_i) sin(g_i); -sin(g_i) cos(g_i)];
        M1 = [1 0 -p_y; 0 1 p_x];
        W_T_B(w_i,:) = (1/R) * M3 * M2 * M1;
    
    end
end