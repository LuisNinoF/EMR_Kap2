%Test get_W_T_B function

[R,p,g,a,n_wh] = Mecanum4W;

q_dot_only_x = [1; 0; 0];
q_dot_only_y = [0; 1; 0];
q_dot_only_w = [0; 0; 1];

W_T_B = get_W_T_B(R, p, g, a, n_wh);

omega_wh_only_x = W_T_B * q_dot_only_x
omega_wh_only_y = W_T_B * q_dot_only_y
omega_wh_only_w = W_T_B * q_dot_only_w