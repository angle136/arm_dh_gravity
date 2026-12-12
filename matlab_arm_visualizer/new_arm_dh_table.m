function [dh, T_base_dh0, T_dh7_link8] = new_arm_dh_table()
%NEW_ARM_DH_TABLE Craig modified-DH parameters for the seven-axis new arm.
%   The transform convention is
%
%       A_i = Rx(alpha_(i-1)) * Tx(a_(i-1)) * Rz(theta_i) * Tz(d_i)
%
%   theta_i = q_i + theta_zero_i, where q_i is the corresponding URDF joint
%   position in radians and q_i = 0 is the URDF zero pose. Lengths are metres.
%   The chain was checked against the URDF at zero and sampled joint poses.
%
%   dh columns: joint, alpha_prev_rad, a_prev_m, theta_zero_rad, d_m,
%               lower_rad, upper_rad.
%   T_base_dh0 maps base_link to DH frame 0; T_dh7_link8 maps DH frame 7 to
%   link_008.

    joint = (1:7).';
    alpha_prev_rad = [ ...
         0.0000000000;
         1.5707963000;
         0.0000000000;
        -1.5707963197;
        -1.5707963188;
         3.1415926120;
        -1.5707963115];
    a_prev_m = [ ...
         0.0000000000;
         0.0266676218;
         0.2040000018;
         0.0000000034;
         0.0000000004;
         0.0935000003;
         0.0000000011];
    theta_zero_rad = [ ...
        -2.6179938736;
         3.0588024037;
         1.4952438278;
         0.2774608697;
         1.7253101687;
         1.6782081752;
         0.0000000000];
    d_m = [ ...
        -0.0915100009;
         0.0348000000;
        -0.0457999996;
        -0.1218000008;
         0.0403999998;
         0.0909999993;
         0.0000000000];
    lower_rad = [ ...
        -3.1415927;
        -0.30368729;
        -2.0943951;
        -3.1415927;
        -3.1415927;
        -2.565634;
        -2.443461];
    upper_rad = [ ...
         3.1415927;
         3.6651914;
         3.1415927;
         3.1415927;
         3.1415927;
         2.2340214;
         2.7925268];

    dh = table(joint, alpha_prev_rad, a_prev_m, theta_zero_rad, d_m, ...
        lower_rad, upper_rad);

    T_base_dh0 = eye(4);
    thetaTool = 0.9633632106;
    T_dh7_link8 = [cos(thetaTool), -sin(thetaTool), 0, 0; ...
                   sin(thetaTool),  cos(thetaTool), 0, 0; ...
                   0,               0,              1, 0.0480000006; ...
                   0,               0,              0, 1];
end
