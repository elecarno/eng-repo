clear all
close all

% {s} frame
T_s = eye(4);

% ROBOT DIMENSIONS [mm] ---------------------------------------------------
L1x = 30;
L1z = 50;
L2  = 70;
L3  = 107;
L4  = 93;
L5  = 262;
L6y = 60;
L6z = 50;

% ROBOT CONFIGURATION (Initial guess for IK) ------------------------------
thetaH = deg2rad(0);
theta1 = deg2rad(0);
theta2 = deg2rad(0);
theta3 = deg2rad(0);
theta4 = deg2rad(0);
theta5 = deg2rad(0);
theta6 = deg2rad(0);

% ROBOT FK DEFINITION -----------------------------------------------------
% joint positions (q)
qH = [      0; 0;               0 ];
q1 = [    L1x; 0;            -L1z ];
q2 = [ L1x+L2; 0;            -L1z ];
q3 = [ L1x+L2; 0;       -(L1z+L3) ];
q4 = [ L1x+L2; 0;    -(L1z+L3+L4) ];
q5 = [ L1x+L2; 0; -(L1z+L3+L4+L5) ];
q6 = [ L1x+L2; 0; -(L1z+L3+L4+L5) ];

% axes of rotation (omega)
wH = [ 0;  0; -1];
w1 = [ 1;  0;  0];
w2 = [ 0; -1;  0];
w3 = [ 0;  0; -1];
w4 = [ 1;  0;  0];
w5 = [ 0; -1;  0];
w6 = [ 1;  0;  0];

% linear velocities (v)
vH = -cross(wH, qH);
v1 = -cross(w1, q1);
v2 = -cross(w2, q2);
v3 = -cross(w3, q3);
v4 = -cross(w4, q4);
v5 = -cross(w5, q5);
v6 = -cross(w6, q6);

% configuration matrix
M = RpToTrans(rotx(90, "deg"), [L1x+L2; -L6y; -(L1x+L3+L4+L5+L6z)]);

% PoE FK ------------------------------------------------------------------
SH = [wH; vH];
S1 = [w1; v1];
S2 = [w2; v2];
S3 = [w3; v3];
S4 = [w4; v4];
S5 = [w5; v5];
S6 = [w6; v6];

SH_se3 = VecTose3(SH);
S1_se3 = VecTose3(S1);
S2_se3 = VecTose3(S2);
S3_se3 = VecTose3(S3);
S4_se3 = VecTose3(S4);
S5_se3 = VecTose3(S5);
S6_se3 = VecTose3(S6);

SH_SE3 = MatrixExp6(SH_se3 * thetaH);
S1_SE3 = MatrixExp6(S1_se3 * theta1);
S2_SE3 = MatrixExp6(S2_se3 * theta2);
S3_SE3 = MatrixExp6(S3_se3 * theta3);
S4_SE3 = MatrixExp6(S4_se3 * theta4);
S5_SE3 = MatrixExp6(S5_se3 * theta5);
S6_SE3 = MatrixExp6(S6_se3 * theta6);

T_sH = SH_SE3 * T_s;
T_s1 = SH_SE3 * S1_SE3 * T_s;
T_s2 = SH_SE3 * S1_SE3 * S2_SE3 * T_s;
T_s3 = SH_SE3 * S1_SE3 * S2_SE3 * S3_SE3 * T_s;
T_s4 = SH_SE3 * S1_SE3 * S2_SE3 * S3_SE3 * S4_SE3 * T_s;
T_s5 = SH_SE3 * S1_SE3 * S2_SE3 * S3_SE3 * S4_SE3 * S5_SE3 * T_s;
T_s6 = SH_SE3 * S1_SE3 * S2_SE3 * S3_SE3 * S4_SE3 * S5_SE3 * S6_SE3 * T_s;
T_se = SH_SE3 * S1_SE3 * S2_SE3 * S3_SE3 * S4_SE3 * S5_SE3 * S6_SE3 * T_s * M;

% INVERSE KINEMATICS ------------------------------------------------------
% target transformation
T_sd = RpToTrans(rotx(90, "deg"), [90; -50; -420]);

%            [thetaH; theta1; theta2; theta3; theta4; theta5; theta6]
theta_list = [0; deg2rad(-45); 0; 0; deg2rad(45); 0; 0];
tolerance = 0.001;
i = 0;

% Initial error check using current theta_list
T_isH = MatrixExp6(SH_se3 * theta_list(1));
T_is1 = T_isH * MatrixExp6(S1_se3 * theta_list(2));
T_is2 = T_is1 * MatrixExp6(S2_se3 * theta_list(3));
T_is3 = T_is2 * MatrixExp6(S3_se3 * theta_list(4));
T_is4 = T_is3 * MatrixExp6(S4_se3 * theta_list(5));
T_is5 = T_is4 * MatrixExp6(S5_se3 * theta_list(6));
T_is6 = T_is5 * MatrixExp6(S6_se3 * theta_list(7));
T_is_end = T_is6 * M;

Vb = se3ToVec(MatrixLog6(TransInv(T_is_end) * T_sd));
wb = Vb(1:3);
vb = Vb(4:6);

while norm(wb) > tolerance || norm(vb) > tolerance
    i = i + 1;
    
    % Temporary transforms for Jacobian computation at current theta_list
    T_isH = MatrixExp6(SH_se3 * theta_list(1));
    T_is1 = T_isH * MatrixExp6(S1_se3 * theta_list(2));
    T_is2 = T_is1 * MatrixExp6(S2_se3 * theta_list(3));
    T_is3 = T_is2 * MatrixExp6(S3_se3 * theta_list(4));
    T_is4 = T_is3 * MatrixExp6(S4_se3 * theta_list(5));
    T_is5 = T_is4 * MatrixExp6(S5_se3 * theta_list(6));
    T_is6 = T_is5 * MatrixExp6(S6_se3 * theta_list(7));
    
    T_is_end = T_is6 * M;
    
    Vb = se3ToVec(MatrixLog6(TransInv(T_is_end) * T_sd));
    
    % Spatial Jacobian including joint H and joints 1-6
    Js = [SH, ...
          Adjoint(T_isH)*S1, ...
          Adjoint(T_is1)*S2, ...
          Adjoint(T_is2)*S3, ...
          Adjoint(T_is3)*S4, ...
          Adjoint(T_is4)*S5, ...
          Adjoint(T_is5)*S6];
      
    Jb = Adjoint(TransInv(T_is_end)) * Js;
    
    theta_list = theta_list + pinv(Jb) * Vb;
    
    wb = Vb(1:3);
    vb = Vb(4:6);
end

% FINAL FORWARD KINEMATICS FOR PLOTTING ------------------------------------
thH = theta_list(1);
th1 = theta_list(2);
th2 = theta_list(3);
th3 = theta_list(4);
th4 = theta_list(5);
th5 = theta_list(6);
th6 = theta_list(7);

T_fH = MatrixExp6(SH_se3 * thH);
T_f1 = T_fH * MatrixExp6(S1_se3 * th1);
T_f2 = T_f1 * MatrixExp6(S2_se3 * th2);
T_f3 = T_f2 * MatrixExp6(S3_se3 * th3);
T_f4 = T_f3 * MatrixExp6(S4_se3 * th4);
T_f5 = T_f4 * MatrixExp6(S5_se3 * th5);
T_f6 = T_f5 * MatrixExp6(S6_se3 * th6);
T_f_se = T_f6 * M;

% PLOT --------------------------------------------------------------------
figure(1);
clf;
hold on;
grid on;
axis equal;
xlabel('X [mm]');
ylabel('Y [mm]');
zlabel('Z [mm]');
view(3);

% Compute final 3D positions of joints and end-effector
p0   = [0; 0; 0];                      % Base origin
pH_h = T_fH * [qH; 1]; pH = pH_h(1:3); % Joint H position
p1_h = T_f1 * [q1; 1]; p1 = p1_h(1:3); % Joint 1 position (transformed by H & 1)
p2_h = T_f2 * [q2; 1]; p2 = p2_h(1:3); % Joint 2 position
p3_h = T_f3 * [q3; 1]; p3 = p3_h(1:3); % Joint 3 position
p4_h = T_f4 * [q4; 1]; p4 = p4_h(1:3); % Joint 4 position
p5_h = T_f5 * [q5; 1]; p5 = p5_h(1:3); % Joint 5 position
p6_h = T_f6 * [q6; 1]; p6 = p6_h(1:3); % Joint 6 position
pse  = T_f_se(1:3, 4);                 % Final end-effector position

% Combine all points into a coordinate matrix (now including pH and p1)
pts = [p0, pH, p1, p2, p3, p4, p5, p6, pse];

% Plot the robot links as a continuous 3D line
plot3(pts(1,:), pts(2,:), pts(3,:), '-k', 'LineWidth', 3);

% Plot joint markers as 3D points
plot3(pts(1,:), pts(2,:), pts(3,:), 'ro', ...
    'MarkerSize', 8, ...
    'MarkerFaceColor', 'r');

% Plot coordinate frames
trplot(T_s,    'framelabel', 'S',      'length', 40);
trplot(T_f_se, 'framelabel', 'EE',     'length', 40);
trplot(T_sd,   'framelabel', 'Target', 'length', 40);

title('Humanoid Left Leg Inverse Kinematics (Newton-Raphson)');