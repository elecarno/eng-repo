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

% ROBOT CONFIGURATION -----------------------------------------------------
thetaH = deg2rad(0);
theta1 = deg2rad(-45);
theta2 = deg2rad(0);
theta3 = deg2rad(0);
theta4 = deg2rad(45);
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
wH = [ 0;  0; -1]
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
SH = [wH; vH]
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

T_sH = SH_SE3*T_s;
T_s1 = SH_SE3*S1_SE3*T_s;
T_s2 = SH_SE3*S1_SE3*S2_SE3*T_s;
T_s3 = SH_SE3*S1_SE3*S2_SE3*S3_SE3*T_s;
T_s4 = SH_SE3*S1_SE3*S2_SE3*S3_SE3*S4_SE3*T_s;
T_s5 = SH_SE3*S1_SE3*S2_SE3*S3_SE3*S4_SE3*S5_SE3*T_s;
T_s6 = SH_SE3*S1_SE3*S2_SE3*S3_SE3*S4_SE3*S5_SE3*S6_SE3*T_s;
T_se = SH_SE3*S1_SE3*S2_SE3*S3_SE3*S4_SE3*S5_SE3*S6_SE3*T_s*M;


% STATICS ----------------------------------------------------------------
thetalist = [thetaH; theta1; theta2; theta3; theta4; theta5; theta6];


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

% Compute current 3D positions of joints and end-effector
p0   = [0; 0; 0];                      % Base origin
pH_h = T_sH * [qH; 1]; pH = pH_h(1:3); % Joint H position
p1_h = T_s1 * [q1; 1]; p1 = p1_h(1:3); % Joint 1 position (transformed by H & 1)
p2_h = T_s2 * [q2; 1]; p2 = p2_h(1:3); % Joint 2 position
p3_h = T_s3 * [q3; 1]; p3 = p3_h(1:3); % Joint 3 position
p4_h = T_s4 * [q4; 1]; p4 = p4_h(1:3); % Joint 4 position
p5_h = T_s5 * [q5; 1]; p5 = p5_h(1:3); % Joint 5 position
p6_h = T_s6 * [q6; 1]; p6 = p6_h(1:3); % Joint 6 position
pse  = T_se(1:3, 4);                   % End-effector position

% Combine all points into a coordinate matrix
pts = [p0, pH, p1, p2, p3, p4, p5, p6, pse];

% Plot the robot links as a continuous 3D line
plot3(pts(1,:), pts(2,:), pts(3,:), '-k', 'LineWidth', 3);

% Plot joint markers as 3D points
plot3(pts(1,:), pts(2,:), pts(3,:), 'bo', ...
    'MarkerSize', 8, ...
    'MarkerFaceColor', 'b');

% Plot coordinate frames for {s} and {e}
trplot(T_s,  'framelabel', 's', 'length', 50, "color", "y");
trplot(T_se, 'framelabel', 'e', 'length', 50, "color", "r");
title('Humanoid Left Leg FK (PoE)');