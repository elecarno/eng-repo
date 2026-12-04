%% 
clear all
close all

% {s} frame
T_s = eye(4);


% -------------------------------------------------------------------------
% /\/\/\ ANALYSIS PARAMETERS \/\/\/ ---------------------------------------
% Robot Configuration [rad]
thetaH = deg2rad(0);
theta1 = deg2rad(0);
theta2 = deg2rad(0);
theta3 = deg2rad(0);
theta4 = deg2rad(0);
theta5 = deg2rad(0);
theta6 = deg2rad(0);

% Applied Wrench at End-Effector Tip
Ftip = [0; 0; 0; 0; -245.25; 0];

% Joint Velocities [rad/s]
dthetaH = deg2rad(0);
dtheta1 = deg2rad(0);
dtheta2 = deg2rad(0);
dtheta3 = deg2rad(0);
dtheta4 = deg2rad(0);
dtheta5 = deg2rad(0);
dtheta6 = deg2rad(0);

% Joint Accelerations [rad/s/s]
ddthetaH = deg2rad(0);
ddtheta1 = deg2rad(0);
ddtheta2 = deg2rad(0);
ddtheta3 = deg2rad(0);
ddtheta4 = deg2rad(0);
ddtheta5 = deg2rad(0);
ddtheta6 = deg2rad(0);

% /\/\/\ ANALYSIS PARAMETERS /\/\/\ ---------------------------------------
% -------------------------------------------------------------------------


% ROBOT DIMENSIONS [mm] ---------------------------------------------------
L1x = 0.030;
L1z = 0.050;
L2  = 0.070;
L3  = 0.107;
L4  = 0.093;
L5  = 0.262;
L6y = 0.060;
L6z = 0.050;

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

T_sH = SH_SE3*T_s;
T_s1 = SH_SE3*S1_SE3*T_s;
T_s2 = SH_SE3*S1_SE3*S2_SE3*T_s;
T_s3 = SH_SE3*S1_SE3*S2_SE3*S3_SE3*T_s;
T_s4 = SH_SE3*S1_SE3*S2_SE3*S3_SE3*S4_SE3*T_s;
T_s5 = SH_SE3*S1_SE3*S2_SE3*S3_SE3*S4_SE3*S5_SE3*T_s;
T_s6 = SH_SE3*S1_SE3*S2_SE3*S3_SE3*S4_SE3*S5_SE3*S6_SE3*T_s;
T_se = SH_SE3*S1_SE3*S2_SE3*S3_SE3*S4_SE3*S5_SE3*S6_SE3*T_s*M;


% INVERSE DYNAMICS --------------------------------------------------------
thetalist = [thetaH; theta1; theta2; theta3; theta4; theta5; theta6];
dthetalist = [dthetaH; dtheta1; dtheta2; dtheta3; dtheta4; dtheta5; dtheta6];
ddthetalist = [dthetaH; dtheta1; dtheta2; dtheta3; dtheta4; dtheta5; dtheta6];

g = [0; 0; -9.81];

% link positions relative to {s}
pH = [    L1x/2;      0;                -L1z/2 ];
p1 = [ L1x+L2/2;      0;                  -L1z ];
p2 = [   L1x+L2;      0;           -(L1z+L3/2) ];
p3 = [   L1x+L2;      0;        -(L1z+L3+L4/2) ];
p4 = [   L1x+L2;      0;     -(L1z+L3+L4+L5/2) ];
p5 = [   L1x+L2; -L6y/2; -(L1z+L3+L4+L5+L6z/2) ];

% link transformations relative to {s}
M_sH = RpToTrans(rotx(180, "deg"), pH);
M_s1 = RpToTrans(roty(90,  "deg"), p1);
M_s2 = RpToTrans(rotx(180, "deg"), p2);
M_s3 = RpToTrans(rotx(180, "deg"), p3);
M_s4 = RpToTrans(rotx(180, "deg"), p4);
M_s5 = RpToTrans(rotx(90,  "deg"), p5);

% link transformations i relative to i-1
M_0H  = inv(eye(4))*M_sH % {s} to hip
M_H1  = inv(M_sH)*M_s1   % hip to link1
M_12  = inv(M_s1)*M_s2   % link1 to link2
M_23  = inv(M_s2)*M_s3   % link2 to link3
M_34  = inv(M_s3)*M_s4   % link3 to link4
M_45  = inv(M_s4)*M_s5   % link4 to link5 (foot)

Mlist = cat(3, M_0H, M_H1, M_12, M_23, M_34, eye(4), eye(4), M_45);

% link masses and dimensions
mH = 0.75;
rH = 0.050;
hH = L1x;

m1 = 0.75;
r1 = 0.050;
h1 = L2;

m2 = 0.75;
r2 = 0.050;
h2 = L3/2;

m3 = 0.75;
r3 = 0.050;
h3 = L3/2;

m4 = 0.75;
r4 = 0.050;
h4 = L5;

m5 = 0.75;
r5 = 0.050;
h5 = L6y*2;

% spatial inertia matrices

% real links
function G = SpatialInertia(m, r, h, axis)
    % GETCYLINDERSPATIALINERTIA Computes the 6x6 spatial inertia matrix 
    % for a solid cylinder link at its Center of Mass (COM).
    %
    % Inputs:
    %   m    - Mass of the link (kg)
    %   r    - Radius of the cylinder (m)
    %   h    - Length / height of the cylinder (m)
    %   axis - (Optional) Longitudinal axis alignment ('x', 'y', or 'z'). 
    %          Defaults to 'z' if not specified.
    %
    % Output:
    %   G    - 6x6 spatial inertia matrix
    
    if nargin < 4
        axis = 'z'; % Default longitudinal axis
    end
    
    % Moments of inertia formulas
    transverse = (1/12) * m * (3 * r^2 + h^2);
    longitudinal = (1/2) * m * r^2;
    
    % Assign moments based on the cylinder's major axis orientation
    switch lower(axis)
        case 'x'
            Ixx = longitudinal;
            Iyy = transverse;
            Izz = transverse;
        case 'y'
            Ixx = transverse;
            Iyy = longitudinal;
            Izz = transverse;
        case 'z'
            Ixx = transverse;
            Iyy = transverse;
            Izz = longitudinal;
        otherwise
            error('Axis must be ''x'', ''y'', or ''z''.');
    end
    
    % 3x3 Rotational inertia matrix (about the COM)
    Ib = diag([Ixx, Iyy, Izz]);
    
    % 6x6 Spatial inertia matrix combining rotation and linear mass
    G = [Ib,           zeros(3, 3); 
         zeros(3, 3),  m * eye(3)];
end

G_H       = SpatialInertia(mH, rH, hH, 'z');     % Link H
G_1       = SpatialInertia(m1, r1, h1, 'z');       % Link 1
G_2       = SpatialInertia(m2, r2, h2, 'z');       % Link 2
G_3       = SpatialInertia(m3, r3, h3, 'z');       % Link 3
G_4       = SpatialInertia(m4, r4, h4, 'z');       % Link 4
G_virtual = SpatialInertia(1e-4, 0.01, 0.001, 'z');% Virtual Link (between S5 & S6)
G_6       = SpatialInertia(m5, r5, h5, 'z'); % Link 6 (to foot)

Glist = cat(3, G_H, G_1, G_2, G_3, G_4, G_virtual, G_6);

Slist = [SH, S1, S2, S3, S4, S5, S6];

taulist = InverseDynamics(thetalist, dthetalist, ddthetalist, g, Ftip, Mlist, Glist, Slist)


% PLOT (in meters) --------------------------------------------------------
figure(1);
clf;
hold on;
grid on;
axis equal;
xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
view(3);

% Compute current 3D positions of joints and end-effector
p0   = [0; 0; 0];                      
pH_h = T_sH * [qH; 1]; pH = pH_h(1:3); 
p1_h = T_s1 * [q1; 1]; p1 = p1_h(1:3); 
p2_h = T_s2 * [q2; 1]; p2 = p2_h(1:3); 
p3_h = T_s3 * [q3; 1]; p3 = p3_h(1:3); 
p4_h = T_s4 * [q4; 1]; p4 = p4_h(1:3); 
p5_h = T_s5 * [q5; 1]; p5 = p5_h(1:3); 
p6_h = T_s6 * [q6; 1]; p6 = p6_h(1:3); 
pse  = T_se(1:3, 4);                   

pts = [p0, pH, p1, p2, p3, p4, p5, p6, pse];

% Plot the robot links as a continuous 3D line
plot3(pts(1,:), pts(2,:), pts(3,:), '-k', 'LineWidth', 3);

% Plot joint markers as 3D points
plot3(pts(1,:), pts(2,:), pts(3,:), 'bo', 'MarkerSize', 8, 'MarkerFaceColor', 'b');


% --- PLOT END-EFFECTOR TIP FORCE (Ftip) ---
% Extract the linear force components (indices 4:6) from the spatial wrench Ftip
F_local = Ftip(4:6); 

% Rotate force vector from end-effector frame to the space frame {s}
R_se = T_se(1:3, 1:3);
F_world = R_se * F_local;

% Scale factor for visualization purposes (adjust if the arrow is too big/small)
scale_factor = 0.0005; % Adjusted smaller since 245.25N is a large magnitude in meters

quiver3(pse(1), pse(2), pse(3), ...
        F_world(1), F_world(2), F_world(3), ...
        scale_factor, 'Color', 'magenta', 'LineWidth', 2, 'MaxHeadSize', 0.5);
% -----------------------------------------

% Plot coordinate frames for {s} and {e} 
trplot(T_s,  'framelabel', 's', 'length', 0.05, "color", "y");
trplot(T_se, 'framelabel', 'e', 'length', 0.05, "color", "r");

title('Humanoid Left Leg FK & End-Effector Force (PoE)');
legend({'Links', 'Joints', 'Ftip Force Vector'}, 'Location', 'northeast');