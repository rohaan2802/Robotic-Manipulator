% NAO_SERIALLINK_DEMO 2-DOF Prismatic-Revolute (PR) arm using Corke Robotics Toolbox.
% Joint 1: Prismatic along Z (d in [0, 5] m, alpha = pi/2)
% Joint 2: Revolute about Z (a = 3 m)

L(1) = Link([0 2 0 pi/2 1], 'standard');
L(2) = Link([0 0 3 0    0], 'standard');
L(1).qlim = [0, 5];

arm = SerialLink(L, 'name', 'NAO_ROB');
disp(arm);

q_test = [4, 0.3];
T_fk = arm.fkine(q_test);
disp('Forward Kinematics T = arm.fkine([4, 0.3]):');
disp(T_fk);

arm.plot(q_test);
% Uncomment for interactive joint slider control:
% arm.teach(q_test);
