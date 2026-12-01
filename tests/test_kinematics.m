classdef test_kinematics < matlab.unittest.TestCase
%TEST_KINEMATICS Unit tests verifying Lie-group kinematics & control helpers
%   against analytical identities and MATLAB Robotics System Toolbox built-ins.

    methods (TestClassSetup)
        function addRepoPaths(~)
            testDir = fileparts(mfilename('fullpath'));
            repoRoot = fileparts(testDir);
            run(fullfile(repoRoot, 'matlab', 'startup.m'));
        end
    end

    methods (Test)
        function testSkewAndSkewInv(testCase)
            v = [1.2; -0.7; 3.4];
            S = skew(v);
            testCase.verifyEqual(S + S', zeros(3), 'AbsTol', 1e-12);
            testCase.verifyEqual(skew_inv(S), v', 'AbsTol', 1e-12);
            testCase.verifyEqual(skew2(v), S * S, 'AbsTol', 1e-12);

            w = [-0.5; 2.1; 0.3];
            testCase.verifyEqual(S * w, cross(v, w), 'AbsTol', 1e-12);
        end

        function testMatexpVsAxang2rotmAndExpm(testCase)
            cases = {
                [1, 0, 0], 0.0
                [0, 1, 0], pi / 3
                [0.6, 0.8, 0], pi / 2
                [1, -2, 3] / norm([1, -2, 3]), pi
            };
            for k = 1:size(cases, 1)
                w = cases{k, 1};
                th = cases{k, 2};
                R_mat = Matexp(w, th);
                R_builtin = axang2rotm([w, th]);
                R_expm = expm(skew(w) * th);
                testCase.verifyEqual(R_mat, R_builtin, 'AbsTol', 1e-12);
                testCase.verifyEqual(R_mat, R_expm, 'AbsTol', 1e-12);
                testCase.verifyEqual(det(R_mat), 1.0, 'AbsTol', 1e-12);
            end
        end

        function testAxisAngRoundTripAndSingularities(testCase)
            % Identity (alpha = 0)
            [a0, th0] = AxisAng_R(eye(3));
            testCase.verifyEqual(th0, 0, 'AbsTol', 1e-12);
            testCase.verifyEqual(norm(a0), 1, 'AbsTol', 1e-12);

            % Rotation by pi (singularity)
            ax_pi = [0, 0.6, 0.8];
            R_pi = axang2rotm([ax_pi, pi]);
            [a_pi, th_pi] = AxisAng_R(R_pi);
            testCase.verifyEqual(th_pi, pi, 'AbsTol', 1e-10);
            testCase.verifyEqual(Matexp(a_pi, th_pi), R_pi, 'AbsTol', 1e-10);

            % General rotation
            R_gen = euler_R_ZYX(0.4, -0.7, 1.1, 'r');
            [a_g, th_g] = AxisAng_R(R_gen);
            testCase.verifyEqual(Matexp(a_g, th_g), R_gen, 'AbsTol', 1e-12);
        end

        function testEulerConversionsVsBuiltins(testCase)
            phi = 0.35; theta = -0.42; psi = 1.15;
            R = euler_R_ZYX(phi, theta, psi, 'r');
            testCase.verifyEqual(R, eul2rotm([psi, theta, phi], 'ZYX'), 'AbsTol', 1e-12);

            R_deg = euler_R_ZYX(rad2deg(phi), rad2deg(theta), rad2deg(psi), 'd');
            testCase.verifyEqual(R_deg, R, 'AbsTol', 1e-12);

            [phi_out, th_out, psi_out, R_rec] = euler_angles(R);
            testCase.verifyEqual([phi_out, th_out, psi_out], [phi, theta, psi], 'AbsTol', 1e-12);
            testCase.verifyEqual(R_rec, R, 'AbsTol', 1e-12);

            eul_r2e = R2e(R);
            testCase.verifyEqual(eul_r2e, [phi; theta; psi], 'AbsTol', 1e-12);

            R_zyz = euler_R_ZYZ(0.3, 0.8, -0.5, 'r');
            testCase.verifyEqual(R_zyz, eul2rotm([0.3, 0.8, -0.5], 'ZYZ'), 'AbsTol', 1e-12);
        end

        function testQuaternionConversionsVsBuiltins(testCase)
            rotations = {
                eye(3)
                euler_R_ZYX(0.4, -0.6, 1.2, 'r')
                euler_R_ZYX(2*pi/3, 2*pi/3, 2*pi/3, 'r')
                axang2rotm([0, 1, 0, pi])
            };
            for k = 1:numel(rotations)
                R = rotations{k};
                q = R_to_Q(R);
                testCase.verifyEqual(norm(q), 1.0, 'AbsTol', 1e-12);
                testCase.verifyEqual(Q_to_R(q), R, 'AbsTol', 1e-12);
                testCase.verifyEqual(quat2rotm(q), R, 'AbsTol', 1e-12);
            end
        end

        function testSE3TwistPoseLogExpAndAdjoint(testCase)
            % General screw pose
            p = [1; 1; 1]; a = [0; 0.6; 0.8]; alpha = pi/2; h = 1/pi;
            T = Screw_to_Pose(p, a, alpha, h);
            [Tw, w, v] = Pose_to_Twist(T);
            testCase.verifyEqual(Tw(4, :), [0, 0, 0, 0], 'AbsTol', 1e-12);
            testCase.verifyEqual(expm(Tw), T, 'AbsTol', 1e-11);
            testCase.verifyEqual(Twist_to_Pose(w, v), T, 'AbsTol', 1e-11);
            theta = norm(w);
            testCase.verifyEqual(Twist_to_Pose([w; v] / theta, theta), expm(Tw), 'AbsTol', 1e-11);

            % Pure translation (theta = 0)
            T_trans = [eye(3), [1.5; -2.0; 0.75]; 0, 0, 0, 1];
            [Tw_t, w_t, v_t] = Pose_to_Twist(T_trans);
            testCase.verifyEqual(w_t, zeros(3, 1), 'AbsTol', 1e-12);
            testCase.verifyEqual(v_t, [1.5; -2.0; 0.75], 'AbsTol', 1e-12);
            testCase.verifyEqual(Twist_to_Pose(w_t, v_t), T_trans, 'AbsTol', 1e-12);
            testCase.verifyEqual(expm(Tw_t), T_trans, 'AbsTol', 1e-12);

            % Adjoint similarity property: Adj(T) * Vb = Vs where [Vs] = T * [Vb] * T^-1
            Vb = [0.2; -0.4; 0.8; 1.1; -0.3; 0.5];
            Vs = Adj(T) * Vb;
            Vb_mat = [skew(Vb(1:3)), Vb(4:6); 0, 0, 0, 0];
            Vs_mat = T * Vb_mat / T;
            testCase.verifyEqual([skew_inv(Vs_mat(1:3,1:3))'; Vs_mat(1:3,4)], Vs, 'AbsTol', 1e-11);
        end

        function testVelocityTwistConversions(testCase)
            R_ab = euler_R_ZYX(0.2, -0.3, 0.5, 'r');
            r_ab = [1; -2; 3];
            w_ab_B = [0.4; -0.1; 0.6];
            w_ab_S = R_ab * w_ab_B;
            r_ab_d = [0.5; 1.2; -0.8];
            T_ab = [R_ab, r_ab; 0, 0, 0, 1];

            Vb = Body_V_TwC(w_ab_B, r_ab_d, R_ab);
            Vs = Sp_V_TwC(w_ab_S, r_ab, r_ab_d);
            testCase.verifyEqual(Adj(T_ab) * Vb, Vs, 'AbsTol', 1e-12);
        end

        function testCommonHelpersAndManipulatorPoE(testCase)
            testCase.verifyEqual(angdif(0.1, 2*pi - 0.1), 0.2, 'AbsTol', 1e-12);
            testCase.verifyEqual(angdif(-pi + 0.1, pi - 0.1), 0.2, 'AbsTol', 1e-12);
            testCase.verifyEqual(wrap2pi(-pi/2), 3*pi/2, 'AbsTol', 1e-12);
            testCase.verifyEqual(wrap2pi(2*pi), 2*pi, 'AbsTol', 1e-12);

            [T_sbf, J_sbS, J_sbB] = manipulator_poe_demo(1.0, 0.5, 0.5, 0.2, [0.2, 0.1, 0.05, pi/6]);
            testCase.verifyEqual(det(T_sbf(1:3, 1:3)), 1.0, 'AbsTol', 1e-12);
            testCase.verifyEqual(rank(J_sbS), 4);
            testCase.verifyEqual(rank(J_sbB), 4);
        end
    end
end
