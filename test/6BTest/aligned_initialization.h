#ifndef SIX_B_TEST_ALIGNED_INITIALIZATION_H
#define SIX_B_TEST_ALIGNED_INITIALIZATION_H

// Experiment-specific initialization. All state changes happen through Bullet
// joint/base APIs before the first physics step. No output-row correction.
struct AlignedInitialization
{
    int repeat = 0;
    double motionOnset = 0;
    std::array<double, 6> q{}, qd{};
    std::array<double, 7> cube{}, mount{}, wrist{}, predictedTracker{};

    void load(const fs::path& root, int trial)
    {
        repeat = trial;
        std::ostringstream name;
        name << "repeat_" << std::setw(2) << std::setfill('0') << trial << ".txt";
        std::ifstream input(root / "alignment_protocol" / name.str());
        input >> motionOnset;
        for (double& value : q) input >> value;
        for (double& value : qd) input >> value;
        for (double& value : cube) input >> value;
        for (double& value : mount) input >> value;
        for (double& value : wrist) input >> value;
        for (double& value : predictedTracker) input >> value;
        if (!input || !std::isfinite(motionOnset) || motionOnset < 0 || motionOnset > 3)
            throw std::runtime_error("invalid initialization protocol: " + name.str());
        for (const auto& values : {std::vector<double>(q.begin(), q.end()), std::vector<double>(qd.begin(), qd.end()),
                                  std::vector<double>(cube.begin(), cube.end()), std::vector<double>(mount.begin(), mount.end()),
                                  std::vector<double>(wrist.begin(), wrist.end()), std::vector<double>(predictedTracker.begin(), predictedTracker.end())})
            for (double value : values)
                if (!std::isfinite(value)) throw std::runtime_error("non-finite initialization value");
    }

    btTransform comFromTrackerTransform() const
    {
        // This is T_COM,tracker: post-multiply a world COM pose to obtain the
        // same named tracking frame on EVERY sample, not just the first row.
        return btTransform(btQuaternion(mount[3], mount[4], mount[5], mount[6]),
                           btVector3(mount[0], mount[1], mount[2]));
    }

    void setAndVerifyJoints(b3RobotSimulatorClientAPI_NoGUI& sim, int robot) const
    {
        for (int index = 0; index < 6; ++index)
        {
            b3JointInfo info;
            sim.getJointInfo(robot, index + 2, &info);
            if (std::string(info.m_jointName) != "m1n6s300_joint_" + std::to_string(index + 1))
                throw std::runtime_error("unexpected robot joint mapping");
            if (info.m_jointLowerLimit < info.m_jointUpperLimit &&
                (q[index] < info.m_jointLowerLimit || q[index] > info.m_jointUpperLimit))
                throw std::runtime_error("initial joint outside URDF limits");
            if (qd[index] != 0) throw std::runtime_error("this estimated protocol assumes zero joint velocities");
            // This repository's wrapper always returns false, even on success.
            // Check the actual state instead of trusting its return value.
            sim.resetJointState(robot, index + 2, q[index]);
            b3JointSensorState actual;
            if (!sim.getJointState(robot, index + 2, &actual) ||
                std::abs(actual.m_jointPosition - q[index]) > 1e-10 ||
                std::abs(actual.m_jointVelocity - qd[index]) > 1e-10)
                throw std::runtime_error("initial joint state readback failed");
        }
    }

    void audit(b3RobotSimulatorClientAPI_NoGUI& sim, int robot, int cubeId,
               const fs::path& directory, double commandStart) const
    {
        const btTransform mountTransform = comFromTrackerTransform();
        const auto actual = readState(sim, robot, cubeId, &mountTransform);
        const btVector3 error(actual[0] - wrist[0], actual[1] - wrist[1], actual[2] - wrist[2]);
        btQuaternion measured(wrist[3], wrist[4], wrist[5], wrist[6]);
        btQuaternion predicted(actual[3], actual[4], actual[5], actual[6]);
        const double angle = 2 * std::acos(std::clamp(std::abs(predicted.dot(measured)), 0., 1.));
        const btVector3 fkError(actual[0] - predictedTracker[0], actual[1] - predictedTracker[1], actual[2] - predictedTracker[2]);
        const btQuaternion expectedRotation(predictedTracker[3], predictedTracker[4], predictedTracker[5], predictedTracker[6]);
        const double fkAngle = 2 * std::acos(std::clamp(std::abs(predicted.dot(expectedRotation)), 0., 1.));
        if (fkError.length() > 1e-9 || fkAngle > 1e-6) throw std::runtime_error("URDF estimator and Bullet FK disagree");
        if (error.length() > 1e-3) throw std::runtime_error("Bullet initial tracking-point residual exceeds 1 mm");
        double cubeError = 0;
        for (int k = 0; k < 7; ++k) cubeError = std::max(cubeError, std::abs(actual[7 + k] - cube[k]));
        if (cubeError > 1e-10) throw std::runtime_error("cube initial pose readback failed");
        // Independent native check of the claimed missing observation: perturb
        // joint6 without stepping, measure link5, then restore the actual joint.
        sim.resetJointState(robot, 7, q[5] + .1);
        const auto perturbed = readState(sim, robot, cubeId, &mountTransform);
        sim.resetJointState(robot, 7, q[5]);
        b3JointSensorState restored;
        if (!sim.getJointState(robot, 7, &restored) || std::abs(restored.m_jointPosition - q[5]) > 1e-10)
            throw std::runtime_error("joint6 restoration failed");
        const btVector3 perturbation(perturbed[0] - actual[0], perturbed[1] - actual[1], perturbed[2] - actual[2]);
        const btQuaternion perturbedRotation(perturbed[3], perturbed[4], perturbed[5], perturbed[6]);
        const double perturbationAngle = 2 * std::acos(std::clamp(std::abs(predicted.dot(perturbedRotation)), 0., 1.));
        if (perturbation.length() > 1e-10 || perturbationAngle > 1e-6)
            throw std::runtime_error("unexpected link5 response to joint6 perturbation");

        std::ofstream json(directory / "initialization_audit.json");
        json << std::setprecision(17)
             << "{\n  \"repeat\": " << repeat
             << ",\n  \"joint_state_readback_pass\": true,"
             << "\n  \"wrist_position_error_m\": " << error.length()
             << ",\n  \"wrist_orientation_residual_rad\": " << angle
             << ",\n  \"urdf_vs_bullet_fk_position_error_m\": " << fkError.length()
             << ",\n  \"urdf_vs_bullet_fk_orientation_error_rad\": " << fkAngle
             << ",\n  \"joint6_test_perturbation_rad\": 0.1,"
             << "\n  \"joint6_tracking_position_change_m\": " << perturbation.length()
             << ",\n  \"joint6_tracking_orientation_change_rad\": " << perturbationAngle
             << ",\n  \"cube_initial_pose_max_abs_error\": " << cubeError
             << ",\n  \"inferred_motion_onset_s\": " << motionOnset
             << ",\n  \"command_start_s\": " << commandStart
             << ",\n  \"tracking_point\": \"API link6 (physical link5) COM with fixed configured tracker transform\","
             << "\n  \"initial_joints_are_measured\": false,"
             << "\n  \"joint6_observable\": false,"
             << "\n  \"hardware_extrinsics_verified\": false,"
             << "\n  \"command_start_is_measured\": false,"
             << "\n  \"strict_physical_alignment_verified\": false\n}\n";
        std::ofstream csv(directory / "initialization_readback.csv");
        csv << "quantity,index,requested,bullet_actual\n" << std::setprecision(17);
        for (int j = 0; j < 6; ++j)
        {
            b3JointSensorState state;
            sim.getJointState(robot, j + 2, &state);
            csv << "joint_q," << j + 1 << ',' << q[j] << ',' << state.m_jointPosition << '\n';
            csv << "joint_qd," << j + 1 << ',' << qd[j] << ',' << state.m_jointVelocity << '\n';
        }
        for (int k = 0; k < 7; ++k)
        {
            csv << "wrist_xyz_xyzw," << k << ',' << wrist[k] << ',' << actual[k] << '\n';
            csv << "cube_xyz_xyzw," << k << ',' << cube[k] << ',' << actual[7 + k] << '\n';
        }
    }
};

#endif
