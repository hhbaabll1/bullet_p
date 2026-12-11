#include "b3RobotSimulatorClientAPI_NoGUI.h"
#include "b3RobotSimulatorClientAPI_InternalData.h"
#include "PhysicsClientC_API.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
constexpr int kJoints = 9;
constexpr double kCubeSide = 0.065;
constexpr double kCubeMass = 0.094;  // physical 2020 object, rather than old simulator's 0.020 kg
constexpr double kPi = 3.14159265358979323846;

struct RobotSample {
    int array_index, time_index;
    double timestamp_ms;
    std::array<double, kJoints> q, dq, torque, desired_torque, desired_position, kp, kd;
};
struct CameraSample {
    int index;
    double timestamp_ms;
    std::array<double, 3> position;
    std::array<double, 4> quaternion;
    double confidence;
};

std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> fields;
    std::stringstream ss(line);
    std::string field;
    while (std::getline(ss, field, ',')) fields.push_back(field);
    return fields;
}
std::vector<RobotSample> load_robot(const fs::path& file) {
    std::ifstream in(file);
    if (!in) throw std::runtime_error("Cannot open " + file.string());
    std::string line;
    std::getline(in, line);
    std::vector<RobotSample> samples;
    while (std::getline(in, line)) {
        const auto f = split_csv(line);
        if (f.size() != 3 + 7*kJoints) throw std::runtime_error("Invalid robot.csv row; run export_rrc10161.py again");
        RobotSample s{};
        s.array_index = std::stoi(f[0]);
        s.time_index = std::stoi(f[1]);
        s.timestamp_ms = std::stod(f[2]);
        for (int j = 0; j < kJoints; ++j) {
            s.q[j] = std::stod(f[3+j]);
            s.dq[j] = std::stod(f[3+kJoints+j]);
            s.torque[j] = std::stod(f[3+2*kJoints+j]);
            s.desired_torque[j] = std::stod(f[3+3*kJoints+j]);
            s.desired_position[j] = std::stod(f[3+4*kJoints+j]);
            s.kp[j] = std::stod(f[3+5*kJoints+j]);
            s.kd[j] = std::stod(f[3+6*kJoints+j]);
        }
        if (s.array_index != static_cast<int>(samples.size())) throw std::runtime_error("Robot indices are not consecutive");
        if (!samples.empty() && s.timestamp_ms <= samples.back().timestamp_ms) throw std::runtime_error("Robot time is not increasing");
        samples.push_back(s);
    }
    if (samples.size() < 2) throw std::runtime_error("Empty robot record");
    return samples;
}
std::vector<CameraSample> load_camera(const fs::path& file) {
    std::ifstream in(file);
    if (!in) throw std::runtime_error("Cannot open " + file.string());
    std::string line;
    std::getline(in, line);
    std::vector<CameraSample> samples;
    while (std::getline(in, line)) {
        const auto f = split_csv(line);
        if (f.size() != 10) throw std::runtime_error("Invalid camera.csv row");
        CameraSample s{};
        s.index = std::stoi(f[0]);
        s.timestamp_ms = std::stod(f[1]);
        for (int k = 0; k < 3; ++k) s.position[k] = std::stod(f[2+k]);
        for (int k = 0; k < 4; ++k) s.quaternion[k] = std::stod(f[5+k]);
        s.confidence = std::stod(f[9]);
        if (s.index != static_cast<int>(samples.size())) throw std::runtime_error("Camera indices are not consecutive");
        if (!samples.empty() && s.timestamp_ms <= samples.back().timestamp_ms) throw std::runtime_error("Camera time is not increasing");
        samples.push_back(s);
    }
    if (samples.empty()) throw std::runtime_error("Empty camera record");
    return samples;
}

// Bullet's public C++ resetJointState wrapper only sets position. This adapter
// uses the same in-process Bullet C API to initialize the measured velocity too.
class NativeBulletClient final : public b3RobotSimulatorClientAPI_NoGUI {
public:
    void reset_joint_state(int body, int joint, double q, double dq) {
        auto* h = m_data->m_physicsClientHandle;
        auto cmd = b3CreatePoseCommandInit(h, body);
        // These Bullet C API setters return 0 even on success.
        b3CreatePoseCommandSetJointPosition(h, cmd, joint, q);
        b3CreatePoseCommandSetJointVelocity(h, cmd, joint, dq);
        b3SubmitClientCommandAndWaitStatus(h, cmd);
    }
    void set_joint_damping(int body, int joint, double damping) {
        auto* h = m_data->m_physicsClientHandle;
        auto cmd = b3InitChangeDynamicsInfo(h);
        b3ChangeDynamicsInfoSetJointDamping(cmd, body, joint, damping);
        b3SubmitClientCommandAndWaitStatus(h, cmd);
    }
    void set_max_joint_velocity(int body, double velocity) {
        auto* h = m_data->m_physicsClientHandle;
        auto cmd = b3InitChangeDynamicsInfo(h);
        b3ChangeDynamicsInfoSetMaxJointVelocity(cmd, body, velocity);
        b3SubmitClientCommandAndWaitStatus(h, cmd);
    }
};

int static_mesh(NativeBulletClient& sim, const fs::path& path, bool concave) {
    if (!fs::exists(path)) throw std::runtime_error("Missing stage mesh: " + path.string());
    auto path_string = path.string();
    b3RobotSimulatorCreateCollisionShapeArgs shape;
    shape.m_fileName = path_string.data();
    shape.m_flags = concave ? GEOM_FORCE_CONCAVE_TRIMESH : 0;
    const int shape_id = sim.createCollisionShape(GEOM_MESH, shape);
    if (shape_id < 0) throw std::runtime_error("Could not create stage collision mesh: " + path.string());
    b3RobotSimulatorCreateMultiBodyArgs body;
    body.m_baseCollisionShapeIndex = shape_id;
    const int id = sim.createMultiBody(body);
    if (id < 0) throw std::runtime_error("Could not create stage body");
    return id;
}

void write_vector(std::ostream& out, const btVector3& v) {
    out << ',' << v.x() << ',' << v.y() << ',' << v.z();
}
void write_quaternion(std::ostream& out, const btQuaternion& q) {
    out << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
}
double orientation_error(const btQuaternion& a, const CameraSample& b) {
    const double dot = std::abs(a.x()*b.quaternion[0] + a.y()*b.quaternion[1]
                               + a.z()*b.quaternion[2] + a.w()*b.quaternion[3]);
    return 2.0*std::acos(std::clamp(dot, 0.0, 1.0));
}

int main(int argc, char** argv) {
    try {
        fs::path root = fs::absolute(fs::path(argv[0])).parent_path().parent_path();
        fs::path out;
        int max_steps = 0;
        bool contact_diagnostics = false;
        double cube_mass = kCubeMass;
        double cube_friction = 1.0;
        double tip_friction = -1.0;  // negative means Bullet's URDF/default value
        std::string control = "closed_loop";
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--root" && i+1 < argc) root = fs::absolute(argv[++i]);
            else if (arg == "--out" && i+1 < argc) out = fs::absolute(argv[++i]);
            else if (arg == "--max-steps" && i+1 < argc) max_steps = std::stoi(argv[++i]);
            else if (arg == "--control" && i+1 < argc) control = argv[++i];
            else if (arg == "--cube-mass" && i+1 < argc) cube_mass = std::stod(argv[++i]);
            else if (arg == "--cube-friction" && i+1 < argc) cube_friction = std::stod(argv[++i]);
            else if (arg == "--tip-friction" && i+1 < argc) tip_friction = std::stod(argv[++i]);
            else if (arg == "--contact-diagnostics") contact_diagnostics = true;
            else throw std::runtime_error("Usage: test_bullet_native [--root DIR] [--out DIR] [--max-steps N] [--control closed_loop|replay_applied] [--cube-mass KG] [--cube-friction MU] [--tip-friction MU] [--contact-diagnostics]");
        }
        if (control != "closed_loop" && control != "replay_applied") throw std::runtime_error("Invalid control mode");
        if (!(cube_mass > 0 && cube_friction >= 0 && tip_friction >= -1)) throw std::runtime_error("Invalid mass/friction parameter");
        const std::string backend = control == "closed_loop" ? "bullet_native_cpp_closed_loop" : "bullet_native_cpp_open_loop";
        if (out.empty()) out = root / (control == "closed_loop" ? "results/bullet_closed_loop" : "results/bullet_native");
        fs::create_directories(out);
        const auto robot = load_robot(root / "inputs/robot.csv");
        const auto camera = load_camera(root / "inputs/camera.csv");
        const auto first_cam = std::lower_bound(camera.begin(), camera.end(), robot.front().timestamp_ms,
            [](const CameraSample& s, double t) { return s.timestamp_ms < t; });
        if (first_cam == camera.end()) throw std::runtime_error("Robot and camera records do not overlap");
        const auto first_robot = std::lower_bound(robot.begin(), robot.end(), first_cam->timestamp_ms,
            [](const RobotSample& s, double t) { return s.timestamp_ms < t; });
        if (first_robot == robot.end() || first_robot+1 == robot.end()) throw std::runtime_error("No robot steps after first camera frame");
        const size_t robot_start = first_robot - robot.begin();
        const size_t camera_start = first_cam - camera.begin();
        const size_t robot_end = max_steps > 0 ? std::min(robot.size(), robot_start+size_t(max_steps)) : robot.size();

        NativeBulletClient sim;
        if (!sim.connect(eCONNECT_DIRECT)) throw std::runtime_error("Bullet direct connection failed");
        sim.resetSimulation();
        sim.setGravity(btVector3(0, 0, -9.81));
        sim.setNumSolverIterations(50);
        b3RobotSimulatorSetPhysicsEngineParameters params;
        params.m_deterministicOverlappingPairs = 1;
        sim.setPhysicsEngineParameter(params);

        b3RobotSimulatorCreateCollisionShapeArgs plane_shape;
        plane_shape.m_planeNormal = btVector3(0, 0, 1);
        const int plane_collision = sim.createCollisionShape(GEOM_PLANE, plane_shape);
        b3RobotSimulatorCreateMultiBodyArgs plane_body;
        plane_body.m_baseCollisionShapeIndex = plane_collision;
        if (sim.createMultiBody(plane_body) < 0) throw std::runtime_error("Plane creation failed");

        const fs::path properties = root / "rrc_simulation-master/python/rrc_simulation/robot_properties_fingers";
        const fs::path urdf = properties / "urdf/pro/trifingerpro.urdf";
        if (!fs::exists(urdf)) throw std::runtime_error("Missing TriFingerPro URDF: " + urdf.string());
        sim.setAdditionalSearchPath(properties.string());
        b3RobotSimulatorLoadUrdfFileArgs urdf_args;
        urdf_args.m_forceOverrideFixedBase = true;
        urdf_args.m_useMultiBody = true;
        urdf_args.m_flags = URDF_USE_INERTIA_FROM_FILE | URDF_USE_SELF_COLLISION;
        const int finger = sim.loadURDF(urdf.string(), urdf_args);
        if (finger < 0) throw std::runtime_error("TriFingerPro URDF load failed");
        std::array<int,kJoints> joint_ids{};
        std::vector<int> tip_ids;
        std::vector<std::string> joint_names;
        for (int j = 0; j < sim.getNumJoints(finger); ++j) {
            b3JointInfo info{};
            if (!sim.getJointInfo(finger, j, &info)) throw std::runtime_error("getJointInfo failed");
            if (info.m_jointType == eRevoluteType) {
                if (joint_names.size() >= kJoints) throw std::runtime_error("More than 9 revolute joints");
                joint_ids[joint_names.size()] = j;
                joint_names.emplace_back(info.m_jointName);
            }
            if (std::string(info.m_linkName).find("finger_tip_link_") == 0) tip_ids.push_back(j);
        }
        if (joint_names.size() != kJoints) throw std::runtime_error("Expected exactly 9 revolute joints");
        if (tip_ids.size() != 3) throw std::runtime_error("Expected exactly 3 fingertip collision links");
        for (int j = 0; j < kJoints; ++j) {
            sim.reset_joint_state(finger, joint_ids[j], first_robot->q[j], first_robot->dq[j]);
            b3RobotSimulatorChangeDynamicsArgs dynamics;
            dynamics.m_restitution = 0.8;
            dynamics.m_lateralFriction = 0.1;
            dynamics.m_spinningFriction = 0.1;
            dynamics.m_rollingFriction = 0.1;
            dynamics.m_linearDamping = 0.5;
            dynamics.m_angularDamping = 0.5;
            dynamics.m_contactStiffness = 0.1;
            dynamics.m_contactDamping = 0.05;
            if (!sim.changeDynamics(finger, joint_ids[j], dynamics)) throw std::runtime_error("changeDynamics failed");
            sim.set_joint_damping(finger, joint_ids[j], 0.0);
        }
        sim.set_max_joint_velocity(finger, 10.0);
        if (tip_friction >= 0) {
            for (int tip : tip_ids) {
                b3RobotSimulatorChangeDynamicsArgs tip_dynamics;
                tip_dynamics.m_lateralFriction = tip_friction;
                if (!sim.changeDynamics(finger, tip, tip_dynamics)) throw std::runtime_error("Fingertip friction override failed");
            }
        }
        std::array<double,kJoints> zeros{};
        b3RobotSimulatorJointMotorArrayArgs disable_motors(CONTROL_MODE_VELOCITY, kJoints);
        disable_motors.m_jointIndices = joint_ids.data();
        disable_motors.m_targetVelocities = zeros.data();
        disable_motors.m_forces = zeros.data();
        if (!sim.setJointMotorControlArray(finger, disable_motors)) throw std::runtime_error("Could not disable default motors");

        const auto meshes = properties / "meshes/stl";
        const int table = static_mesh(sim, meshes / "trifinger_table_without_border.stl", false);
        const int boundary = static_mesh(sim, meshes / "high_table_boundary.stl", true);
        (void)table; (void)boundary;
        b3RobotSimulatorCreateCollisionShapeArgs cube_shape;
        cube_shape.m_halfExtents = btVector3(kCubeSide/2, kCubeSide/2, kCubeSide/2);
        const int cube_collision = sim.createCollisionShape(GEOM_BOX, cube_shape);
        if (cube_collision < 0) throw std::runtime_error("Cube collision shape failed");
        b3RobotSimulatorCreateMultiBodyArgs cube_body;
        cube_body.m_baseMass = cube_mass;
        cube_body.m_baseCollisionShapeIndex = cube_collision;
        cube_body.m_basePosition = btVector3(first_cam->position[0], first_cam->position[1], first_cam->position[2]);
        cube_body.m_baseOrientation = btQuaternion(first_cam->quaternion[0], first_cam->quaternion[1],
                                                   first_cam->quaternion[2], first_cam->quaternion[3]);
        const int cube = sim.createMultiBody(cube_body);
        if (cube < 0) throw std::runtime_error("Cube creation failed");
        b3RobotSimulatorChangeDynamicsArgs cube_dynamics;
        cube_dynamics.m_lateralFriction = cube_friction;
        cube_dynamics.m_spinningFriction = 0.001;
        cube_dynamics.m_restitution = 0;
        if (!sim.changeDynamics(cube, -1, cube_dynamics)) throw std::runtime_error("Cube dynamics failed");

        std::ofstream joints(out / "joints.csv"), trajectory(out / "trajectory.csv");
        if (!joints || !trajectory) throw std::runtime_error("Could not open output CSVs");
        joints << std::setprecision(17);
        trajectory << std::setprecision(17);
        joints << "backend,robot_index,time_s,real_time_ms";
        for (int j=0;j<kJoints;++j) joints << ",real_q_" << j;
        for (int j=0;j<kJoints;++j) joints << ",sim_q_" << j;
        for (int j=0;j<kJoints;++j) joints << ",real_dq_" << j;
        for (int j=0;j<kJoints;++j) joints << ",sim_dq_" << j;
        for (int j=0;j<kJoints;++j) joints << ",applied_torque_" << j;
        for (int j=0;j<kJoints;++j) joints << ",sim_applied_torque_" << j;
        joints << '\n';
        trajectory << "backend,camera_index,robot_index,time_s,real_time_ms,real_x,real_y,real_z,real_qx,real_qy,real_qz,real_qw,sim_x,sim_y,sim_z,sim_qx,sim_qy,sim_qz,sim_qw,position_error_m,orientation_error_rad,confidence,sim_vx,sim_vy,sim_vz,sim_wx,sim_wy,sim_wz,finger_cube_contacts,finger_cube_normal_N,table_cube_contacts,table_cube_normal_N\n";

        double sum_pos2=0, sum_ori2=0, last_pos=0, last_ori=0;
        size_t compared=0, camera_index=camera_start;
        auto sim_q = first_robot->q;
        auto sim_dq = first_robot->dq;
        constexpr double max_torque = 0.396;
        constexpr double safety_kd[3] = {0.09, 0.09, 0.05};
        for (size_t i=robot_start; i+1<robot_end; ++i) {
            const double dt=(robot[i+1].timestamp_ms-robot[i].timestamp_ms)/1000.0;
            if (!(dt >= 0.0005 && dt <= 0.01)) throw std::runtime_error("Invalid robot interval at index " + std::to_string(i));
            sim.setTimeStep(dt);
            std::array<double,kJoints> action{};
            for (int j=0;j<kJoints;++j) {
                if (control == "replay_applied") {
                    action[j] = robot[i].torque[j];
                } else {
                    double commanded = robot[i].desired_torque[j];
                    if (std::isfinite(robot[i].desired_position[j])) {
                        commanded += robot[i].kp[j]*(robot[i].desired_position[j]-sim_q[j])
                                   - robot[i].kd[j]*sim_dq[j];
                    }
                    // Order reconstructed from RRC2020's recorded post-control
                    // torques: clip, subtract per-joint velocity damping, clip.
                    action[j] = std::clamp(std::clamp(commanded,-max_torque,max_torque)
                                           - safety_kd[j%3]*sim_dq[j],-max_torque,max_torque);
                }
                if (!std::isfinite(action[j])) throw std::runtime_error("Nonfinite motor torque");
            }
            b3RobotSimulatorJointMotorArrayArgs torque_args(CONTROL_MODE_TORQUE, kJoints);
            torque_args.m_jointIndices = joint_ids.data();
            torque_args.m_forces = action.data();
            if (!sim.setJointMotorControlArray(finger, torque_args)) throw std::runtime_error("Torque command failed");
            sim.stepSimulation();
            const auto& ref=robot[i+1];
            const double elapsed=(ref.timestamp_ms-robot[robot_start].timestamp_ms)/1000.0;
            for (int j=0;j<kJoints;++j) {
                b3JointSensorState state{};
                if (!sim.getJointState(finger,joint_ids[j],&state)) throw std::runtime_error("getJointState failed");
                sim_q[j]=state.m_jointPosition; sim_dq[j]=state.m_jointVelocity;
            }
            joints << backend << ',' << ref.time_index << ',' << elapsed << ',' << ref.timestamp_ms;
            for (double v:ref.q) joints << ',' << v;
            for (double v:sim_q) joints << ',' << v;
            for (double v:ref.dq) joints << ',' << v;
            for (double v:sim_dq) joints << ',' << v;
            for (double v:robot[i].torque) joints << ',' << v;
            for (double v:action) joints << ',' << v;
            joints << '\n';
            while (camera_index<camera.size() && camera[camera_index].timestamp_ms<=ref.timestamp_ms) {
                const auto& obs=camera[camera_index];
                btVector3 pos, vel, omega;
                btQuaternion quat;
                if (!sim.getBasePositionAndOrientation(cube,pos,quat) || !sim.getBaseVelocity(cube,vel,omega))
                    throw std::runtime_error("Cube pose/velocity query failed");
                const double dx=pos.x()-obs.position[0],dy=pos.y()-obs.position[1],dz=pos.z()-obs.position[2];
                last_pos=std::sqrt(dx*dx+dy*dy+dz*dz);
                last_ori=orientation_error(quat,obs);
                if (std::isfinite(last_pos) && std::isfinite(last_ori)) {
                    sum_pos2+=last_pos*last_pos; sum_ori2+=last_ori*last_ori; ++compared;
                }
                int finger_contact_count = -1, table_contact_count = -1;
                double finger_normal = -1, table_normal = -1;
                if (contact_diagnostics) {
                    b3RobotSimulatorGetContactPointsArgs finger_query;
                    finger_query.m_bodyUniqueIdA = finger;
                    finger_query.m_bodyUniqueIdB = cube;
                    b3ContactInformation finger_contacts{};
                    if (!sim.getContactPoints(finger_query, &finger_contacts)) throw std::runtime_error("Finger/cube contact query failed");
                    finger_contact_count = finger_contacts.m_numContactPoints;
                    finger_normal = 0;
                    for (int c=0;c<finger_contact_count;++c) finger_normal += finger_contacts.m_contactPointData[c].m_normalForce;
                    b3RobotSimulatorGetContactPointsArgs table_query;
                    table_query.m_bodyUniqueIdA = table;
                    table_query.m_bodyUniqueIdB = cube;
                    b3ContactInformation table_contacts{};
                    if (!sim.getContactPoints(table_query, &table_contacts)) throw std::runtime_error("Table/cube contact query failed");
                    table_contact_count = table_contacts.m_numContactPoints;
                    table_normal = 0;
                    for (int c=0;c<table_contact_count;++c) table_normal += table_contacts.m_contactPointData[c].m_normalForce;
                }
                trajectory << backend << ',' << obs.index << ',' << ref.time_index << ',' << elapsed << ',' << obs.timestamp_ms;
                for (double v:obs.position) trajectory << ',' << v;
                for (double v:obs.quaternion) trajectory << ',' << v;
                write_vector(trajectory,pos); write_quaternion(trajectory,quat);
                trajectory << ',' << last_pos << ',' << last_ori << ',' << obs.confidence;
                write_vector(trajectory,vel); write_vector(trajectory,omega);
                trajectory << ',' << finger_contact_count << ',' << finger_normal
                           << ',' << table_contact_count << ',' << table_normal;
                trajectory << '\n';
                ++camera_index;
            }
            if ((i-robot_start+1)%10000==0) std::cerr << "Completed " << (i-robot_start+1) << " steps\n";
        }
        std::ofstream summary(out / "summary.json");
        summary << std::setprecision(17)
                << "{\n  \"backend\": \"" << backend << "\",\n  \"control_mode\": \"" << control << "\",\n  \"episode\": \"RRC2020_phase2_level4_10161\",\n"
                << "  \"robot_start_index\": " << robot_start << ",\n  \"camera_start_index\": " << camera_start
                << ",\n  \"robot_end_index_exclusive\": " << robot_end << ",\n  \"steps\": " << robot_end-robot_start-1
                << ",\n  \"camera_frames\": " << camera_index-camera_start
                << ",\n  \"cube_mass_kg\": " << cube_mass << ",\n  \"cube_side_m\": " << kCubeSide
                << ",\n  \"cube_friction\": " << cube_friction << ",\n  \"tip_friction_override\": " << tip_friction
                << ",\n  \"contact_diagnostics\": " << (contact_diagnostics ? "true" : "false")
                << ",\n  \"position_rmse_m\": " << (compared ? std::sqrt(sum_pos2/compared) : 0)
                << ",\n  \"orientation_rmse_rad\": " << (compared ? std::sqrt(sum_ori2/compared) : 0)
                << ",\n  \"final_position_error_m\": " << last_pos
                << ",\n  \"final_orientation_error_rad\": " << last_ori
                << ",\n  \"compared_frames\": " << compared << ",\n  \"joint_names\": [";
        for (size_t j=0;j<joint_names.size();++j) summary << (j?", ":"") << '"' << joint_names[j] << '"';
        summary << "]\n}\n";
        std::cout << "Completed " << robot_end-robot_start-1 << " steps, " << camera_index-camera_start
                  << " camera frames. Position RMSE " << (compared ? std::sqrt(sum_pos2/compared) : 0)
                  << " m; orientation RMSE " << (compared ? std::sqrt(sum_ori2/compared) : 0) << " rad\n";
        sim.disconnect();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "ERROR: " << e.what() << '\n';
        return 1;
    }
}
