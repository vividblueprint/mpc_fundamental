#include <ament_index_cpp/get_package_share_directory.hpp>
#include <mujoco/mujoco.h>

#ifdef MPC_MUJOCO_VIEWER
#include <GLFW/glfw3.h>
#endif

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include "mpc_fundamental/mvrgo_names.hpp"
#include "mpc_fundamental/walking_mpc.hpp"

namespace
{
using namespace mpc_fundamental;
using RowJacobian = Eigen::Matrix<mjtNum, 3, Eigen::Dynamic, Eigen::RowMajor>;
using RowRotation = Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>;

struct Joint
{
    int qpos;
    int dof;
    double target;
    double effortLimit;
};

struct Leg
{
    int footBody;
    int pad;
    std::array<Joint, 3> joints;
    std::array<int, 3> motors;
    Joint rotor;
    Joint crank;
    Joint rod;
};

class LinkagePlant
{
public:
    explicit LinkagePlant(const std::string& path)
        : model_(loadModel(path), mj_deleteModel),
          data_(mj_makeData(model_.get()), mj_deleteData),
          jacobian_(3, model_->nv),
          generalizedTorque_(model_->nv)
    {
        if (!data_)
            throw std::runtime_error("Cannot allocate MuJoCo data");

        base_ = find(mjOBJ_BODY, "base");
        const int floating = find(mjOBJ_JOINT, "floating_base");
        if (model_->jnt_type[floating] != mjJNT_FREE || model_->nu != 12)
            throw std::runtime_error("Expected the MVRGO floating base and twelve linkage motors");

        rootQpos_ = model_->jnt_qposadr[floating];
        ground_ = find(mjOBJ_GEOM, "ground");
        if (model_->geom_type[ground_] != mjGEOM_PLANE)
            throw std::runtime_error("Expected a flat ground plane");

        const std::array<std::string, 3> names{"hip", "thigh", "calf"};
        const std::array<double, 3> limits{60.0, 60.0, 40.0};
        for (std::size_t i = 0; i < legs_.size(); ++i)
        {
            auto& leg = legs_[i];
            const auto& foot = mvrgoFeet[i];
            const auto prefix = foot.substr(0, 2);
            leg.footBody = find(mjOBJ_BODY, foot);
            leg.pad = find(mjOBJ_GEOM, foot + "_collision");
            if (model_->geom_type[leg.pad] != mjGEOM_SPHERE)
                throw std::runtime_error("Expected spherical foot pad for " + foot);
            for (std::size_t k = 0; k < names.size(); ++k)
            {
                const auto name = prefix + "_" + names[k];
                leg.joints[k] = joint(name, mvrgoStanceAngles[k], limits[k]);
                leg.motors[k] = find(mjOBJ_ACTUATOR, name + "_motor");
                const int hinge = find(mjOBJ_JOINT, name + (k == 2 ? "_rotor_joint" : "_joint"));
                const auto motor = leg.motors[k];
                if (model_->actuator_trntype[motor] != mjTRN_JOINT ||
                    model_->actuator_trnid[2 * motor] != hinge ||
                    model_->actuator_gear[6 * motor] == 0.0)
                    throw std::runtime_error("Unexpected motor transmission for " + name);
            }
            leg.rotor = joint(prefix + "_calf_rotor", rotorPerCalf * mvrgoStanceAngles[2]);
            leg.crank = joint(prefix + "_calf_crank", mvrgoStanceAngles[2]);
            leg.rod = joint(prefix + "_calf_rod", -mvrgoStanceAngles[2]);
        }

        for (const auto& leg : legs_)
        {
            for (const auto& actuatorJoint : leg.joints)
                data_->qpos[actuatorJoint.qpos] = actuatorJoint.target;
            for (const auto& passiveJoint : {leg.rotor, leg.crank, leg.rod})
                data_->qpos[passiveJoint.qpos] = passiveJoint.target;
        }
        mj_forward(model(), data());
        double lowest = contactPoint(legs_.front()).z();
        for (const auto& leg : legs_)
            lowest = std::min(lowest, contactPoint(leg).z());

        // Start at the ground surface using the pad radius, not the foot center.
        data_->qpos[rootQpos_ + 2] += data_->geom_xpos[3 * ground_ + 2] - lowest;
        mj_forward(model(), data());
    }

    const mjModel* model() const { return model_.get(); }
    mjData* data() { return data_.get(); }
    double time() const { return data_->time; }

    StandingModel nominal() const
    {
        StandingModel robot{mj_getTotalmass(model()), com(), Eigen::Matrix3d::Zero(), {}};
        for (int body = 1; body < model_->nbody; ++body)
        {
            const Eigen::Map<const RowRotation> axes(data_->ximat + 9 * body);
            const Eigen::Vector3d principal = readVector(model_->body_inertia + 3 * body);
            const Eigen::Vector3d offset = readVector(data_->xipos + 3 * body) - robot.com;
            robot.inertia += axes * principal.asDiagonal() * axes.transpose() +
                model_->body_mass[body] * (offset.squaredNorm() * Eigen::Matrix3d::Identity() -
                                           offset * offset.transpose());
        }
        for (std::size_t i = 0; i < legs_.size(); ++i)
            robot.feet[i] = contactPoint(legs_[i]);
        if (robot.inertia.llt().info() != Eigen::Success)
            throw std::runtime_error("Invalid nominal inertia in the linkage model");
        return robot;
    }

    State observe(const StandingModel& reference)
    {
        State x;
        const Eigen::Map<const RowRotation> R(data_->xmat + 9 * base_);
        x.head<3>() = com() - reference.com;
        x.segment<3>(3) << std::atan2(R(2, 1), R(2, 2)),
            std::atan2(-R(2, 0), std::hypot(R(0, 0), R(1, 0))),
            std::atan2(R(1, 0), R(0, 0));

        const Eigen::Map<const Eigen::VectorXd> qvel(data_->qvel, model_->nv);
        mj_jacSubtreeCom(model(), data(), jacobian_.data(), base_);
        x.segment<3>(6) = jacobian_ * qvel;
        mj_jacBody(model(), data(), nullptr, jacobian_.data(), base_);
        x.tail<3>() = jacobian_ * qvel;
        return x;
    }

    FootPositions feet() const
    {
        FootPositions positions;
        for (std::size_t i = 0; i < legs_.size(); ++i)
            positions[i] = contactPoint(legs_[i]);
        return positions;
    }

    void step(const Forces& footForces, double pushForce, bool walking,
              int swingFoot = -1, const SwingState& swing = {})
    {
        // Full model bias minus the desired external force at the feet.
        generalizedTorque_ = Eigen::Map<const Eigen::VectorXd>(data_->qfrc_bias, model_->nv);
        for (std::size_t i = 0; i < legs_.size(); ++i)
        {
            const auto& leg = legs_[i];
            const Eigen::Vector3d point = contactPoint(leg);
            mj_jac(model(), data(), jacobian_.data(), nullptr, point.data(), leg.footBody);
            if (static_cast<int>(i) == swingFoot)
            {
                const Eigen::Map<const Eigen::VectorXd> qvel(data_->qvel, model_->nv);
                const Eigen::Vector3d velocity = jacobian_ * qvel;
                const Eigen::Vector3d trackingForce =
                    2100.0 * (swing.position - point) + 45.0 * (swing.velocity - velocity);
                generalizedTorque_.noalias() += jacobian_.transpose() * trackingForce;
            }
            else
                generalizedTorque_.noalias() -= jacobian_.transpose() * footForces.segment<3>(3 * i);
        }

        for (const auto& leg : legs_)
        {
            for (std::size_t k = 0; k < leg.joints.size(); ++k)
            {
                const auto& j = leg.joints[k];
                double torque = generalizedTorque_(j.dof);
                double transmission = 1.0;
                if (k == 2)
                {
                    // Reduce through the linkage by virtual work, then drive the rotor.
                    torque += rotorPerCalf * generalizedTorque_(leg.rotor.dof) +
                              generalizedTorque_(leg.crank.dof) - generalizedTorque_(leg.rod.dof);
                    transmission = rotorPerCalf;
                }
                const double kp = walking ? 11.0 : 65.0;
                const double kd = walking ? 3.0 : 4.0;
                torque += kp * (j.target - data_->qpos[j.qpos]) - kd * data_->qvel[j.dof];
                torque = std::clamp(torque, -j.effortLimit, j.effortLimit);

                const int motor = leg.motors[k];
                const double command = torque / (transmission * model_->actuator_gear[6 * motor]);
                data_->ctrl[motor] = model_->actuator_ctrllimited[motor]
                    ? std::clamp(command, model_->actuator_ctrlrange[2 * motor],
                                         model_->actuator_ctrlrange[2 * motor + 1])
                    : command;
            }
        }

        const double lastTime = time();
        data_->xfrc_applied[6 * base_] = pushForce;
        mj_step(model(), data());
        // Refresh state- and contact-dependent fields at the new sample time.
        mj_forward(model(), data());
        if (time() <= lastTime)
            throw std::runtime_error("MuJoCo reset or failed to advance");
    }

    bool nonFootGroundContact() const
    {
        for (int i = 0; i < data_->ncon; ++i)
        {
            const auto& contact = data_->contact[i];
            if (contact.efc_address < 0 ||
                (contact.geom[0] != ground_ && contact.geom[1] != ground_))
                continue;
            const int other = contact.geom[contact.geom[0] == ground_ ? 1 : 0];
            if (std::none_of(legs_.begin(), legs_.end(),
                             [other](const Leg& leg) { return leg.pad == other; }))
                return true;
        }
        return false;
    }

    Eigen::Vector4d measuredLoads() const
    {
        Eigen::Vector4d loads = Eigen::Vector4d::Zero();
        for (int i = 0; i < data_->ncon; ++i)
        {
            const auto& contact = data_->contact[i];
            for (std::size_t foot = 0; foot < legs_.size(); ++foot)
            {
                const int pad = legs_[foot].pad;
                const bool padIsSecond = contact.geom[0] == ground_ && contact.geom[1] == pad;
                const bool padIsFirst = contact.geom[0] == pad && contact.geom[1] == ground_;
                if (padIsSecond || padIsFirst)
                {
                    mjtNum wrench[6]{};
                    mj_contactForce(model(), data_.get(), i, wrench);
                    const Eigen::Map<const RowRotation> axes(contact.frame);
                    const Eigen::Vector3d force = axes.transpose() * readVector(wrench);
                    loads(foot) += padIsSecond ? force.z() : -force.z();
                }
            }
        }
        return loads;
    }

private:
    // The MJCF gear equality is q_crank = (-9/13) q_rotor.
    static constexpr double rotorPerCalf = -13.0 / 9.0;

    static mjModel* loadModel(const std::string& path)
    {
        char error[1024]{};
        auto* model = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
        if (!model)
            throw std::runtime_error(std::string("Cannot load MJCF: ") + error);
        return model;
    }

    static Eigen::Vector3d readVector(const mjtNum* v)
    {
        return Eigen::Map<const Eigen::Vector3d>(v);
    }

    int find(mjtObj type, const std::string& name) const
    {
        const int id = mj_name2id(model(), type, name.c_str());
        if (id < 0)
            throw std::runtime_error("Missing MJCF element " + name);
        return id;
    }

    Joint joint(const std::string& name, double angle, double limit = 0.0) const
    {
        const int id = find(mjOBJ_JOINT, name + "_joint");
        if (model_->jnt_type[id] != mjJNT_HINGE ||
            (model_->jnt_limited[id] && (angle < model_->jnt_range[2 * id] ||
                                        angle > model_->jnt_range[2 * id + 1])))
            throw std::runtime_error("Invalid stance angle for " + name);
        return {model_->jnt_qposadr[id], model_->jnt_dofadr[id], angle, limit};
    }

    Eigen::Vector3d com() const { return readVector(data_->subtree_com + 3 * base_); }

    Eigen::Vector3d contactPoint(const Leg& leg) const
    {
        Eigen::Vector3d point = readVector(data_->geom_xpos + 3 * leg.pad);
        point.z() -= model_->geom_size[3 * leg.pad];
        return point;
    }

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_;
    RowJacobian jacobian_;
    Eigen::VectorXd generalizedTorque_;
    std::array<Leg, 4> legs_{};
    int base_;
    int rootQpos_;
    int ground_;
};

#ifdef MPC_MUJOCO_VIEWER
class Viewer
{
public:
    explicit Viewer(const mjModel* model)
    {
        if (!glfwInit())
            throw std::runtime_error("GLFW initialization failed. Use headless mode or run from a graphical session.");
        window_ = glfwCreateWindow(1200, 800, "MVRGO standing MPC", nullptr, nullptr);
        if (!window_)
        {
            glfwTerminate();
            throw std::runtime_error("Cannot open MuJoCo viewer");
        }

        glfwMakeContextCurrent(window_);
        glfwSwapInterval(1);
        mjv_defaultCamera(&camera_);
        mjv_defaultOption(&options_);
        mjv_defaultScene(&scene_);
        mjr_defaultContext(&context_);
        mjv_makeScene(model, &scene_, 1500);
        mjr_makeContext(model, &context_, mjFONTSCALE_150);

        camera_.type = mjCAMERA_TRACKING;
        camera_.trackbodyid = mj_name2id(model, mjOBJ_BODY, "base");
        camera_.distance = 1.5;
        camera_.azimuth = 120.0;
        camera_.elevation = -18.0;
        options_.geomgroup[3] = 0;  // Hide CAD collision boxes and cylinders.
        options_.sitegroup[0] = 0;  // Hide linkage construction sites.
    }

    ~Viewer()
    {
        mjr_freeContext(&context_);
        mjv_freeScene(&scene_);
        glfwDestroyWindow(window_);
        glfwTerminate();
    }

    bool draw(LinkagePlant& plant)
    {
        glfwPollEvents();
        if (glfwWindowShouldClose(window_) || glfwGetKey(window_, GLFW_KEY_ESCAPE) == GLFW_PRESS)
            return false;
        mjrRect viewport{0, 0, 0, 0};
        glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
        mjv_updateScene(plant.model(), plant.data(), &options_, nullptr, &camera_, mjCAT_ALL, &scene_);
        mjr_render(viewport, &scene_, &context_);
        glfwSwapBuffers(window_);
        return true;
    }

private:
    GLFWwindow* window_{};
    mjvCamera camera_{};
    mjvOption options_{};
    mjvScene scene_{};
    mjrContext context_{};
};
#endif

struct Options
{
    std::string model;
    std::string csv;
    double duration = 4.0;
    bool push = true;
    bool gui = false;
    bool walk = false;
};

Options parseOptions(int argc, char** argv)
{
    Options options;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--gui")
            options.gui = true;
        else if (arg == "--walk")
            options.walk = true;
        else if (arg == "--no-push")
            options.push = false;
        else if ((arg == "--model" || arg == "--csv" || arg == "--duration") && i + 1 < argc)
        {
            const std::string value = argv[++i];
            if (arg == "--model")
                options.model = value;
            else if (arg == "--csv")
                options.csv = value;
            else
            {
                std::size_t parsed = 0;
                options.duration = std::stod(value, &parsed);
                if (parsed != value.size() || !std::isfinite(options.duration) || options.duration <= 0.0)
                    throw std::invalid_argument("Duration must be a positive finite number");
            }
        }
        else
            throw std::invalid_argument("Invalid argument " + arg + ". Use --help.");
    }
    if (options.model.empty())
        options.model = ament_index_cpp::get_package_share_directory("mvrgo_description") +
                        "/mujoco/mvrgo_linkage.xml";
    return options;
}

void writeSample(std::ofstream& csv, double time, const State& state,
                 const Forces& desired, const Eigen::Vector4d& actual,
                 bool walking, int swingFoot, const FootPositions& feet,
                 const State& reference)
{
    if (!csv.is_open())
        return;
    csv << time;
    for (double value : state)
        csv << ',' << value;
    for (double value : desired)
        csv << ',' << value;
    for (double value : actual)
        csv << ',' << value;
    if (walking)
    {
        csv << ',' << swingFoot << ',' << reference(0) << ',' << reference(6);
        for (const auto& foot : feet)
            csv << ',' << foot.z();
    }
    csv << '\n';
}
}  // namespace

int main(int argc, char** argv)
try
{
    if (argc == 2 && std::string(argv[1]) == "--help")
    {
        std::cout << "Usage: mvrgo_mujoco_mpc [--walk] [--gui] [--no-push] [--duration SECONDS]"
                     " [--model LINKAGE.xml] [--csv TRACE.csv]\n";
        return 0;
    }
    const Options options = parseOptions(argc, argv);
    LinkagePlant plant(options.model);
    const StandingModel robot = plant.nominal();
    StandingMpc mpc(robot);
    WalkingMpc walkingMpc(robot);
    CrawlGait gait(robot);

#ifdef MPC_MUJOCO_VIEWER
    auto viewer = options.gui ? std::make_unique<Viewer>(plant.model()) : nullptr;
    const auto wallStart = std::chrono::steady_clock::now();
#else
    if (options.gui)
        throw std::runtime_error("Viewer unavailable. Build with GLFW to enable --gui.");
#endif

    const double physicsDt = plant.model()->opt.timestep;
    const auto substeps = std::lround(dt / physicsDt);
    if (substeps < 1 || std::abs(substeps * physicsDt - dt) > 1e-9)
        throw std::runtime_error("MJCF timestep must divide the 0.04 s MPC sample period");

    std::ofstream csv;
    if (!options.csv.empty())
    {
        csv.open(options.csv);
        if (!csv)
            throw std::runtime_error("Cannot open CSV output");
        csv << std::setprecision(10) << "time,com_dx,com_dy,com_dz,roll,pitch,yaw,vx,vy,vz,wx,wy,wz";
        for (const auto& foot : mvrgoFeet)
            csv << ',' << foot << "_desired_fx," << foot << "_desired_fy," << foot << "_desired_fz";
        for (const auto& foot : mvrgoFeet)
            csv << ',' << foot << "_measured_fz";
        if (options.walk)
        {
            csv << ",swing_foot,commanded_x,commanded_vx";
            for (const auto& foot : mvrgoFeet)
                csv << ',' << foot << "_height";
        }
        csv << '\n';
    }

    std::cout << std::fixed << std::setprecision(5)
              << "MuJoCo " << mj_versionString() << " | mass [kg] " << robot.mass
              << " | physics dt [s] " << physicsDt << " | MPC dt [s] " << dt << '\n';
    Forces forces = mpc.equilibrium;
    State state;
    Eigen::Vector4d loads;
    double maximumTilt = 0.0;
    const long steps = std::max(1L, std::lround(options.duration / physicsDt));
    for (long step = 0; step < steps; ++step)
    {
        const int tick = step / substeps;
        const bool walking = options.walk && tick >= CrawlGait::startTick;
        if (step % substeps == 0)
        {
            state = plant.observe(robot);
            loads = plant.measuredLoads();
            if (!state.allFinite() || !loads.allFinite())
                throw std::runtime_error("Non-finite simulated state");
            maximumTilt = std::max(maximumTilt, state.segment<2>(3).norm());
            if (maximumTilt > 0.7 || state(2) < -0.18)
                throw std::runtime_error("Robot lost balance at t=" + std::to_string(plant.time()));
            const auto feet = plant.feet();
            if (options.walk)
            {
                gait.update(tick, state, feet);
                forces = walkingMpc.solve(state, gait.plan(tick, state, feet));
            }
            else
                forces = mpc.solve(state);
            const State reference = options.walk ? CrawlGait::reference(tick) : State::Zero();
            writeSample(csv, plant.time(), state, forces, loads, options.walk,
                        gait.activeFoot(), feet, reference);
            if (tick % 25 == 0)
                std::cout << "t [s] " << plant.time() << " | CoM error [m] "
                          << (state - reference).head<3>().norm()
                          << " | x [m] " << state(0) << " | vx [m/s] " << state(6)
                      << " | pitch [rad] " << state(4) << " | measured fz [N] "
                          << loads.transpose() << '\n';
#ifdef MPC_MUJOCO_VIEWER
            if (viewer && !viewer->draw(plant))
                return 0;
#endif
        }

        const double t = step * physicsDt;
        const double push = !options.walk && options.push && t >= 1.0 && t < 1.05 ? 80.0 : 0.0;
        const int swingFoot = gait.activeFoot();
        plant.step(forces, push, walking, swingFoot,
                   swingFoot >= 0 ? gait.swing(t) : SwingState{});
        if (walking && plant.nonFootGroundContact())
            throw std::runtime_error("A non-foot link touched the ground at t=" +
                                     std::to_string(plant.time()));
#ifdef MPC_MUJOCO_VIEWER
        if (viewer && (step + 1) % substeps == 0)
            std::this_thread::sleep_until(wallStart + std::chrono::duration<double>(plant.time()));
#endif
    }

    state = plant.observe(robot);
    loads = plant.measuredLoads();
    if (csv.is_open())
    {
        csv.close();
        if (!csv)
            throw std::runtime_error("Could not finish writing CSV");
    }
    const State target = options.walk
        ? CrawlGait::reference(static_cast<int>(steps / substeps)) : State::Zero();
    std::cout << "Final CoM error [m] " << (state - target).head<3>().norm()
              << " | max roll/pitch norm [rad] " << maximumTilt
              << " | measured fz [N] " << loads.transpose() << '\n';
    if (!state.allFinite() || !loads.allFinite())
        throw std::runtime_error("Non-finite final simulated state");
    if (options.walk)
    {
        std::cout << "Forward displacement [m] " << state(0)
                  << " | commanded [m] " << target(0) << '\n';
        if (options.duration >= 4.0 && state(0) < 0.5 * target(0))
            throw std::runtime_error("Walking did not reach half the commanded displacement");
    }
    else if (options.duration >= 3.0 && (state.head<3>().norm() > 0.05 ||
            state.segment<2>(3).norm() > 0.10 || loads.minCoeff() < 5.0))
        throw std::runtime_error("Standing recovery check failed");
    return 0;
}
catch (const std::exception& error)
{
    std::cerr << "mvrgo_mujoco_mpc: " << error.what() << '\n';
    return 1;
}
