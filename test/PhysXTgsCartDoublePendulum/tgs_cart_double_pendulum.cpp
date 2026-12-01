// Migrated PhysX Prismatic + Revolute constraints in Bullet-hosted TGS.
// The public experiment omits cart position/velocity and motor input, so this
// is a reproducible baseline, not a replay of the experimental cart motion.
#include "btBulletDynamicsCommon.h"
#include "BulletDynamics/ConstraintSolver/btPhysXPrismaticConstraint.h"
#include "BulletDynamics/ConstraintSolver/btPhysXRevoluteConstraint.h"
#include "BulletDynamics/Dynamics/btPhysXTgsDynamicsWorld.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {

// EstimatedParameters_DoublePendulum.mat from dynamicslab/MultiArm-Pendulum.
// They were identified from the fixed-cart free-swing data, and are reused
// here as the available experimental link estimates, not as a fitted model of
// the controlled-cart run.
const double kM1 = 0.0938439748;
const double kM2 = 0.137595970;
const double kA1 = 0.108565215;
const double kA2 = 0.116779018;
const double kL1 = 0.172719204;
const double kI1 = 0.000437529430;
const double kI2 = 0.00126882939;
const double kJointDamping1 = 0.000237142783;
const double kJointDamping2 = 0.0000100000019;
const double kGravity = 9.80858023;
const double kCartMass = 1.0;  // Not provided by the public trajectory.
const double kPi = 3.14159265358979323846;

struct Sample {
  double time, theta1, theta2, dtheta1, dtheta2;
};

bool parseSample(const std::string& line, Sample& s) {
  if (std::sscanf(line.c_str(), "%lf,%lf,%lf,%lf,%lf", &s.time, &s.theta1,
                  &s.theta2, &s.dtheta1, &s.dtheta2) != 5) return false;
  return std::isfinite(s.time) && std::isfinite(s.theta1) &&
         std::isfinite(s.theta2) && std::isfinite(s.dtheta1) &&
         std::isfinite(s.dtheta2);
}

double positiveDouble(const char* text, const char* name) {
  char* end = 0;
  const double value = std::strtod(text, &end);
  if (end == text || *end != '\0' || !std::isfinite(value) || value <= 0)
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  return value;
}

btTransform pose(const btVector3& origin, double angle = 0) {
  return btTransform(btQuaternion(btVector3(0, 0, 1), btScalar(angle)), origin);
}

btTransform pivot(const btVector3& localOrigin) {
  return btTransform(btQuaternion::getIdentity(), localOrigin);
}

double wrappedAngle(const btRigidBody& body) {
  const btVector3 down = body.getWorldTransform().getBasis() * btVector3(0, -1, 0);
  return std::atan2(double(down.x()), -double(down.y()));
}

struct AngleTracker {
  double lastWrapped, value;
  AngleTracker(const btRigidBody& body, double initial)
      : lastWrapped(wrappedAngle(body)), value(initial) {}
  double update(const btRigidBody& body) {
    const double now = wrappedAngle(body);
    double delta = now - lastWrapped;
    if (delta > kPi) delta -= 2 * kPi;
    if (delta < -kPi) delta += 2 * kPi;
    value += delta;
    lastWrapped = now;
    return value;
  }
};

struct Scene {
  btDefaultCollisionConfiguration configuration;
  btCollisionDispatcher dispatcher;
  btDbvtBroadphase broadphase;
  btPhysXTgsDynamicsWorld world;
  btBoxShape railShape, cartShape, firstShape, secondShape;
  btRigidBody *rail, *cart, *first, *second;
  btPhysXPrismaticConstraint* slider;
  btPhysXRevoluteConstraint *hinge1, *hinge2;
  double appliedCartForce;

  explicit Scene(const Sample& initial)
      : dispatcher(&configuration),
        world(&dispatcher, &broadphase, &configuration),
        railShape(btVector3(.1, .04, .04)),
        cartShape(btVector3(.08, .04, .04)),
        firstShape(btVector3(.008, .11, .008)),
        secondShape(btVector3(.008, .12, .008)),
        rail(0), cart(0), first(0), second(0),
        slider(0), hinge1(0), hinge2(0), appliedCartForce(0) {
    world.setGravity(btVector3(0, -btScalar(kGravity), 0));
    world.setTgsIterations(8, 2);

    const btTransform cartPose = pose(btVector3(0, 0, 0));
    const btTransform firstRotation = pose(btVector3(0, 0, 0), initial.theta1);
    const btTransform secondRotation = pose(btVector3(0, 0, 0), initial.theta2);
    const btVector3 firstPivot(0, 0, 0);
    const btVector3 firstCom = firstRotation * btVector3(0, -btScalar(kA1), 0);
    const btVector3 secondPivot =
        firstRotation * btVector3(0, -btScalar(kL1), 0);
    const btVector3 secondCom =
        secondPivot + secondRotation.getBasis() * btVector3(0, -btScalar(kA2), 0);

    rail = addBody(0, &railShape, cartPose, btVector3(0, 0, 0));
    cart = addBody(kCartMass, &cartShape, cartPose, btVector3(0, 0, 0));
    first = addBody(kM1, &firstShape, pose(firstCom, initial.theta1),
                    btVector3(kI1, kI1, kI1));
    second = addBody(kM2, &secondShape, pose(secondCom, initial.theta2),
                     btVector3(kI2, kI2, kI2));

    const btVector3 omega1(0, 0, btScalar(initial.dtheta1));
    const btVector3 omega2(0, 0, btScalar(initial.dtheta2));
    first->setAngularVelocity(omega1);
    first->setLinearVelocity(omega1.cross(firstCom - firstPivot));
    second->setAngularVelocity(omega2);
    second->setLinearVelocity(omega1.cross(secondPivot - firstPivot) +
                              omega2.cross(secondCom - secondPivot));

    // PhysX Prismatic frees joint-frame X and locks the other five axes.
    slider = new btPhysXPrismaticConstraint(*rail, *cart,
                                             pivot(btVector3(0, 0, 0)),
                                             pivot(btVector3(0, 0, 0)));
    btPhysXPrismaticParameters railLimit;
    railLimit.m_limitEnabled = true;
    railLimit.m_lower = btScalar(-.08);
    railLimit.m_upper = btScalar(.08);
    if (!slider->setParameters(railLimit).isOk())
      throw std::runtime_error("invalid Prismatic parameters");
    world.addConstraint(slider, true);

    // PhysX Revolute frees local X; orient it along the scene's world Z.
    const btQuaternion hingeAxis(btVector3(0, 1, 0), -SIMD_HALF_PI);
    hinge1 = new btPhysXRevoluteConstraint(
        *cart, *first,
        btTransform(hingeAxis, btVector3(0, 0, 0)),
        btTransform(hingeAxis, btVector3(0, btScalar(kA1), 0)));
    hinge2 = new btPhysXRevoluteConstraint(
        *first, *second,
        btTransform(hingeAxis, btVector3(0, btScalar(kA1 - kL1), 0)),
        btTransform(hingeAxis, btVector3(0, btScalar(kA2), 0)));
    world.addConstraint(hinge1, true);
    world.addConstraint(hinge2, true);
    if (world.getConstraintBackend(slider) != BT_CONSTRAINT_BACKEND_PHYSX_TGS ||
        world.getConstraintBackend(hinge1) != BT_CONSTRAINT_BACKEND_PHYSX_TGS ||
        world.getConstraintBackend(hinge2) != BT_CONSTRAINT_BACKEND_PHYSX_TGS)
      throw std::runtime_error("a joint did not select TGS");
  }

  btRigidBody* addBody(double mass, btCollisionShape* shape,
                       const btTransform& transform, btVector3 inertia) {
    if (mass > 0 && inertia.fuzzyZero())
      shape->calculateLocalInertia(btScalar(mass), inertia);
    btRigidBody::btRigidBodyConstructionInfo info(btScalar(mass), 0, shape, inertia);
    btRigidBody* body = new btRigidBody(info);
    body->setWorldTransform(transform);
    body->setInterpolationWorldTransform(transform);
    body->setActivationState(DISABLE_DEACTIVATION);
    // This benchmark has no contacts. Its three native constraints supply
    // the interactions; geometrical overlap at the joints is intentional.
    world.addRigidBody(body, 1, 0);
    return body;
  }

  void drive(double time, double amplitude, double frequency) {
    const double phase = 2 * kPi * frequency * time;
    const double desiredX = amplitude * std::sin(phase);
    const double desiredV = amplitude * 2 * kPi * frequency * std::cos(phase);
    const double error = desiredX - double(cart->getWorldTransform().getOrigin().x());
    // PxPrismaticJoint has no drive. Apply a declared external force so the
    // cart follows the same commanded trajectory as the native baseline.
    const double targetV = desiredV + 10.0 * error;
    const double velocityError =
        targetV - double(cart->getLinearVelocity().x());
    appliedCartForce = std::max(-100.0, std::min(100.0,
                                                1000.0 * velocityError));
    cart->applyCentralForce(btVector3(btScalar(appliedCartForce), 0, 0));

    // Viscous hinge friction from the fixed-cart parameter estimate.
    const double w1 = double(first->getAngularVelocity().z());
    const double w2 = double(second->getAngularVelocity().z());
    const btVector3 torque1(0, 0, btScalar(-kJointDamping1 * w1));
    const btVector3 torque2(0, 0, btScalar(-kJointDamping2 * (w2 - w1)));
    first->applyTorque(torque1 - torque2);
    second->applyTorque(torque2);
    cart->applyTorque(-torque1);
  }

  double firstAnchorError() const {
    return double((cart->getWorldTransform() * btVector3(0, 0, 0) -
                   first->getWorldTransform() * btVector3(0, btScalar(kA1), 0)).length());
  }

  double secondAnchorError() const {
    return double((first->getWorldTransform() * btVector3(0, btScalar(kA1 - kL1), 0) -
                   second->getWorldTransform() * btVector3(0, btScalar(kA2), 0)).length());
  }

  ~Scene() {
    world.removeConstraint(hinge2);
    world.removeConstraint(hinge1);
    world.removeConstraint(slider);
    delete hinge2;
    delete hinge1;
    delete slider;
    world.removeRigidBody(second);
    world.removeRigidBody(first);
    world.removeRigidBody(cart);
    world.removeRigidBody(rail);
    delete second;
    delete first;
    delete cart;
    delete rail;
  }
};

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 3 || argc > 6) {
      std::cerr << "Usage: " << argv[0]
                << " reference.csv output.csv [max_time_s] [cart_amplitude_m] [cart_frequency_hz]\n";
      return 2;
    }
    const double maxTime = argc >= 4 ? positiveDouble(argv[3], "max_time_s")
                                      : std::numeric_limits<double>::infinity();
    const double amplitude = argc >= 5 ? positiveDouble(argv[4], "cart_amplitude_m") : .05;
    const double frequency = argc >= 6 ? positiveDouble(argv[5], "cart_frequency_hz") : .5;
    if (amplitude > .08)
      throw std::runtime_error("cart amplitude must not exceed slider's 0.08 m limit");

    std::ifstream input(argv[1]);
    if (!input) throw std::runtime_error(std::string("cannot open ") + argv[1]);
    std::ofstream output(argv[2]);
    if (!output) throw std::runtime_error(std::string("cannot write ") + argv[2]);
    std::string line;
    if (!std::getline(input, line) ||
        line.find("Time,Theta1,Theta2,dTheta1,dTheta2") != 0)
      throw std::runtime_error("reference CSV has unexpected header");
    Sample reference;
    if (!std::getline(input, line) || !parseSample(line, reference))
      throw std::runtime_error("reference CSV has no valid first sample");

    Scene scene(reference);
    AngleTracker angle1(*scene.first, reference.theta1);
    AngleTracker angle2(*scene.second, reference.theta2);
    output << std::setprecision(12);
    output << "Time,ref_Theta1,ref_Theta2,ref_dTheta1,ref_dTheta2,"
              "tgs_Theta1,tgs_Theta2,tgs_dTheta1,tgs_dTheta2,"
              "tgs_cart_x,tgs_cart_vx,command_cart_x,command_cart_vx,applied_cart_force,"
              "hinge1_anchor_error,hinge2_anchor_error\n";

    const auto writeRow = [&](const Sample& s) {
      const double phase = 2 * kPi * frequency * s.time;
      output << s.time << ',' << s.theta1 << ',' << s.theta2 << ','
             << s.dtheta1 << ',' << s.dtheta2 << ','
             << angle1.update(*scene.first) << ',' << angle2.update(*scene.second) << ','
             << scene.first->getAngularVelocity().z() << ','
             << scene.second->getAngularVelocity().z() << ','
             << scene.cart->getWorldTransform().getOrigin().x() << ','
             << scene.cart->getLinearVelocity().x() << ','
             << amplitude * std::sin(phase) << ','
             << amplitude * 2 * kPi * frequency * std::cos(phase) << ','
             << scene.appliedCartForce << ','
             << scene.firstAnchorError() << ',' << scene.secondAnchorError() << '\n';
    };

    writeRow(reference);
    unsigned long long samples = 1;
    unsigned long long duplicateSamples = 0;
    double maxAnchorError = 0;
    while (std::getline(input, line)) {
      if (line.empty()) continue;
      Sample next;
      if (!parseSample(line, next))
        throw std::runtime_error("invalid reference sample at row " + std::to_string(samples + 2));
      if (next.time > maxTime) break;
      const double step = next.time - reference.time;
      if (step == 0) {
        if (next.theta1 != reference.theta1 || next.theta2 != reference.theta2 ||
            next.dtheta1 != reference.dtheta1 || next.dtheta2 != reference.dtheta2)
          throw std::runtime_error("duplicate timestamp with changed measurements at row " +
                                   std::to_string(samples + 2));
        writeRow(next);
        reference = next;
        ++samples;
        ++duplicateSamples;
        continue;
      }
      if (!(step > 0 && step < .01))
        throw std::runtime_error("invalid time step at row " + std::to_string(samples + 2));
      scene.drive((reference.time + next.time) * .5, amplitude, frequency);
      if (scene.world.stepSimulation(btScalar(step), 0, btScalar(step)) != 1)
        throw std::runtime_error("TGS world failed to advance the scene");
      if (!scene.world.getTgsStatus().isOk() ||
          scene.world.getTgsPreparedRowCount() != 17 ||
          scene.world.getBulletPreparedJointRowCount() != 0 ||
          scene.world.getBulletPreparedContactRowCount() != 0)
        throw std::runtime_error("unexpected TGS/Bullet solver row routing");
      writeRow(next);
      maxAnchorError = std::max(maxAnchorError,
                                std::max(scene.firstAnchorError(), scene.secondAnchorError()));
      reference = next;
      ++samples;
    }
    output.close();
    std::cout << "Wrote " << samples << " samples through t=" << reference.time
              << " s to " << argv[2] << "\n"
              << "Exact duplicate reference rows: " << duplicateSamples << "\n"
              << "Max hinge anchor error: " << maxAnchorError << " m\n"
              << "Cart input: capped external force servo, amplitude=" << amplitude
              << " m, frequency=" << frequency << " Hz, gain=1000 N/(m/s), cap=100 N (not recorded by experiment)\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Error: " << error.what() << '\n';
    return 1;
  }
}
