#include <volasim/vehicles/drone.h>
#include <volasim_msgs/Thrust.pb.h>

#include <glm/ext/quaternion_common.hpp>
#include <glm/gtc/quaternion.hpp>

#include <sstream>
#include <stdexcept>
#include <utility>

namespace {

constexpr double kGravity = 9.81;

double positiveAttribute(const pugi::xml_node& node, const char* name) {
  const double value = node.attribute(name).as_double();
  if (!(value > 0.)) {
    throw std::runtime_error(std::string("[Drone] <motors> needs a positive ") +
                             name);
  }
  return value;
}

std::vector<Rotor> motorsFromXML(const pugi::xml_node& motors_node) {
  const Motor     motor(positiveAttribute(motors_node, "max_speed"),
                        positiveAttribute(motors_node, "time_constant_up"),
                        positiveAttribute(motors_node, "time_constant_down"));
  const Propeller propeller{positiveAttribute(motors_node, "thrust_coeff"),
                            positiveAttribute(motors_node, "moment_coeff")};

  std::vector<Rotor> rotors;
  for (const pugi::xml_node& mount : motors_node.children("motor")) {
    const std::string spin = mount.attribute("spin").as_string();
    if (spin != "cw" && spin != "ccw") {
      throw std::runtime_error("[Drone] motor spin must be cw or ccw, got '" +
                               spin + "'");
    }

    const Eigen::Vector3d position(mount.attribute("x").as_double(),
                                   mount.attribute("y").as_double(),
                                   mount.attribute("z").as_double());

    rotors.push_back(
        {motor, propeller, position,
         spin == "cw" ? Spin::kClockwise : Spin::kCounterClockwise});
  }

  return rotors;
}

}  // namespace

Drone::Drone(const Eigen::Matrix3d& J_mat, double mass,
             std::vector<Rotor> rotors, double dt)
    : DynamicObject(dt),
      rotors_(std::move(rotors)),
      thrust_allocation_(thrustAllocation(rotors_)) {
  x_ = Eigen::Matrix<double, Drone::N, 1>::Zero();

  // unit quaternion
  x_(3) = 1.0;

  setMass(mass);
  setInertia(J_mat);

  double max_total_thrust = 0.;
  for (const Rotor& rotor : rotors_) {
    max_total_thrust += rotor.maxThrust();
  }

  if (max_total_thrust < mass_ * kGravity) {
    throw std::invalid_argument("[Drone] rotors cannot lift the airframe");
  }
}

// Drone::Drone(std::string id) {}

Drone::~Drone() {}

void Drone::setTranslation(const glm::vec3& tran) {
  x_(0) = tran[0];
  x_(1) = tran[1];
  x_(2) = tran[2];
}

void Drone::setRotation(const glm::quat& rot) {
  x_(3) = rot[3];
  x_(4) = rot[0];
  x_(5) = rot[1];
  x_(6) = rot[2];
}

void Drone::setVelocity(const glm::vec3& vel) {
  x_(7) = vel[0];
  x_(8) = vel[1];
  x_(9) = vel[2];
}

void Drone::setAngularVelocity(const glm::vec3& rpy) {
  x_(10) = rpy[0];
  x_(11) = rpy[1];
  x_(12) = rpy[2];
}

void Drone::setInput(const Eigen::VectorXd& u) {
  commandThrustTorque(u.head<4>());
}

void Drone::setInput(const std::string& buffer) {
  volasim_msgs::Thrust msg;

  msg.ParseFromArray(buffer.data(), buffer.size());
  commandThrustTorque(Eigen::Vector4d(msg.f1(), msg.f2(), msg.f3(), msg.f4()));
}

void Drone::commandThrustTorque(const Eigen::Vector4d& thrust_torque) {
  const Eigen::Quaterniond heading_to_mesh(yaw_offset_inv_.w, yaw_offset_inv_.x,
                                           yaw_offset_inv_.y,
                                           yaw_offset_inv_.z);

  Eigen::Vector4d mesh_thrust_torque;
  mesh_thrust_torque << thrust_torque[0],
      heading_to_mesh * thrust_torque.tail<3>();

  const Eigen::VectorXd thrusts =
      allocateByPriority(thrust_allocation_, rotors_, mesh_thrust_torque);
  for (size_t i = 0; i < rotors_.size(); ++i) {
    Rotor& rotor = rotors_[i];
    rotor.motor.setCommand(
        rotor.propeller.speedFor(thrusts[static_cast<Eigen::Index>(i)]));
  }
}

void Drone::stepActuators(double dt) {
  for (Rotor& rotor : rotors_) {
    rotor.motor.step(dt);
  }
}

std::vector<DynamicObject::PropellerMount> Drone::propellerMounts() const {
  std::vector<PropellerMount> mounts;
  mounts.reserve(rotors_.size());
  for (const Rotor& rotor : rotors_) {
    mounts.push_back(
        {glm::vec3(rotor.position.x(), rotor.position.y(), rotor.position.z()),
         rotor.spin == Spin::kClockwise});
  }
  return mounts;
}

double Drone::propellerAngle(std::size_t index) const {
  const Rotor& rotor = rotors_.at(index);
  return rotor.spin == Spin::kCounterClockwise ? rotor.motor.angle()
                                               : -rotor.motor.angle();
}

void Drone::getForceAndTorque(Eigen::Vector3d& force,
                              Eigen::Vector3d& torque) const {
  double          total_thrust = 0.;
  Eigen::Vector3d body_torque  = Eigen::Vector3d::Zero();
  for (const Rotor& rotor : rotors_) {
    const double thrust  = rotor.thrustOverStep();
    total_thrust        += thrust;
    body_torque         += rotor.torque(thrust);
  }

  const Eigen::Quaterniond mesh_quat(x_[3], x_[4], x_[5], x_[6]);
  force  = mesh_quat * Eigen::Vector3d(0., 0., total_thrust);
  torque = mesh_quat * body_torque;
}

Drone* Drone::fromXML(const pugi::xml_node& root) {

  std::string       mat_str = root.child_value("inertia_matrix");
  std::stringstream ss(mat_str);
  std::string       value;

  Eigen::Matrix3d J_mat;

  int i = 0;
  while (ss >> value) {
    if (i > 8)
      throw std::runtime_error("[Drone] Intertia matrix has too many entries!");
    J_mat(i / 3, i % 3) = std::stof(value);
    i++;
  }

  if (i != 9)
    throw std::runtime_error(
        "[Drone] Inertia matrix must have exactly 9 entries, found " +
        std::to_string(i));

  return new Drone(J_mat, std::stof(root.child_value("mass")),
                   motorsFromXML(root.child("motors")), kSimulDT);
}

glm::vec3 Drone::getVelocity() {
  return {x_(7), x_(8), x_(9)};
}

glm::vec3 Drone::getBodyRates() {
  return {x_(10), x_(11), x_(12)};
}

glm::vec3 Drone::getTranslation() {
  return {x_[0], x_[1], x_[2]};
}

glm::quat Drone::getRotation() {
  glm::quat mesh_rot(x_[3], x_[4], x_[5], x_[6]);
  return mesh_rot * yaw_offset_inv_;
}

volasim_msgs::DroneState Drone::getSimState() {
  volasim_msgs::DroneState state;

  glm::vec3 pos = getTranslation();
  state.mutable_odom()->mutable_position()->set_x(pos.x);
  state.mutable_odom()->mutable_position()->set_y(pos.y);
  state.mutable_odom()->mutable_position()->set_z(pos.z);

  glm::quat rot = getRotation();
  state.mutable_odom()->mutable_orientation()->set_x(rot.x);
  state.mutable_odom()->mutable_orientation()->set_y(rot.y);
  state.mutable_odom()->mutable_orientation()->set_z(rot.z);
  state.mutable_odom()->mutable_orientation()->set_w(rot.w);

  glm::vec3 vel = getVelocity();
  state.mutable_odom()->mutable_linvel()->set_x(vel.x);
  state.mutable_odom()->mutable_linvel()->set_y(vel.y);
  state.mutable_odom()->mutable_linvel()->set_z(vel.z);

  glm::vec3 w = getBodyRates();
  state.mutable_odom()->mutable_angvel()->set_x(w.x);
  state.mutable_odom()->mutable_angvel()->set_y(w.y);
  state.mutable_odom()->mutable_angvel()->set_z(w.z);

  state.mutable_imu()->mutable_orientation()->set_x(rot.x);
  state.mutable_imu()->mutable_orientation()->set_y(rot.y);
  state.mutable_imu()->mutable_orientation()->set_z(rot.z);
  state.mutable_imu()->mutable_orientation()->set_w(rot.w);

  state.mutable_imu()->mutable_angvel()->set_x(w.x);
  state.mutable_imu()->mutable_angvel()->set_y(w.y);
  state.mutable_imu()->mutable_angvel()->set_z(w.z);

  Eigen::Vector3d force;
  Eigen::Vector3d torque;
  getForceAndTorque(force, torque);

  Eigen::Vector3d acceleration = force / mass_;
  state.mutable_imu()->mutable_linacc()->set_x(acceleration(0));
  state.mutable_imu()->mutable_linacc()->set_y(acceleration(1));
  state.mutable_imu()->mutable_linacc()->set_z(acceleration(2));

  for (const Rotor& rotor : rotors_) {
    volasim_msgs::MotorState* motor = state.add_motors();
    motor->set_commanded_speed(rotor.motor.command());
    motor->set_speed(rotor.motor.speed());
    motor->set_thrust(rotor.thrust());
  }

  return state;
}

// void Drone::draw() {}
