#ifndef DRONE_H
#define DRONE_H

#include <volasim/simulation/dynamic_object.h>
#include <volasim/vehicles/rotor.h>
#include <string>
#include <vector>

class Drone : public DynamicObject {
 public:
  static constexpr unsigned int N = 13;

  using X_t = Eigen::Matrix<double, N, 1>;

  Drone(const Eigen::Matrix3d& J_mat, double mass, std::vector<Rotor> rotors,
        double dt);

  static Drone* fromXML(const pugi::xml_node& node);

  ~Drone() override;

  void setTranslation(const glm::vec3& tran) override;
  void setRotation(const glm::quat& rot) override;

  void setVelocity(const glm::vec3& vel) override;
  void setAngularVelocity(const glm::vec3& rpy) override;

  void setInput(const Eigen::VectorXd& u) override;
  void setInput(const std::string& buffer) override;

  void stepActuators(double dt) override;

  [[nodiscard]] std::vector<PropellerMount> propellerMounts() const override;
  [[nodiscard]] double propellerAngle(std::size_t index) const override;

  volasim_msgs::DroneState getSimState() override;
  glm::vec3                getTranslation() override;
  glm::quat                getRotation() override;
  glm::vec3                getVelocity() override;
  glm::vec3                getBodyRates() override;

  void getForceAndTorque(Eigen::Vector3d& force,
                         Eigen::Vector3d& torque) const override;

 private:
  void commandThrustTorque(const Eigen::Vector4d& thrust_torque);

  std::vector<Rotor> rotors_;
  ThrustAllocation   thrust_allocation_;

  static constexpr float kSimulDT = 1. / 60.;

  X_t x_;
};

#endif
