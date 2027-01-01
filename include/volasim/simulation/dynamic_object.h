#ifndef DYNAMICOBJECT_H
#define DYNAMICOBJECT_H

#include <pugixml.hpp>

#include <cstddef>
#include <memory>
#include <regex>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <volasim_msgs/DroneState.pb.h>
#include <Eigen/Dense>

class DynamicObject {
 public:
  DynamicObject(double dt) : dt_(dt) {}

  virtual ~DynamicObject() {}

  // dynamics function
  // virtual Eigen::VectorXd dynamics(const Eigen::VectorXd& x,
  //                                  const Eigen::VectorXd& u) = 0;

  virtual void setTranslation(const glm::vec3& tran)    = 0;
  virtual void setRotation(const glm::quat& rot)        = 0;
  virtual void setVelocity(const glm::vec3& vel)        = 0;
  virtual void setAngularVelocity(const glm::vec3& rpy) = 0;
  virtual void setInput(const Eigen::VectorXd& u)       = 0;
  virtual void setInput(const std::string& buffer)      = 0;

  virtual void setMass(double mass) {
    if (mass < 1e-6) {
      throw std::invalid_argument("[DynamicObject] mass must be > 0");
    }
    mass_ = mass;
  }

  virtual void setInertia(const Eigen::Matrix3d& J) {
    const Eigen::Matrix3d       sym = (J + J.transpose()) / 2.;
    Eigen::LLT<Eigen::Matrix3d> llt(sym);

    if (llt.info() != Eigen::Success) {
      throw std::invalid_argument(
          "DynamicObject::setInertia: inertia must be symmetric "
          "positive-definite");
    }

    J_mat_     = sym;
    J_mat_inv_ = llt.solve(Eigen::Matrix3d::Identity());

    // std::cout << J_mat_;
  }

  virtual volasim_msgs::DroneState getSimState() = 0;

  virtual glm::vec3 getTranslation() = 0;
  virtual glm::quat getRotation()    = 0;

  virtual glm::vec3 getVelocity()  = 0;
  virtual glm::vec3 getBodyRates() = 0;

  virtual double          getMass() { return mass_; }
  virtual Eigen::Matrix3d getInertia() { return J_mat_; }
  virtual Eigen::Matrix3d getInertiaInv() { return J_mat_inv_; }

  void setYawOffset(float deg) {
    float rad       = glm::radians(deg);
    yaw_offset_     = glm::angleAxis(rad, glm::vec3(0.f, 0.f, 1.f));
    yaw_offset_inv_ = glm::inverse(yaw_offset_);
  }

  glm::quat getYawOffset() const { return yaw_offset_; }

  // Where each propeller is drawn, in the body frame, and which way it spins.
  // Empty for a vehicle without propellers.
  struct PropellerMount {
    glm::vec3 position{0.F};
    bool      clockwise{false};
  };
  [[nodiscard]] virtual std::vector<PropellerMount> propellerMounts() const {
    return {};
  }
  // How far propeller `index` has turned: radians about the body's +z,
  // positive counter-clockwise.
  [[nodiscard]] virtual double propellerAngle(std::size_t /*index*/) const {
    return 0.;
  }

  virtual void stepActuators(double dt) = 0;

  virtual void getForceAndTorque(Eigen::Vector3d& force,
                                 Eigen::Vector3d& torque) const = 0;

 protected:
  double dt_;

  double          mass_;
  Eigen::Matrix3d J_mat_;
  Eigen::Matrix3d J_mat_inv_;

  glm::quat yaw_offset_{1.f, 0.f, 0.f, 0.f};
  glm::quat yaw_offset_inv_{1.f, 0.f, 0.f, 0.f};
};

#endif
