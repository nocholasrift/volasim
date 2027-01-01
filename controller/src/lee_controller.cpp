#include "lee_controller.h"
#include "matrix_utils.h"

#include <iostream>

namespace vola {

LeeController::LeeController() = default;

LeeController::~LeeController() = default;

void LeeController::loadParams(
    const std::unordered_map<std::string_view, double>& params) {
  double m  = params.at("mass");
  double j0 = params.at("j0");
  double j1 = params.at("j1");
  double j2 = params.at("j2");

  if (m <= 0 || j0 <= 0 || j1 <= 0 || j2 <= 0) {
    throw std::runtime_error("mass and inertia values must be positive");
  }

  kp_ = params.at("kp");
  kv_ = params.at("kv");
  kR_.setConstant(params.at("kR"));
  kw_.setConstant(params.at("kw"));
  if (const auto it = params.find("kR_yaw"); it != params.end()) {
    kR_.z() = it->second;
  }
  if (const auto it = params.find("kw_yaw"); it != params.end()) {
    kw_.z() = it->second;
  }
  mass_ = m;

  J_(0, 0) = j0;
  J_(1, 1) = j1;
  J_(2, 2) = j2;
}

Eigen::Vector4d LeeController::computeControls(const state_t& state,
                                               const state_t& desired_state) {
  debug_ = lee_debug_t{};

  Eigen::Vector3d ep = state.pos - desired_state.pos;
  Eigen::Vector3d ev = state.vel - desired_state.vel;
  debug_.ep          = ep;
  debug_.ev          = ev;

  Eigen::Vector3d pid_term =
      (-kp_ * ep - kv_ * ev + mass_ * g * e3_ + mass_ * desired_state.acc);

  double pid_term_norm = pid_term.norm();
  debug_.pid_term      = pid_term;
  debug_.pid_norm      = pid_term_norm;

  if (pid_term_norm < 1e-8) {
    throw std::runtime_error(
        "Controller error: PID term norm is zero, cannot compute thrust "
        "direction");
  }

  Eigen::Vector3d z_b = desired_state.acc + Eigen::Vector3d(0, 0, 9.81);
  z_b.normalize();

  Eigen::Vector3d body_z = state.rot.col(2);
  double          fz     = pid_term.dot(body_z);
  Eigen::Vector3d b3d    = pid_term / pid_term.norm();
  debug_.fz              = fz;
  debug_.b3d             = b3d;

  // if (fz < 1e-8) {
  //   debug_.cutoff = true;
  //   return Eigen::Vector4d::Zero();
  // }

  Eigen::Vector3d x_c(cos(desired_state.yaw), sin(desired_state.yaw), 0);

  Eigen::Vector3d b1d, b2d;
  if (b3d.cross(x_c).norm() > 1e-8) {
    b2d = b3d.cross(x_c).normalized();
    b1d = b2d.cross(b3d);
  } else {
    // x_c is parallel to b3d, so y_c (perpendicular to x_c) still fixes the frame.
    const Eigen::Vector3d y_c(-sin(desired_state.yaw), cos(desired_state.yaw),
                              0);
    b1d = y_c.cross(b3d).normalized();
    b2d = b3d.cross(b1d);
  }

  Eigen::Matrix3d R_dw;
  R_dw.col(0) = b1d;
  R_dw.col(1) = b2d;
  R_dw.col(2) = b3d;

  Eigen::Matrix3d R_dw2;
  R_dw2.col(0) = -b1d;
  R_dw2.col(1) = -b2d;
  R_dw2.col(2) = b3d;

  // error is locally positive semi-definite within region where R_d
  // and R are les than 180 degrees apart... if we are close to this
  // the controller has already lost the drone :)
  if (orientationError(R_dw, state.rot) > orientationError(R_dw2, state.rot)) {
    R_dw           = R_dw2;
    b1d            = R_dw.col(0);
    b2d            = R_dw.col(1);
    debug_.flipped = true;
  }
  debug_.psi = orientationError(R_dw, state.rot);

  Eigen::Vector3d h_w =
      (mass_ / pid_term_norm) *
      (desired_state.jerk - (z_b.dot(desired_state.jerk)) * z_b);

  double w_p = -h_w.dot(b2d);
  double w_q = h_w.dot(b1d);
  // Yaw rate is about world z; project it onto the tilted desired body z.
  double w_r = desired_state.yaw_rate * b3d.dot(e3_);

  Eigen::Vector3d desired_w = w_p * b1d + w_q * b2d + w_r * b3d;

  Eigen::Matrix3d R_bw_inv = state.rot.transpose();
  Eigen::Vector3d eR =
      .5 * utils::vee(R_dw.transpose() * state.rot - R_bw_inv * R_dw);

  Eigen::Vector3d ew = state.rot.transpose() * (state.w - desired_w);

  Eigen::Vector3d torque = -kR_.cwiseProduct(eR) - kw_.cwiseProduct(ew);

  debug_.h_w       = h_w;
  debug_.desired_w = desired_w;
  debug_.eR        = eR;
  debug_.ew        = ew;
  debug_.torque_R  = -kR_.cwiseProduct(eR);
  debug_.torque_w  = -kw_.cwiseProduct(ew);

  Eigen::Vector4d cmd;
  cmd[0]      = fz;
  cmd.tail(3) = torque;

  return cmd;
}

double LeeController::orientationError(const Eigen::Matrix3d& m1,
                                       const Eigen::Matrix3d& m2) {
  return (Eigen::Matrix3d::Identity() - m1.transpose() * m2).trace() / 2;
}

}  // namespace vola
