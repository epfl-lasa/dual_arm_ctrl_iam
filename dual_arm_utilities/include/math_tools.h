/**
 * @file math_tools.h
 * @brief Mathematical utility functions.
 *
 * @author [Michael Bombile] - michael.bombile@epfl.ch/micbombile@gmail.com
 * @author [Elise Jeandupeux] - elise.jeandupeux@gmail.com
 *
 *
 * @copyright Copyright (c) 2024 - EPFL - LASA. All rights reserved.
 *
 */

#pragma once
#include <Eigen/Dense>

namespace MathTools {

/**
   * @brief Return an homogenous matrix from the pose.
   *
   * @param x Position.
   * @param q Quaternion, scalar-first.
   * @return 4x4 Homogenous matrix.
   */
template<typename T>
Eigen::Matrix<T, 4, 4> poseToHomogenousMx(const Eigen::Matrix<T, 3, 1> x, const Eigen::Quaternion<T> q) {
  Eigen::Matrix<T, 4, 4> H;
  H.setIdentity();
  H.block(0, 3, 3, 1) = x;
  H.block(0, 0, 3, 3) = q.toRotationMatrix();

  return H;
}

/**
   * @brief Get the position and quaternion out of an homogenous matrix.
   *
   * @param homogenousMx homogenous matrix.
   * @return std::pair with position and quaternion
   */
template<typename T>
std::pair<Eigen::Matrix<T, 3, 1>, Eigen::Quaternion<T>> homogenousMxToPose(const Eigen::Matrix<T, 4, 4> homogenousMx) {
  Eigen::Matrix<T, 3, 1> pos = homogenousMx.block(0, 3, 3, 1);
  Eigen::Matrix<T, 3, 3> R = homogenousMx.block(0, 0, 3, 3);
  Eigen::Quaternion<T> quat(R);

  return std::make_pair(pos, quat);
}

/**
   * @brief From Eigen::Quaternion to Eigen::Vector4.
   * 
   * @param q Quaternion
   * @return Vector quaternion, scalar-first.
   */
template<typename T>
Eigen::Matrix<T, 4, 1> quatToVect(const Eigen::Quaternion<T> q) {

  return Eigen::Matrix<T, 4, 1>(q.w(), q.x(), q.y(), q.z());
}

/**
   * @brief Takes two rotation matrix, transform them in quaternion and perform a slerp interpolation.
   *
   * @param firstRot 3x3 Rotation matrix.
   * @param secRot 3x3 Rotation matrix.
   * @param weight Slerp weight.
   * @return 3x3 Rotation matrix.
   */
template<typename T>
Eigen::Matrix<T, 3, 3> slerpMx(Eigen::Matrix<T, 3, 3> firstRot, Eigen::Matrix<T, 3, 3> secRot, T weight) {
  Eigen::Quaternion<T> firstQuat(firstRot);
  Eigen::Quaternion<T> secQuat(secRot);
  Eigen::Quaternion<T> quatInterp = firstQuat.slerp(weight, secQuat);

  return quatInterp.toRotationMatrix();
}

/**
   * @brief Compute sinc of x.
   *
   * @param x.
   * @return sinc(x).
   */
template<typename T>
T sinc(const T x) {
  return sin(x + 1e-6) / (x + 1e-6);
}

/**
   * @brief Staturates the twist. If the velocity norm is higher than the corresponding limit
   * (linear or angular), the linear/angular velocity will have the norm of the corresponding limit.
   *
   * @param limitLin Limit of linear velocity.
   * @param limitAng Limit of angular velocity.
   * @param twist Twist (linear + angular) .
   * @return Saturated twist.
   */
template<typename T>
Eigen::Matrix<T, 6, 1> saturateTwist(const T limitLin, const T limitAng, const Eigen::Matrix<T, 6, 1> twist) {
  Eigen::Matrix<T, 3, 1> vLin, vAng;
  vLin = twist.head(3);
  vAng = twist.tail(3);

  if (vLin.norm() > limitLin) { vLin = limitLin * vLin.normalized(); }
  if (vAng.norm() > limitAng) { vAng = limitAng * vAng.normalized(); }

  // TODO Check if ok, same if as in iiwa_toolkit
  // if ((fabs(vLin(0)) > limitLin) || (fabs(vLin(1)) > limitLin) || (fabs(vLin(2)) > limitLin)) {
  //   vLin = limitLin * vLin.normalized();
  // }
  // if ((fabs(vAng(0)) > limitAng) || (fabs(vAng(1)) > limitAng) || (fabs(vAng(2)) > limitAng)) {
  //   vAng = limitAng * vAng.normalized();
  // }

  Eigen::Matrix<T, 6, 1> vSat;
  vSat.head(3) = vLin;
  vSat.tail(3) = vAng;

  return vSat;
}

/**
   * @brief Compute the 4x4 Homogenous matrix of the relative transformation (definition of Cooperative task space).
   *
   * @param leftPoseMx 4x4 Homogenous matrix of the left side.
   * @param rightPoseMx 4x4 Homogenous matrix of the right side.
   * @return  4x4 Homogenous matrix of the relative transformation.
   */
template<typename T>
Eigen::Matrix<T, 4, 4> getRelativeTransform(Eigen::Matrix<T, 4, 4> leftPoseMx, Eigen::Matrix<T, 4, 4> rightPoseMx) {
  Eigen::Matrix<T, 4, 4> relPoseMx = Eigen::Matrix<T, 4, 4>::Identity();

  relPoseMx.block(0, 3, 3, 1) = rightPoseMx.block(0, 3, 3, 1) - leftPoseMx.block(0, 3, 3, 1);
  // Orientation w.r.t. the left hand
  relPoseMx.block(0, 0, 3, 3) = (leftPoseMx.block(0, 0, 3, 3)).transpose() * rightPoseMx.block(0, 0, 3, 3);
  return relPoseMx;
}

/**
   * @brief Compute the 4x4 Homogenous matrix of the absolute transformation (definition of Cooperative task space).
   *
   * @param leftPoseMx 4x4 Homogenous matrix of the left side.
   * @param rightPoseMx 4x4 Homogenous matrix of the right side.
   * @return  4x4 Homogenous matrix of the absolute transformation.
   */
template<typename T>
Eigen::Matrix<T, 4, 4> getAbsoluteTransformMx(Eigen::Matrix<T, 4, 4> leftPoseMx, Eigen::Matrix<T, 4, 4> rightPoseMx) {
  Eigen::Matrix<T, 4, 4> absPoseMx = Eigen::Matrix<T, 4, 4>::Identity();

  // Rotation matrix of the absolute hand frame expressed in the asbolute foot frame
  absPoseMx.block(0, 3, 3, 1) = 0.5 * (leftPoseMx.block(0, 3, 3, 1) + rightPoseMx.block(0, 3, 3, 1));

  // Use slerp with weight=0.5 to get the average orientation
  absPoseMx.block(0, 0, 3, 3) = slerpMx<float>(leftPoseMx.block(0, 0, 3, 3), rightPoseMx.block(0, 0, 3, 3), 0.5);

  return absPoseMx;
}

/**
   * @brief Compute the position vector of the absolute transformation (definition of Cooperative task space).
   *
   * @param leftPoseVect Position vector of the left side.
   * @param rightPoseVect Position vector of the right side.
   * @return  Position vector of the absolute transformation.
   */
template<typename T>
Eigen::Matrix<T, 3, 1> getAbsoluteTransformVect(Eigen::Matrix<T, 3, 1> leftPoseVect,
                                                Eigen::Matrix<T, 3, 1> rightPoseVect) {
  Eigen::Matrix<T, 3, 1> absPoseVect = 0.5 * (leftPoseVect + rightPoseVect);

  return absPoseVect;
}

/**
   * @brief Returns a coupling factor [0, 1] if alpha, beta > 0.
   *
   * @param vect vector (can be an error between two vectors).
   * @param alpha alpha param
   * @param beta beta param
   * @param gamma gamma param
   * @param secondOrder order of the coupling factor
   * @return coupling factor.
   */
template<typename T>
T computeCouplingFactor(Eigen::Matrix<T, 3, 1> vect, T alpha, T beta, T gamma, bool secondOrder) {
  T tCpl = 1.0 / (alpha * vect.norm() + 1e-15);
  tCpl = pow(tCpl, gamma);

  T couplingFact = 0.0;
  if (secondOrder) {
    // 2nd order critically damped
    couplingFact = 1.0 - exp(-tCpl / beta) * (1.0 + tCpl / beta);
  } else {
    // 1st order increase
    couplingFact = 1.0 - exp(-tCpl / beta);
  }

  return couplingFact;
}

/**
   * @brief Create an orthonormal basis from the 3x1 vector.
   * The normalized given vector is in the first column of the basis.
   *
   * @param vect 3x1 Vector.
   * @return Orthonormal basis. First column is the normalized given vector.
   */
template<typename T>
Eigen::Matrix<T, 3, 3> createOrthonormalMatrixFromVector(Eigen::Matrix<T, 3, 1> vect) {
  Eigen::Matrix<T, 3, 3> basis = Eigen::Matrix<T, 3, 3>::Random(3, 3);

  if (vect.norm() <= 1e-10) {
    basis.col(0) = Eigen::VectorXf::Zero(3);
    basis(0, 0) = 1.0f;
  } else {
    basis.col(0) = 1.f / vect.norm() * vect;
  }
  basis.col(0).normalize();

  for (uint i = 1; i < 3; i++) {
    for (uint j = 0; j < i; j++) { basis.col(i) -= basis.col(j).dot(basis.col(i)) * basis.col(j); }
    basis.col(i).normalize();
  }

  // TODO Needed ?? Feels redondant
  Eigen::Vector3f u = basis.col(0);
  Eigen::Vector3f v = basis.col(1);
  Eigen::Vector3f w = u.cross(v);
  basis.col(2) = w;

  return basis;
}

/**
   * @brief Create an orthonormal basis from two 3x1 vector.
   * The second normalized given vector is in the first column of the basis.
   * The plan defined by the two given vector (vect1 cross vect2) is the XZ plane
   *
   * @param vect1 3x1 Vector.
   * @param vect2 3x1 Vector.
   * @return Orthonormal basis. First column is the second normalized given vector.
   */
template<typename T>
Eigen::Matrix<T, 3, 3> createOrthonormalMatrixFromPlan(Eigen::Matrix<T, 3, 1> vect1, Eigen::Matrix<T, 3, 1> vect2) {
  Eigen::Matrix<T, 3, 3> basis;

  vect1.normalize();
  vect2.normalize();
  Eigen::Matrix<T, 3, 1> yAxis = vect1.cross(vect2);

  if (yAxis.norm() < 1e-6) {
    Eigen::Matrix<T, 3, 3> Rq = createOrthonormalMatrixFromVector<T>(vect1);
    yAxis = Rq.col(1);
  }

  yAxis.normalize();
  Eigen::Matrix<T, 3, 1> zAxis = vect2.cross(yAxis);
  zAxis.normalize();

  basis.col(0) = vect2;
  basis.col(1) = yAxis;
  basis.col(2) = zAxis;

  return basis;
}

/**
   * @brief Euler angle to rotation matrix 3x3
   *
   * @param eulerAngle 3x1 Vector with the euler angle.
   * @return Rxyz = Rz * Ry * Rx
   */
template<typename T>
Eigen::Matrix<T, 3, 3> eulerAnglesToRotationMatrix(Eigen::Matrix<T, 3, 1> eulerAngle) {
  // phi : rotation angle about x
  // theta : rotation angle about y
  // psi : rotation angle about z
  // Rxyz = Rz * Ry * Rx
  T phi = eulerAngle[0];
  T theta = eulerAngle[1];
  T psi = eulerAngle[2];
  T cphi = std::cos(phi);
  T sphi = std::sin(phi);
  T ctheta = std::cos(theta);
  T stheta = std::sin(theta);
  T cpsi = std::cos(psi);
  T spsi = std::sin(psi);

  Eigen::Matrix<T, 3, 3> R;

  R.row(0) << cpsi * ctheta, cpsi * sphi * stheta - cphi * spsi, sphi * spsi + cphi * cpsi * stheta;
  R.row(1) << ctheta * spsi, cphi * cpsi + sphi * spsi * stheta, cphi * spsi * stheta - cpsi * sphi;
  R.row(2) << -stheta, ctheta * sphi, cphi * ctheta;

  return R;
}

template<typename _Matrix_Type_>
_Matrix_Type_ pseudoInverse(const _Matrix_Type_ mx, float epsilon = std::numeric_limits<float>::epsilon()) {

  Eigen::JacobiSVD<_Matrix_Type_> svd(mx, Eigen::ComputeThinU | Eigen::ComputeThinV);

  int svdSize = svd.singularValues().size();

  float tolerance = epsilon * std::max(mx.cols(), mx.rows()) * svd.singularValues().array().abs()(0);

  return svd.matrixV().leftCols(svdSize)
      * (svd.singularValues().array().abs() > tolerance)
            .select(svd.singularValues().array().inverse(), 0)
            .matrix()
            .asDiagonal()
      * svd.matrixU().leftCols(svdSize).adjoint();
}

/**
   * @brief Euler angle to rotation matrix 3x3
   *
   * @param eulerAngle 3x1 Vector with the euler angle.
   * @return Rxyz = Rz * Ry * Rx
   */
template<typename T>
Eigen::Matrix<T, 3, 1> rotationMatrixToEulerAngles(Eigen::Matrix<T, 3, 3> R) {
  T psiX, thetaY, phiZ;
  psiX = std::atan2(R(2, 1), R(2, 2));
  thetaY = std::atan2(-R(2, 0), fabs(std::sqrt(std::pow(R(0, 0), 2.) + std::pow(R(1, 0), 2.))));
  phiZ = std::atan2(R(1, 0), R(0, 0));

  if ((thetaY > M_PI / 2.) || (thetaY < -M_PI / 2.)) {
    psiX = std::atan2(-R(2, 1), -R(2, 2));
    thetaY = std::atan2(-R(2, 0), -fabs(std::sqrt(std::pow(R(0, 0), 2.) + std::pow(R(1, 0), 2.))));
    phiZ = std::atan2(-R(1, 0), -R(0, 0));
  }

  return Eigen::Matrix<T, 3, 1>(psiX, thetaY, phiZ);
}

/**
   * @brief Convert cartesian to polar coordinates.
   *
   * @param x 2x1 cartesian coordinate.
   * @return polar coordinate (rho, theta).
   */
template<typename T>
Eigen::Matrix<T, 2, 1> cartesianToPolar(Eigen::Matrix<T, 2, 1> x) {
  Eigen::Matrix<T, 2, 1> polarCoordinate = Eigen::Matrix<T, 2, 1>::Zero();
  polarCoordinate[0] = std::sqrt(x[0] * x[0] + x[1] * x[1]);
  polarCoordinate[1] = std::atan2(x[1], x[0]);

  return polarCoordinate;
}

}// namespace MathTools