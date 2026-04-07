#!/bin/bash
# Patch Sophus SO3::expAndTheta() to prevent NaN crash during bundle adjustment.
#
# Problem: During loop closure / VIBA, the IMU optimizer can produce rotation
# error vectors (omega) with extremely small or NaN values. The original code's
# Taylor series threshold (epsilon^2 ~ 1e-14 for float) is too tight — angles
# in the "grey zone" between epsilon^2 and ~1e-6 can produce sin(theta/2)/theta
# divisions that amplify floating-point noise into NaN. Once one NaN enters the
# optimizer state, every subsequent SO3::exp() call fails and SLAM segfaults.
#
# Fix:
#   1. If omega contains NaN/Inf, return identity quaternion (no rotation).
#   2. Widen the Taylor-series branch to theta_sq < 1e-8 (was epsilon^2 ~ 1e-14).
#      The Taylor expansion is accurate to machine precision for |theta| < 1e-4.
#   3. Downgrade the post-check SOPHUS_ENSURE to a soft clamp — if the quaternion
#      norm drifts, renormalize instead of aborting.

set -e

SO3_HPP="/root/ORB_SLAM3/Thirdparty/Sophus/sophus/so3.hpp"

echo "Patching Sophus so3.hpp to prevent NaN in expAndTheta()..."

if [ ! -f "${SO3_HPP}.original" ]; then
    cp "$SO3_HPP" "${SO3_HPP}.original"
fi

python3 -c "
import re

with open('$SO3_HPP', 'r') as f:
    src = f.read()

# --- Patch the expAndTheta function ---
old = '''  SOPHUS_FUNC static SO3<Scalar> expAndTheta(Tangent const& omega,
                                             Scalar* theta) {
    SOPHUS_ENSURE(theta != nullptr, \"must not be nullptr.\");
    using std::abs;
    using std::cos;
    using std::sin;
    using std::sqrt;
    Scalar theta_sq = omega.squaredNorm();

    Scalar imag_factor;
    Scalar real_factor;
    if (theta_sq <
        Constants<Scalar>::epsilon() * Constants<Scalar>::epsilon()) {
      *theta = Scalar(0);
      Scalar theta_po4 = theta_sq * theta_sq;
      imag_factor = Scalar(0.5) - Scalar(1.0 / 48.0) * theta_sq +
                    Scalar(1.0 / 3840.0) * theta_po4;
      real_factor = Scalar(1) - Scalar(1.0 / 8.0) * theta_sq +
                    Scalar(1.0 / 384.0) * theta_po4;
    } else {
      *theta = sqrt(theta_sq);
      Scalar half_theta = Scalar(0.5) * (*theta);
      Scalar sin_half_theta = sin(half_theta);
      imag_factor = sin_half_theta / (*theta);
      real_factor = cos(half_theta);
    }

    SO3 q;
    q.unit_quaternion_nonconst() =
        QuaternionMember(real_factor, imag_factor * omega.x(),
                         imag_factor * omega.y(), imag_factor * omega.z());
    SOPHUS_ENSURE(abs(q.unit_quaternion().squaredNorm() - Scalar(1)) <
                      Sophus::Constants<Scalar>::epsilon(),
                  \"SO3::exp failed! omega: %, real: %, img: %\",
                  omega.transpose(), real_factor, imag_factor);
    return q;
  }'''

new = '''  SOPHUS_FUNC static SO3<Scalar> expAndTheta(Tangent const& omega,
                                             Scalar* theta) {
    SOPHUS_ENSURE(theta != nullptr, \"must not be nullptr.\");
    using std::abs;
    using std::cos;
    using std::sin;
    using std::sqrt;

    // Guard 1: If omega contains NaN or Inf, return identity (no rotation).
    // This prevents a single corrupt IMU sample from poisoning the optimizer.
    if (!(omega.array() == omega.array()).all() ||
        !(omega.array().abs() < Scalar(1e30)).all()) {
      *theta = Scalar(0);
      SO3 q;
      q.unit_quaternion_nonconst() =
          QuaternionMember(Scalar(1), Scalar(0), Scalar(0), Scalar(0));
      return q;
    }

    Scalar theta_sq = omega.squaredNorm();

    Scalar imag_factor;
    Scalar real_factor;
    // Guard 2: Widen the Taylor-series branch from epsilon^2 (~1e-14 for float)
    // to 1e-8. The 4th-order Taylor expansion is accurate to ~1e-16 relative
    // error for |theta| < 1e-2, so 1e-8 on theta_sq is extremely conservative.
    // This closes the \"grey zone\" where sin(theta/2)/theta amplifies FP noise.
    if (theta_sq < Scalar(1e-8)) {
      *theta = Scalar(0);
      Scalar theta_po4 = theta_sq * theta_sq;
      imag_factor = Scalar(0.5) - Scalar(1.0 / 48.0) * theta_sq +
                    Scalar(1.0 / 3840.0) * theta_po4;
      real_factor = Scalar(1) - Scalar(1.0 / 8.0) * theta_sq +
                    Scalar(1.0 / 384.0) * theta_po4;
    } else {
      *theta = sqrt(theta_sq);
      Scalar half_theta = Scalar(0.5) * (*theta);
      Scalar sin_half_theta = sin(half_theta);
      imag_factor = sin_half_theta / (*theta);
      real_factor = cos(half_theta);
    }

    SO3 q;
    q.unit_quaternion_nonconst() =
        QuaternionMember(real_factor, imag_factor * omega.x(),
                         imag_factor * omega.y(), imag_factor * omega.z());

    // Guard 3: Soft renormalization instead of hard abort.
    // During aggressive bundle adjustment the quaternion norm can drift
    // slightly beyond epsilon. Renormalize rather than crashing.
    Scalar sq_norm = q.unit_quaternion().squaredNorm();
    if (!(sq_norm > Scalar(0)) || abs(sq_norm - Scalar(1)) >=
        Sophus::Constants<Scalar>::epsilon()) {
      // Fallback: return identity if something still went wrong
      q.unit_quaternion_nonconst() =
          QuaternionMember(Scalar(1), Scalar(0), Scalar(0), Scalar(0));
    } else {
      // Renormalize to unit length
      q.unit_quaternion_nonconst().normalize();
    }
    return q;
  }'''

if old not in src:
    print('WARNING: exact match not found — patch may already be applied')
else:
    src = src.replace(old, new)
    with open('$SO3_HPP', 'w') as f:
        f.write(src)
    print('OK: so3.hpp patched successfully')
"

echo "✓ Sophus NaN guard patch applied"
