// SPDX-License-Identifier: Apache-2.0

#pragma once

namespace upkie::cpp::interfaces {

//! Default values for servo actions.
namespace default_action {

//! Feedforward torque in N⋅m
constexpr double kFeedforwardTorque = 0.0;

//! Joint velocity in rad/s.
constexpr double kVelocity = 0.0;

//! Scaling coefficient (no unit) applied to position feedback.
constexpr double kKpScale = 1.0;

//! Scaling coefficient (no unit) applied to velocity feedback.
constexpr double kKdScale = 1.0;

/*! Integral gain scale (no unit), zero to disable the integrator.
 *
 * The integral term is computed by the spine (moteus servos have no runtime
 * ki scale), with gain `ki_scale * kBaseKi` in N⋅m / (rad⋅s).
 */
constexpr double kKiScale = 0.0;

//! Base integral gain of the spine-side integrator, in N⋅m / (rad⋅s).
constexpr double kBaseKi = 1.0;

/*! Maximum time step for the spine-side integrator, in seconds.
 *
 * Longer gaps between two cycles (e.g. after a pause) are clamped to this.
 */
constexpr double kMaxIntegratorTimestep = 0.01;

/*! Maximum torque any servo (mj5208 or qdd100) is allowed to apply, in N⋅m.
 *
 * This default is set to a safe value. Agents are expected to set maximum
 * torques to values suitable to the actuators (qdd100 in the hips and knees,
 * mj5208 in the wheels).
 */
constexpr double kMaximumTorque = 1.0;

}  // namespace default_action

}  // namespace upkie::cpp::interfaces
