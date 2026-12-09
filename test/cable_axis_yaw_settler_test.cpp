#include <gtest/gtest.h>

#include <iii_drone_mission/behavior/condition_nodes/get_gripper_alignment_yaw_condition_node.hpp>

#include <chrono>
#include <cmath>
#include <optional>

using iii_drone::behavior::CableAxisYawSettler;

namespace {

    using Clock = std::chrono::steady_clock;

    Clock::time_point atSeconds(double seconds) {
        return Clock::time_point(std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(seconds)
        ));
    }

} // namespace

TEST(CableAxisYawSettler, AcceptsStableRecentWindowAfterSlowMapperConvergence) {
    CableAxisYawSettler settler;
    std::optional<double> settled_yaw;

    for (int sample = 0; sample <= 120; ++sample) {
        const double seconds = sample * 0.1;
        const double converging_yaw = 0.16 * (1.0 - std::exp(-seconds / 3.0));
        settled_yaw = settler.addSample(converging_yaw, atSeconds(seconds), 1.5, 0.08, 6);
    }

    ASSERT_TRUE(settled_yaw);
    EXPECT_NEAR(*settled_yaw, 0.156, 0.01);
    EXPECT_LT(settler.sampleCount(), 20U);
    EXPECT_GE(settler.sampleSpanSeconds(), 1.5);
    EXPECT_LE(settler.maxDeviationRadians(), 0.08);
}

TEST(CableAxisYawSettler, RejectsUnstableRecentWindow) {
    CableAxisYawSettler settler;
    std::optional<double> settled_yaw;

    for (int sample = 0; sample <= 30; ++sample) {
        const double seconds = sample * 0.1;
        const double oscillating_yaw = sample % 2 == 0 ? -0.12 : 0.12;
        settled_yaw = settler.addSample(oscillating_yaw, atSeconds(seconds), 1.5, 0.08, 6);
    }

    EXPECT_FALSE(settled_yaw);
    EXPECT_GT(settler.maxDeviationRadians(), 0.08);
}

TEST(CableAxisYawSettler, TreatsOppositeCableDirectionsAsSameAxis) {
    CableAxisYawSettler settler;
    std::optional<double> settled_yaw;

    for (int sample = 0; sample <= 20; ++sample) {
        const double yaw = sample % 2 == 0 ? M_PI_2 - 0.01 : -M_PI_2 + 0.01;
        settled_yaw = settler.addSample(yaw, atSeconds(sample * 0.1), 1.5, 0.08, 6);
    }

    ASSERT_TRUE(settled_yaw);
    EXPECT_NEAR(std::abs(*settled_yaw), M_PI_2, 0.02);
}

// ---------------------------------------------------------------------------
// GetGripperAlignmentYaw's corridor and camera checks (2026-12-08 15-30-16Z:
// an 83 deg turn from a cable direction that had wandered off the corridor).

#include <iii_drone_core/utils/math.hpp>
#include <iii_drone_mission/behavior/powerline_geometry.hpp>
#include <iii_drone_mission/mission/camera_direction_state.hpp>

namespace {
constexpr double kCorridorDeg = M_PI / 180.0;
}  // namespace

TEST(GripperAlignmentCorridorTest, LineAxisYawFromWorldOrientation)
{
  using iii_drone::behavior::powerline_geometry::CableAxisWorldYaw;
  const auto q = iii_drone::math::eulToQuat(iii_drone::types::euler_angles_t(0, 0, 75.85 * kCorridorDeg));
  const auto yaw = CableAxisWorldYaw(q);
  ASSERT_TRUE(yaw.has_value());
  EXPECT_NEAR(*yaw, 75.85 * kCorridorDeg, 1e-5);

  iii_drone::types::quaternion_t bad = q;
  bad(1) = std::nanf("");
  EXPECT_FALSE(CableAxisWorldYaw(bad).has_value());
}

TEST(GripperAlignmentCorridorTest, AcceptsOnlyAxesNearTheCorridor)
{
  using iii_drone::behavior::powerline_geometry::CableAxisWithinCorridor;
  const double corridor = 75.85 * kCorridorDeg;
  const double tolerance = 0.35;
  EXPECT_TRUE(CableAxisWithinCorridor(corridor + 10.0 * kCorridorDeg, corridor, tolerance));
  // The other direction of the same axis.
  EXPECT_TRUE(CableAxisWithinCorridor(corridor - M_PI + 5.0 * kCorridorDeg, corridor, tolerance));
  // 15:33:09: the fused direction was about 83 deg off.
  EXPECT_FALSE(CableAxisWithinCorridor(corridor + 83.0 * kCorridorDeg, corridor, tolerance));
  EXPECT_FALSE(CableAxisWithinCorridor(std::nan(""), corridor, tolerance));
}

TEST(GripperAlignmentCorridorTest, CameraDirectionStateHoldsOnlyOnFreshUnavailable)
{
  iii_drone::mission::CameraDirectionState state;
  const auto t0 = iii_drone::mission::CameraDirectionState::Clock::now();
  EXPECT_FALSE(state.Unavailable(t0).has_value());

  state.Report("unavailable: no camera line detected in the last 3.0 s", t0);
  ASSERT_TRUE(state.Unavailable(t0 + std::chrono::seconds(1)).has_value());
  EXPECT_FALSE(state.Unavailable(t0 + std::chrono::seconds(4)).has_value());

  state.NoteHold("camera direction unavailable", t0);
  ASSERT_TRUE(state.CurrentHold(t0 + std::chrono::seconds(2)).has_value());
  EXPECT_FALSE(state.CurrentHold(t0 + std::chrono::seconds(6)).has_value());

  state.Report("available", t0 + std::chrono::seconds(1));
  EXPECT_FALSE(state.Unavailable(t0 + std::chrono::seconds(1)).has_value());
}
