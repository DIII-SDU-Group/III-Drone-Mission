// Custom Operation arguments (arguments_json). The nested target_transform of
// an object target must reach the goal: until 2026-12-11 the nested lookup
// replaced the parsed root with its first nested value, so the offset (nested
// or flat) read as zero and the aircraft was sent onto the object.

#include <gtest/gtest.h>

#include <iii_drone_mission/operations/operation_args.hpp>

using iii_drone::mission::operations::OperationArgs;

TEST(OperationArgs, ANestedTargetTransformIsReadAndTheRootStaysIntact)
{
  const OperationArgs args(
    R"({"target_id": 4, "reference_frame_id": "drone",)"
    R"( "target_transform": {"translation": {"x": 0.25, "z": 1.5}, "rotation": {"z": 0.7071, "w": 0.7071}}})");

  EXPECT_DOUBLE_EQ(args.nestedDouble({"target_transform", "translation", "x"}, "target_transform_translation_x", 0.0), 0.25);
  EXPECT_DOUBLE_EQ(args.nestedDouble({"target_transform", "translation", "y"}, "target_transform_translation_y", 0.0), 0.0);
  EXPECT_DOUBLE_EQ(args.nestedDouble({"target_transform", "translation", "z"}, "target_transform_translation_z", 0.0), 1.5);
  EXPECT_DOUBLE_EQ(args.nestedDouble({"target_transform", "rotation", "z"}, "target_transform_rotation_z", 0.0), 0.7071);
  EXPECT_DOUBLE_EQ(args.nestedDouble({"target_transform", "rotation", "w"}, "target_transform_rotation_w", 1.0), 0.7071);
  // The other arguments are unchanged after the nested lookups.
  EXPECT_EQ(args.intValue("target_id", 0), 4);
  EXPECT_EQ(args.stringValue("reference_frame_id", ""), "drone");
  EXPECT_FALSE(args.has("translation"));
}

TEST(OperationArgs, AFlatKeyIsReadWhenNoNestedValueExists)
{
  // The GUI sends target_transform_translation_z.
  const OperationArgs args(R"({"target_id": 3, "target_transform_translation_z": 1.5})");
  EXPECT_DOUBLE_EQ(args.nestedDouble({"target_transform", "translation", "z"}, "target_transform_translation_z", 0.0), 1.5);
  EXPECT_DOUBLE_EQ(args.nestedDouble({"target_transform", "rotation", "w"}, "target_transform_rotation_w", 1.0), 1.0);
  EXPECT_EQ(args.intValue("target_id", 0), 3);
  EXPECT_FALSE(args.has("target_transform"));
}

TEST(OperationArgs, MissingValuesFallBack)
{
  const OperationArgs args("{}");
  EXPECT_DOUBLE_EQ(args.nestedDouble({"target_transform", "translation", "z"}, "target_transform_translation_z", 0.0), 0.0);
  EXPECT_EQ(args.stringValue("reference_frame_id", "drone"), "drone");
}

TEST(OperationArgs, AnObjectTargetIsInTheDroneFrameAndTheWorldFrameIsRefused)
{
  using iii_drone::mission::operations::ObjectTargetReferenceFrame;
  EXPECT_EQ(ObjectTargetReferenceFrame(OperationArgs(R"({"target_id": 3})")), "drone");
  EXPECT_EQ(ObjectTargetReferenceFrame(OperationArgs(R"({"reference_frame_id": ""})")), "drone");
  EXPECT_EQ(ObjectTargetReferenceFrame(OperationArgs(R"({"reference_frame_id": "cable_gripper"})")), "cable_gripper");
  try {
    ObjectTargetReferenceFrame(OperationArgs(R"({"reference_frame_id": "world"})"));
    FAIL() << "the world frame was accepted";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("'world' is refused"), std::string::npos) << error.what();
    EXPECT_NE(std::string(error.what()).find("only the drone frame"), std::string::npos) << error.what();
  }
}
