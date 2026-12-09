from pathlib import Path
import re
import xml.etree.ElementTree as ET


TREES = Path(__file__).parents[1] / "behavior_trees"
PACKAGE = TREES.parent


def _tree_actions(path: str, tree_id: str):
    root = ET.parse(TREES / path).getroot()
    tree = next(node for node in root.findall("BehaviorTree") if node.attrib["ID"] == tree_id)
    return list(tree.iter())


def _follow_paths(nodes):
    return [node for node in nodes if node.attrib.get("ID") == "FollowWaypointPath"]


def _assert_single_blended_approach(path: str, tree_id: str):
    nodes = _tree_actions(path, tree_id)
    provider = next(node for node in nodes if node.attrib.get("ID") == "PowerlineWaypointProvider")
    follows = _follow_paths(nodes)
    # One path over the whole departure route: no partition at the corridor
    # boundary, no FlyToPosition into the corridor, no separate yaw maneuver.
    assert len(follows) == 1
    follow = follows[0]
    assert follow.attrib["waypoints"] == provider.attrib["waypoints_depart"]
    assert follow.attrib["repeat"] == "false"
    assert follow.attrib["target_yaw"] == provider.attrib["waypoint_target_yaw"]
    assert follow.attrib["final_yaw"] == provider.attrib["cable_facing_yaw"]
    assert follow.attrib["stop_at_indices"] == provider.attrib["depart_stop_indices"]
    assert not any(node.attrib.get("ID") in {"PartitionPointQueue", "SplitPointQueue"} for node in nodes)
    assert not any(node.tag == "LoopPoint" for node in nodes)
    return nodes, follow


def test_reach_tree_flies_one_blended_path_to_the_sensing_position():
    nodes, _ = _assert_single_blended_approach("reach_cable_tree.xml", "FlyToUnderCables")
    assert not any(node.attrib.get("ID") == "FlyToPosition" for node in nodes)


def test_powerline_approach_flies_one_blended_path_to_the_sensing_position():
    nodes, follow = _assert_single_blended_approach("powerline_approach_tree.xml", "PowerlineApproach")
    ordered = [node for node in nodes if node.attrib.get("ID")]
    # The only FlyToPosition is the live gripper alignment after perception.
    ftps = [node for node in ordered if node.attrib.get("ID") == "FlyToPosition"]
    assert [node.attrib["name"] for node in ftps] == ["align_gripper_with_live_cable_yaw"]
    # Perception starts at the sensing position, after the path.
    mapper = next(node for node in ordered if node.attrib.get("name") == "pl_mapper_command_start")
    assert ordered.index(follow) < ordered.index(mapper)


def test_simple_reach_tree_flies_one_blended_path_to_the_sensing_position():
    nodes, _ = _assert_single_blended_approach("reach_cable_tree_simple.xml", "FlyToUnderCables")
    assert not any(node.attrib.get("ID") == "FlyToPosition" for node in nodes)


def test_reach_provider_saves_return_stops_for_leave_cable():
    nodes = _tree_actions("reach_cable_tree.xml", "FlyToUnderCables")
    provider = next(node for node in nodes if node.attrib.get("ID") == "PowerlineWaypointProvider")
    assert provider.attrib["waypoints_return"] == "{@waypoints_return}"
    assert provider.attrib["return_stop_indices"] == "{@return_stop_indices}"


def test_initial_powerline_detection_retry_fits_retained_hover_reference():
    nodes = _tree_actions("reach_cable_tree.xml", "LandOnCableCoreTree")
    detection = next(
        node for node in nodes
        if node.attrib.get("name") == "detect_powerline_retry_until_successful"
    )
    delay = next(
        node for node in detection.iter()
        if node.attrib.get("name") == "delay_while_waiting_for_powerline"
    )
    hover = next(
        node for node in nodes
        if node.attrib.get("name") == "hover_while_waiting_for_powerline"
    )

    attempts = int(detection.attrib["num_attempts"])
    interval_sec = int(delay.attrib["delay_msec"]) / 1000.0
    retained_reference_sec = int(hover.attrib["stop_maneuver_after_timeout_ms"]) / 1000.0

    assert attempts >= 20
    assert attempts * interval_sec < retained_reference_sec


def test_leave_tree_flies_one_blended_return_path():
    nodes = _tree_actions("leave_cable_tree.xml", "FlyToInitPosition")
    follows = _follow_paths(nodes)
    assert len(follows) == 1
    follow = follows[0]
    assert follow.attrib["waypoints"] == "{waypoints}"
    assert follow.attrib["repeat"] == "false"
    assert follow.attrib["target_yaw"] == "{initial_yaw}"
    assert follow.attrib["stop_at_indices"] == "{@return_stop_indices}"
    assert not any(node.attrib.get("ID") in {"PartitionPointQueue", "SplitPointQueue", "FlyToPosition"} for node in nodes)
    leave = _tree_actions("leave_cable_tree.xml", "LeaveCable")
    subtree = next(node for node in leave if node.attrib.get("ID") == "FlyToInitPosition")
    assert subtree.attrib["waypoints"] == "{@waypoints_return}"


SPEED_OVERRIDE_ATTRIBUTES = {
    "nominal_speed_m_s", "max_acceleration_m_s2", "max_jerk_m_s3",
    "speed_m_s", "max_velocity_m_s", "velocity_m_s", "max_yaw_rate_rad_s", "yaw_rate_rad_s",
}


def test_no_tree_overrides_the_configured_flight_limits():
    # Every action flies at the parameter set's trajectory interpolation
    # limits: no tree may hard-code a speed, acceleration, jerk or yaw rate.
    offenders = []
    for path in sorted(TREES.glob("*.xml")):
        if path.name == "models.xml":
            continue
        for node in ET.parse(path).getroot().iter():
            for attribute in node.attrib:
                if attribute in SPEED_OVERRIDE_ATTRIBUTES:
                    offenders.append(f"{path.name}:{node.attrib.get('name', node.tag)}:{attribute}")
    assert not offenders, offenders
    models = (TREES / "models.xml").read_text()
    for attribute in ("nominal_speed_m_s", "max_acceleration_m_s2", "max_jerk_m_s3"):
        assert attribute not in models
    node_source = (PACKAGE / "src/behavior/action_nodes/follow_waypoint_path_maneuver_action_node.cpp").read_text()
    for attribute in ("nominal_speed_m_s", "max_acceleration_m_s2", "max_jerk_m_s3"):
        assert f'"{attribute}"' not in node_source


def test_no_mission_specification_overrides_the_configured_flight_limits():
    specifications = PACKAGE / "mission_specification"
    for path in sorted(specifications.iterdir()):
        text = path.read_text()
        for attribute in SPEED_OVERRIDE_ATTRIBUTES:
            assert f"{attribute}:" not in text, f"{path.name}: {attribute}"


def test_blended_fly_to_position_hands_over_only_to_fly_to_position():
    # A blended FlyToPosition hands over in motion; only FlyToPosition
    # continues its reference (Core refuses a FollowWaypointPath there).
    for path in sorted(TREES.glob("*.xml")):
        if path.name == "models.xml":
            continue
        for parent in ET.parse(path).getroot().iter():
            children = [child for child in parent if child.tag is not ET.Comment]
            for index, child in enumerate(children):
                if child.attrib.get("ID") != "FlyToPosition" or child.attrib.get("blend_to_next") != "true":
                    continue
                if parent.tag in {"Sequence", "SequenceWithMemory"} and index + 1 < len(children):
                    successor = children[index + 1]
                    assert successor.attrib.get("ID") == "FlyToPosition", (path.name, child.attrib.get("name"))


def test_powerline_provider_parameter_reads_are_declared_in_its_runtime_scope():
    provider = (
        PACKAGE / "src/behavior/action_nodes/powerline_waypoint_provider_action_node.cpp"
    ).read_text()
    provider = re.sub(r"//[^\n]*", "", provider)
    reads = set(re.findall(r'GetParameter\(\s*"([^"]+)"', provider))
    optional_reads = set(re.findall(r'HasParameter\(\s*"([^"]+)"', provider))
    required_reads = reads - optional_reads

    tree_provider = (PACKAGE / "src/behavior/trees/tree_provider.cpp").read_text()
    scope = tree_provider.split(
        'CreateConfiguration("powerline_waypoint_provider_action_node", {', 1
    )[1].split("});", 1)[0]
    entries = set(re.findall(r'ConfigurationEntry\("([^"]+)"', scope))
    declarations = set(re.findall(r'DeclareParameter\("([^"]+)"', tree_provider))

    assert required_reads <= entries, (
        f"provider reads absent from scoped configuration: {required_reads - entries}"
    )
    assert required_reads <= declarations, (
        f"provider reads absent from node declarations: {required_reads - declarations}"
    )
