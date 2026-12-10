"""Gripper safety lint over every mission behavior tree (2026-12-04 cable landings).

R1  every CableLanding is preceded by the gripper close command and its
    verification (VerifyGripperCommanded close);
R2  every disarm is non-forced and immediately preceded by a fresh
    VerifyGripperClosed; in a tree that handles the gripper, every Land and
    every arm is too;
R3  every gripper open is immediately preceded by a release gate
    (CableReleaseGate on the cable, GripperUnlatchedInFlight after a failed
    landing), and a tree that opens on the cable guards the release.
R4  in a tree that opens the gripper on the cable (CableReleaseGate), every
    CableTakeoff is immediately preceded by WaitGripperReleaseConfirmed: the
    take-off is never requested before the board confirms the release.

"Immediately preceded": the previous sibling in the enclosing Sequence of the
node (with its decorators, e.g. retries and delays) consists of nothing but
the required check (log messages in between are skipped).
"""

from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml


PACKAGE = Path(__file__).parents[1]
TREES = PACKAGE / "behavior_trees"

DECORATOR_TAGS = {
    "RetryUntilSuccessful",
    "Delay",
    "ForceFailure",
    "ForceSuccess",
    "Inverter",
    "Timeout",
    "Repeat",
    "KeepRunningUntilFailure",
    "RunOnce",
    "Decorator",
    "LoopPoint",
}
CONTROL_TAGS = {
    "Sequence",
    "SequenceWithMemory",
    "ReactiveSequence",
    "Fallback",
    "ReactiveFallback",
    "Parallel",
    "ParallelAll",
    "IfThenElse",
    "WhileDoElse",
    "Switch2",
    "Switch3",
    "BehaviorTree",
}
SEQUENCES = {"Sequence", "SequenceWithMemory", "ReactiveSequence"}
GRIPPER_NODES = {"GripperCommand", "CableLanding", "CableTakeoff", "HoverOnCable"}
SKIPPED_PREDECESSORS = {"LogMessage"}

DISARM, LAND, ARM = "4", "2", "3"


def node_id(element: ET.Element) -> str:
    if element.tag in {"Action", "Condition", "Decorator", "Control"}:
        return element.attrib.get("ID", "")
    return element.tag


def is_decorator(element: ET.Element) -> bool:
    return element.tag in DECORATOR_TAGS or element.tag == "Decorator"


def leaves(element: ET.Element) -> list[ET.Element]:
    found = []
    for child in element.iter():
        if child.tag in CONTROL_TAGS or is_decorator(child) or child.tag == "root":
            continue
        found.append(child)
    return found


def tree_files() -> list[Path]:
    return sorted(path for path in TREES.glob("*.xml") if path.name != "models.xml")


def parse(path: Path) -> tuple[ET.Element, dict[ET.Element, ET.Element]]:
    root = ET.parse(path).getroot()
    parents = {child: parent for parent in root.iter() for child in parent}
    return root, parents


def unit_and_parent(element, parents):
    """The node with its decorators, and the control node holding it."""
    unit = element
    while parents.get(unit) is not None and is_decorator(parents[unit]):
        unit = parents[unit]
    return unit, parents.get(unit)


def previous_unit(unit, parent):
    children = list(parent)
    index = children.index(unit)
    for candidate in reversed(children[:index]):
        if all(node_id(leaf) in SKIPPED_PREDECESSORS for leaf in leaves(candidate)):
            continue
        return candidate
    return None


def preceded_only_by(element, parents, allowed: set[str]) -> str:
    """Empty when the node is immediately preceded by allowed checks only."""
    unit, parent = unit_and_parent(element, parents)
    if parent is None or parent.tag not in SEQUENCES:
        return f"not in a Sequence (parent {None if parent is None else parent.tag})"
    previous = previous_unit(unit, parent)
    if previous is None:
        return "first in its Sequence"
    ids = {node_id(leaf) for leaf in leaves(previous)}
    if not ids or not ids <= allowed:
        return f"preceded by {sorted(ids)}, not only {sorted(allowed)}"
    return ""


def describe(path: Path, element: ET.Element) -> str:
    return f"{path.name}: {node_id(element)} '{element.attrib.get('name', '')}'"


def all_nodes():
    for path in tree_files():
        root, parents = parse(path)
        gripper_tree = any(node_id(node) in GRIPPER_NODES for node in root.iter())
        for element in root.iter():
            yield path, root, parents, gripper_tree, element


def test_there_are_trees_to_lint():
    names = {path.name for path in tree_files()}
    assert {"reach_cable_tree.xml", "leave_cable_tree.xml", "reach_cable_tree_simple.xml"} <= names


def test_every_installed_mission_tree_is_linted():
    linted = {path.name for path in tree_files()}
    for specification in (PACKAGE / "mission_specification").iterdir():
        document = yaml.safe_load(specification.read_text())
        for entry in document.get("entries", []):
            assert Path(entry["behavior_tree_xml_file"]).name in linted, specification.name


def test_no_disarm_is_forced():
    for path, _, _, _, element in all_nodes():
        if node_id(element) == "ModeExecutorAction":
            assert element.attrib.get("force_disarm", "false").lower() == "false", describe(path, element)


def test_every_disarm_is_preceded_by_a_fresh_latched_check():
    disarms = 0
    for path, _, parents, _, element in all_nodes():
        if node_id(element) == "ModeExecutorAction" and element.attrib.get("action_request_type") == DISARM:
            disarms += 1
            problem = preceded_only_by(element, parents, {"VerifyGripperClosed"})
            assert not problem, f"{describe(path, element)}: {problem}"
    assert disarms >= 2


@pytest.mark.parametrize("request_type,label", [(LAND, "land"), (ARM, "arm")])
def test_every_land_and_arm_in_a_gripper_tree_is_preceded_by_a_latched_check(request_type, label):
    for path, _, parents, gripper_tree, element in all_nodes():
        if not gripper_tree:
            continue
        if node_id(element) == "ModeExecutorAction" and element.attrib.get("action_request_type") == request_type:
            problem = preceded_only_by(element, parents, {"VerifyGripperClosed"})
            assert not problem, f"{label}: {describe(path, element)}: {problem}"


def test_every_gripper_open_is_preceded_by_a_release_gate():
    opens = 0
    for path, _, parents, _, element in all_nodes():
        if node_id(element) == "GripperCommand" and element.attrib.get("gripper_command") == "0":
            opens += 1
            problem = preceded_only_by(element, parents, {"CableReleaseGate", "GripperUnlatchedInFlight"})
            assert not problem, f"{describe(path, element)}: {problem}"
    assert opens >= 3


def test_every_release_on_the_cable_is_guarded_until_the_takeoff():
    for path in tree_files():
        root, _ = parse(path)
        ids = [node_id(node) for node in root.iter()]
        if "CableReleaseGate" in ids:
            assert "GuardCableRelease" in ids, path.name
            guard = next(node for node in root.iter() if node_id(node) == "GuardCableRelease")
            assert any(node_id(leaf) == "CableTakeoff" for leaf in leaves(guard)), path.name


def test_every_takeoff_from_the_cable_waits_for_the_confirmed_release():
    takeoffs = 0
    for path in tree_files():
        root, parents = parse(path)
        if not any(node_id(node) == "CableReleaseGate" for node in root.iter()):
            continue
        for element in root.iter():
            if node_id(element) == "CableTakeoff":
                takeoffs += 1
                problem = preceded_only_by(element, parents, {"WaitGripperReleaseConfirmed"})
                assert not problem, f"{describe(path, element)}: {problem}"
    assert takeoffs >= 1


def test_every_cable_landing_follows_a_verified_close():
    landings = 0
    for path, _, parents, _, element in all_nodes():
        if node_id(element) != "CableLanding":
            continue
        landings += 1
        problem = preceded_only_by(element, parents, {"VerifyGripperCommanded"})
        assert not problem, f"{describe(path, element)}: {problem}"
        unit, parent = unit_and_parent(element, parents)
        verify_unit = previous_unit(unit, parent)
        verify = next(leaf for leaf in leaves(verify_unit) if node_id(leaf) == "VerifyGripperCommanded")
        assert verify.attrib.get("command", "close") == "close", describe(path, element)
        close_unit = previous_unit(verify_unit, parent)
        assert close_unit is not None, describe(path, element)
        close = [leaf for leaf in leaves(close_unit)]
        assert [node_id(leaf) for leaf in close] == ["GripperCommand"], describe(path, element)
        assert close[0].attrib.get("gripper_command") == "1", describe(path, element)
    assert landings >= 2


def test_only_the_gate_nodes_open_and_nothing_else_is_forced_anywhere():
    # A forced disarm can also not be spelled as a port value elsewhere.
    for path in tree_files():
        text = path.read_text()
        assert 'force_disarm="true"' not in text, path.name


def test_the_lint_catches_an_unguarded_disarm_and_open(tmp_path: Path):
    bad = tmp_path / "bad.xml"
    bad.write_text(
        """<root BTCPP_format="4"><BehaviorTree ID="Bad"><Sequence>
            <Action ID="ModeExecutorAction" name="land" action_request_type="2"/>
            <Action ID="LogMessage" name="log" message="m" log_level="1"/>
            <Action ID="ModeExecutorAction" name="disarm" action_request_type="4"/>
            <RetryUntilSuccessful num_attempts="3"><Condition ID="CableReleaseGate"/></RetryUntilSuccessful>
            <Action ID="GripperCommand" name="open" gripper_command="0"/>
            <Action ID="GripperCommand" name="open_again" gripper_command="0"/>
        </Sequence></BehaviorTree></root>"""
    )
    root, parents = parse(bad)
    nodes = {node.attrib.get("name"): node for node in root.iter() if "name" in node.attrib}
    assert preceded_only_by(nodes["disarm"], parents, {"VerifyGripperClosed"}) != ""
    assert preceded_only_by(nodes["open"], parents, {"CableReleaseGate"}) == ""
    assert preceded_only_by(nodes["open_again"], parents, {"CableReleaseGate"}) != ""


def test_no_tree_times_a_wait_on_the_wall_clock():
    """BT.CPP's Delay and Sleep run on the wall clock: a window that judges the
    vehicle or the world (a retried check, a settle time) would be cut short in
    a simulation slower than real time. Trees use VehicleDelay and VehicleSleep
    (the vehicle's time: simulation time in SIM, steady on the aircraft)."""
    found = []
    for path in tree_files():
        root, _ = parse(path)
        for element in root.iter():
            if element.tag in {"Delay", "Sleep"} or (
                element.tag in {"Action", "Decorator"} and element.attrib.get("ID") in {"Delay", "Sleep"}
            ):
                found.append(f"{path.name}: {element.tag} {element.attrib.get('name', '')}")
    assert not found, found

