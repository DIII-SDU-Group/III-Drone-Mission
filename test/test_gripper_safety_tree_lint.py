"""Gripper safety lint over every mission behavior tree (2026-12-04 cable landings).

R1  every CableLanding is preceded by the gripper close command and its
    verification (VerifyGripperCommanded close);
R2  no tree sends a disarm (the user's rule, 2026-12-11: the vehicle is
    disarmed only through a PX4 landing, by PX4's land detector), and nothing
    is forced; in a tree that handles the gripper every arm is immediately
    preceded by a fresh VerifyGripperClosed, and every Land either by a fresh
    VerifyGripperClosed (Leave Cable) or directly by a successful cable
    landing: a unit that can succeed only through a CableLanding success
    (Reach Cable, spec 2026-12-11 F; the mode executor's Land gate checks the
    held latch);
R3  every gripper open is immediately preceded by a release gate
    (CableReleaseGate on the cable, CableLandingReleaseDecision after a failed
    cable landing), and a tree that opens on the cable guards the release.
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


SWITCH_TAGS = {"Switch2", "Switch3", "Switch4", "Switch5", "Switch6"}
NON_FAILING_DECORATORS = {"Inverter", "ForceSuccess"}


def subtree_root(root: ET.Element, tree_id: str) -> ET.Element | None:
    for tree in root.iter("BehaviorTree"):
        if tree.attrib.get("ID") == tree_id:
            children = [child for child in tree if isinstance(child.tag, str)]
            return children[0] if children else None
    return None


def children_of(element: ET.Element) -> list[ET.Element]:
    return [child for child in element if isinstance(child.tag, str)]


def always_fails(element: ET.Element, root: ET.Element) -> bool:
    """The node can never return SUCCESS."""
    identifier = node_id(element)
    children = children_of(element)
    if identifier in {"AlwaysFailure", "ForceFailure"}:
        return True
    if element.tag == "SubTree":
        target = subtree_root(root, element.attrib.get("ID", ""))
        return target is not None and always_fails(target, root)
    if element.tag in SEQUENCES:
        return any(always_fails(child, root) for child in children)
    if element.tag in {"Fallback", "ReactiveFallback"} or element.tag in SWITCH_TAGS:
        return bool(children) and all(always_fails(child, root) for child in children)
    if element.tag == "IfThenElse":
        return len(children) >= 2 and all(always_fails(child, root) for child in children[1:])
    if is_decorator(element) and identifier not in NON_FAILING_DECORATORS:
        return len(children) == 1 and always_fails(children[0], root)
    return False


def succeeds_only_through_cable_landing(element: ET.Element, root: ET.Element) -> bool:
    """Every way the node can return SUCCESS passes a CableLanding that succeeded."""
    identifier = node_id(element)
    children = children_of(element)
    if identifier == "CableLanding":
        return True
    if element.tag == "SubTree":
        target = subtree_root(root, element.attrib.get("ID", ""))
        return target is not None and succeeds_only_through_cable_landing(target, root)
    if element.tag in SEQUENCES:
        return any(succeeds_only_through_cable_landing(child, root) for child in children)
    if element.tag in {"Fallback", "ReactiveFallback"} or element.tag in SWITCH_TAGS:
        return bool(children) and all(
            succeeds_only_through_cable_landing(child, root) or always_fails(child, root) for child in children)
    if element.tag == "IfThenElse":
        return len(children) >= 2 and all(
            succeeds_only_through_cable_landing(child, root) or always_fails(child, root)
            for child in children[1:])
    if is_decorator(element) and identifier not in NON_FAILING_DECORATORS:
        return len(children) == 1 and succeeds_only_through_cable_landing(children[0], root)
    return False


def land_problem(element: ET.Element, root: ET.Element, parents) -> str:
    """Empty when the Land follows a fresh latched check or directly a successful cable landing."""
    problem = preceded_only_by(element, parents, {"VerifyGripperClosed"})
    if not problem:
        return ""
    unit, parent = unit_and_parent(element, parents)
    if parent is None or parent.tag not in SEQUENCES:
        return problem
    previous = previous_unit(unit, parent)
    if previous is not None and succeeds_only_through_cable_landing(previous, root):
        return ""
    return problem + ", nor directly by a unit that succeeds only through a CableLanding success"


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


def mission_disarms(root: ET.Element) -> list[ET.Element]:
    """Every disarm request a tree sends (ModeExecutorAction request 4)."""
    return [element for element in root.iter()
            if node_id(element) == "ModeExecutorAction" and element.attrib.get("action_request_type") == DISARM]


def test_no_tree_sends_a_disarm():
    """Only PX4's land detector disarms (COM_DISARM_LAND): a tree waits for it
    (VerifyDisarmed) instead of sending a disarm."""
    found = []
    for path in tree_files():
        root, _ = parse(path)
        found += [describe(path, element) for element in mission_disarms(root)]
    assert not found, found


def test_every_arm_in_a_gripper_tree_is_preceded_by_a_latched_check():
    for path, _, parents, gripper_tree, element in all_nodes():
        if not gripper_tree:
            continue
        if node_id(element) == "ModeExecutorAction" and element.attrib.get("action_request_type") == ARM:
            problem = preceded_only_by(element, parents, {"VerifyGripperClosed"})
            assert not problem, f"arm: {describe(path, element)}: {problem}"


def test_every_land_in_a_gripper_tree_follows_a_latched_check_or_a_successful_cable_landing():
    lands = 0
    for path, root, parents, gripper_tree, element in all_nodes():
        if not gripper_tree:
            continue
        if node_id(element) == "ModeExecutorAction" and element.attrib.get("action_request_type") == LAND:
            lands += 1
            problem = land_problem(element, root, parents)
            assert not problem, f"land: {describe(path, element)}: {problem}"
    assert lands >= 2


def test_reach_cable_lands_straight_after_the_cable_landing_and_never_disarms():
    root, parents = parse(TREES / "reach_cable_tree.xml")
    lands = [node for node in root.iter()
             if node_id(node) == "ModeExecutorAction" and node.attrib.get("action_request_type") == LAND]
    assert len(lands) == 1
    unit, parent = unit_and_parent(lands[0], parents)
    previous = previous_unit(unit, parent)
    assert previous is not None and previous.tag == "SubTree" and previous.attrib["ID"] == "LandOnCableCoreTree"
    assert succeeds_only_through_cable_landing(previous, root)
    for path in (TREES / "reach_cable_tree.xml", TREES / "reach_cable_tree_simple.xml"):
        tree, _ = parse(path)
        ids = [node_id(node) for node in tree.iter()]
        assert "HoverOnCable" not in ids, path.name
        assert "VehicleSleep" not in ids, path.name
        assert not any(node_id(node) == "ModeExecutorAction" and node.attrib.get("action_request_type") == DISARM
                       for node in tree.iter()), path.name


def test_the_cable_landing_rule_needs_every_alternative_to_fail(tmp_path: Path):
    bad = tmp_path / "bad.xml"
    bad.write_text(
        """<root BTCPP_format="4"><BehaviorTree ID="Bad"><Sequence>
            <Fallback name="landed_or_not">
                <Action ID="CableLanding" name="landing"/>
                <Action ID="LogMessage" name="log" message="m" log_level="1"/>
            </Fallback>
            <Action ID="ModeExecutorAction" name="land_after_any_end" action_request_type="2"/>
            <Fallback name="landed_or_fail">
                <Action ID="CableLanding" name="landing_again"/>
                <Sequence><Action ID="LogMessage" name="log2" message="m" log_level="1"/><AlwaysFailure/></Sequence>
            </Fallback>
            <Action ID="ModeExecutorAction" name="land_after_success" action_request_type="2"/>
        </Sequence></BehaviorTree></root>"""
    )
    root, parents = parse(bad)
    nodes = {node.attrib.get("name"): node for node in root.iter() if "name" in node.attrib}
    assert land_problem(nodes["land_after_any_end"], root, parents) != ""
    assert land_problem(nodes["land_after_success"], root, parents) == ""


def test_every_gripper_open_is_preceded_by_a_release_gate():
    opens = 0
    for path, _, parents, _, element in all_nodes():
        if node_id(element) == "GripperCommand" and element.attrib.get("gripper_command") == "0":
            opens += 1
            problem = preceded_only_by(element, parents, {"CableReleaseGate", "CableLandingReleaseDecision"})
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
    assert mission_disarms(root) == [nodes["disarm"]]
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



def test_reach_cable_leaves_the_conductor_only_after_a_confirmed_release():
    """After the OPEN that follows a failed cable landing, the board must
    confirm the release before the attempt counts as released (and the
    aircraft flies back to the staging position)."""
    for name in ("reach_cable_tree.xml", "reach_cable_tree_simple.xml"):
        root, parents = parse(TREES / name)
        released = [node for node in root.iter()
                    if node.tag == "Script" and "'released'" in node.attrib.get("code", "")]
        assert len(released) == 1, name
        problem = preceded_only_by(released[0], parents, {"WaitCableLandingReleaseConfirmed"})
        assert not problem, f"{name}: {problem}"
