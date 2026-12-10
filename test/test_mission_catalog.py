from __future__ import annotations

import hashlib
import json
import shutil
import subprocess
from pathlib import Path

import pytest

from iii_drone_mission.mission_catalog import (
    CatalogError,
    canonical_json,
    content_hash,
    generate_catalogs,
    materialize_field_catalog,
    source_drift,
    verify_catalog,
)


def _node_contract(path: Path, *, allowlists: dict[str, list[str]] | None = None) -> Path:
    def action(node_id: str) -> dict:
        return {
            "builtin": False,
            "id": node_id,
            "ports": [
                {
                    "default": "",
                    "description": "target",
                    "direction": "INPUT",
                    "name": "target",
                    "type": "std::string",
                }
            ],
            "type": "ACTION",
        }

    payload = {
        "nodes": [
            {"builtin": True, "id": "Sequence", "ports": [], "type": "CONTROL"},
            action("CableLanding"),
            action("InjectFault"),
            action("TestAction"),
        ],
        "profile_node_allowlists": {"opti_track": ["TestAction"]} if allowlists is None else allowlists,
        "schema": "iii.behavior-node-contract/v1",
    }
    payload["contract_hash"] = content_hash(payload)
    path.write_bytes(canonical_json(payload) + b"\n")
    return path


def _tree(path: Path, *, node: str = "TestAction", attributes: str = 'target="tower"') -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        f'<root BTCPP_format="4" main_tree_to_execute="Main">'
        f'<BehaviorTree ID="Main"><Sequence><Action ID="{node}" {attributes}/></Sequence></BehaviorTree>'
        f'</root>\n'
    )


def _spec(path: Path, tree: str = "behavior_trees/main.xml", capabilities: list[str] | None = None) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    declaration = (
        "required_capabilities: [" + ", ".join(capabilities) + "]\n" if capabilities is not None else ""
    )
    path.write_text(
        declaration
        + "executor_owned_mode: inspect\n"
        "entries:\n"
        "  - key: inspect\n"
        "    mode_name: Inspect\n"
        f"    behavior_tree_xml_file: {tree}\n"
        "    allow_activate_when_disarmed: false\n"
    )


def _fixture(tmp_path: Path) -> dict[str, Path]:
    source = tmp_path / "source"
    source.mkdir(parents=True)
    _tree(source / "behavior_trees/main.xml")
    _spec(source / "mission_specification/production.yaml")
    _spec(source / "mission_specification/experimental.yaml")
    _spec(source / "mission_specification/test.yaml")
    registrations = tmp_path / "registrations.tsv"
    registrations.write_text(
        "inspection-production\t"
        f"{source / 'mission_specification/production.yaml'}\tproduction\tactive\t"
        "hil,opti_track,real,sim\thil,opti_track,real,sim\n"
        "inspection-experimental\t"
        f"{source / 'mission_specification/experimental.yaml'}\texperimental\tactive\t"
        "hil,opti_track,real,sim\t\n"
        "inspection-test\t"
        f"{source / 'mission_specification/test.yaml'}\ttest\tactive\tsim\t\n"
    )
    interface = tmp_path / "MissionModeStatus.msg"
    interface.write_text("string active_catalog_id\n")
    runtime = source / "config/runtime.json"
    runtime.parent.mkdir(parents=True)
    runtime.write_text(
        json.dumps({"schema": "iii.mission-runtime-contract/v1", "selection": "catalog-id"}) + "\n"
    )
    models = tmp_path / "models.xml"
    models.write_text("<root><TreeNodesModel/></root>\n")
    return {
        "source": source,
        "registrations": registrations,
        "node": _node_contract(tmp_path / "nodes.json"),
        "interface": interface,
        "runtime": runtime,
        "models": models,
        "local": tmp_path / "out/local",
        "qualified": tmp_path / "out/qualified",
        "field": tmp_path / "out/field-candidates",
    }


def _generate(paths: dict[str, Path]) -> dict[str, str]:
    return generate_catalogs(
        source_root=paths["source"],
        registrations_path=paths["registrations"],
        node_contract_path=paths["node"],
        interface_contract_paths=[paths["interface"]],
        runtime_contract_path=paths["runtime"],
        models_xml_path=paths["models"],
        build_contract_paths=[paths["runtime"]],
        local_output=paths["local"],
        qualified_output=paths["qualified"],
        field_candidates_output=paths["field"],
    )


def _configure_registration_project(tmp_path: Path, declarations: str):
    source = tmp_path / "cmake-source"
    source.mkdir()
    (source / "mission.yaml").write_text("executor_owned_mode: inspect\nentries: []\n")
    module = Path(__file__).resolve().parents[1] / "cmake/IIIRegisterMission.cmake"
    (source / "CMakeLists.txt").write_text(
        "cmake_minimum_required(VERSION 3.16)\n"
        "project(mission_registration_contract NONE)\n"
        f'include("{module}")\n'
        f"{declarations}\n"
        'iii_write_mission_registrations("${CMAKE_BINARY_DIR}/registrations.tsv")\n'
    )
    build = tmp_path / "cmake-build"
    process = subprocess.run(
        ["cmake", "-S", str(source), "-B", str(build)],
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    return process, build


def test_cmake_registration_contract_is_stable_and_sorted(tmp_path: Path):
    process, build = _configure_registration_project(
        tmp_path,
        "iii_register_mission(ID z-mission SPECIFICATION mission.yaml CLASSIFICATION test PROFILES sim)\n"
        "iii_register_mission(ID a-mission SPECIFICATION CMakeLists.txt CLASSIFICATION production "
        "PROFILES sim real DEFAULT_FOR sim real)",
    )
    assert process.returncode == 0, process.stdout
    lines = (build / "registrations.tsv").read_text().splitlines()
    assert lines[0].startswith("a-mission\t")
    assert lines[0].endswith("\tproduction\tactive\treal,sim\treal,sim")
    assert lines[1].startswith("z-mission\t")


def test_json_registrations_register_through_the_same_validation(tmp_path: Path):
    registrations = tmp_path / "registrations.json"
    registrations.write_text(
        json.dumps(
            {
                "schema": "iii.mission-registrations/v1",
                "missions": [
                    {"id": "z-mission", "specification": "mission.yaml", "classification": "test",
                     "profiles": ["sim"]},
                    {"id": "a-mission", "specification": "CMakeLists.txt", "classification": "production",
                     "status": "active", "profiles": ["sim", "real"], "default_for": ["sim", "real"]},
                ],
            }
        )
    )
    process, build = _configure_registration_project(
        tmp_path, f'iii_register_missions_from_json("{registrations}")'
    )
    assert process.returncode == 0, process.stdout
    lines = (build / "registrations.tsv").read_text().splitlines()
    assert lines[0].startswith("a-mission\t")
    assert lines[0].endswith("\tproduction\tactive\treal,sim\treal,sim")
    assert lines[1].startswith("z-mission\t") and lines[1].endswith("\ttest\tactive\tsim\t")


@pytest.mark.parametrize(
    ("missions", "message"),
    [
        ([{"id": "bad-profile", "specification": "mission.yaml", "classification": "production",
           "profiles": ["moon"]}], "unknown profile moon"),
        ([{"id": "no-profiles", "specification": "mission.yaml", "classification": "production"}],
         "has no profiles"),
        ([], "declares no missions"),
    ],
)
def test_json_registrations_fail_closed(tmp_path: Path, missions: list, message: str):
    registrations = tmp_path / "registrations.json"
    registrations.write_text(json.dumps({"schema": "iii.mission-registrations/v1", "missions": missions}))
    process, _build = _configure_registration_project(
        tmp_path, f'iii_register_missions_from_json("{registrations}")'
    )
    assert process.returncode != 0
    assert message in process.stdout


def test_the_package_registers_its_missions_from_the_registrations_file():
    package = Path(__file__).resolve().parents[1]
    document = json.loads((package / "config/mission_registrations.json").read_text())
    assert document["schema"] == "iii.mission-registrations/v1"
    assert "iii_register_mission(" not in (package / "CMakeLists.txt").read_text()
    for mission in document["missions"]:
        assert (package / mission["specification"]).is_file(), mission["id"]


@pytest.mark.parametrize(
    ("declarations", "message"),
    [
        (
            "iii_register_mission(ID duplicate SPECIFICATION mission.yaml CLASSIFICATION production PROFILES sim)\n"
            "iii_register_mission(ID duplicate SPECIFICATION CMakeLists.txt CLASSIFICATION test PROFILES sim)",
            "duplicate iii_register_mission ID",
        ),
        (
            "iii_register_mission(ID missing SPECIFICATION absent.yaml "
            "CLASSIFICATION production PROFILES sim)",
            "specification is missing",
        ),
        (
            "iii_register_mission(ID missing-class SPECIFICATION mission.yaml PROFILES sim)",
            "requires CLASSIFICATION",
        ),
        (
            "iii_register_mission(ID bad-profile SPECIFICATION mission.yaml "
            "CLASSIFICATION production PROFILES moon)",
            "unknown profile moon",
        ),
        (
            "iii_register_mission(ID bad-default SPECIFICATION mission.yaml CLASSIFICATION production PROFILES real DEFAULT_FOR sim)",
            "default for disallowed profile sim",
        ),
    ],
)
def test_cmake_registration_contract_fails_closed(tmp_path: Path, declarations: str, message: str):
    process, _build = _configure_registration_project(tmp_path, declarations)
    assert process.returncode != 0
    assert message in process.stdout


def test_valid_closure_is_content_addressed_deterministic_and_source_independent(tmp_path: Path):
    paths = _fixture(tmp_path)
    first = _generate(paths)
    first_bytes = (paths["local"] / "catalog.json").read_bytes()
    second = _generate(paths)
    assert second == first
    assert (paths["local"] / "catalog.json").read_bytes() == first_bytes

    catalog = verify_catalog(paths["local"], expected_scope="local")
    dependencies = catalog["entries"][0]["dependencies"]
    assert len(dependencies) == 2
    shutil.rmtree(paths["source"])
    assert verify_catalog(paths["local"])["catalog_hash"] == catalog["catalog_hash"]


def test_source_state_detects_asset_contract_interface_and_unclassified_drift(tmp_path: Path):
    paths = _fixture(tmp_path)
    _generate(paths)
    interface_root = tmp_path / "interfaces/msg"
    interface_root.mkdir(parents=True)
    shutil.copy2(paths["interface"], interface_root / paths["interface"].name)
    assert source_drift(
        source_root=paths["source"],
        catalog_directory=paths["local"],
        interface_directory=tmp_path / "interfaces",
    ) == []

    _tree(paths["source"] / "behavior_trees/main.xml", attributes='target="changed"')
    _spec(paths["source"] / "mission_specification/new.yaml")
    (interface_root / paths["interface"].name).write_text("string changed_contract\n")
    reasons = source_drift(
        source_root=paths["source"],
        catalog_directory=paths["local"],
        interface_directory=tmp_path / "interfaces",
    )
    assert "changed source file: behavior_trees/main.xml" in reasons
    assert "new or unclassified mission specification: mission_specification/new.yaml" in reasons
    assert "changed installed interface contract: MissionModeStatus.msg" in reasons


@pytest.mark.parametrize("reference", ["/tmp/tree.xml", "../tree.xml", "$TREE/tree.xml", "missing.xml"])
def test_absolute_escaping_expanded_and_missing_references_fail(tmp_path: Path, reference: str):
    paths = _fixture(tmp_path)
    _spec(paths["source"] / "mission_specification/production.yaml", reference)
    with pytest.raises(CatalogError, match="package-relative|missing|escapes"):
        _generate(paths)


def test_malformed_yaml_and_xml_fail(tmp_path: Path):
    paths = _fixture(tmp_path)
    (paths["source"] / "mission_specification/production.yaml").write_text("entries: [\n")
    with pytest.raises(CatalogError, match="malformed YAML"):
        _generate(paths)
    paths = _fixture(tmp_path / "xml")
    (paths["source"] / "behavior_trees/main.xml").write_text("<root>")
    with pytest.raises(CatalogError, match="malformed XML"):
        _generate(paths)


def test_duplicate_and_unclassified_specifications_fail(tmp_path: Path):
    paths = _fixture(tmp_path)
    paths["registrations"].write_text(
        paths["registrations"].read_text()
        + paths["registrations"].read_text().splitlines()[0]
        + "\n"
    )
    with pytest.raises(CatalogError, match="duplicate mission catalog ID"):
        _generate(paths)
    paths = _fixture(tmp_path / "unclassified")
    _spec(paths["source"] / "mission_specification/forgotten-test.yaml")
    with pytest.raises(CatalogError, match="unclassified mission specifications"):
        _generate(paths)


@pytest.mark.parametrize(
    ("node", "attributes", "message"),
    [
        ("Unavailable", 'target="tower"', "unavailable node"),
        ("TestAction", 'unknown_port="tower"', "unavailable ports"),
    ],
)
def test_unavailable_node_and_port_fail(tmp_path: Path, node: str, attributes: str, message: str):
    paths = _fixture(tmp_path)
    _tree(paths["source"] / "behavior_trees/main.xml", node=node, attributes=attributes)
    with pytest.raises(CatalogError, match=message):
        _generate(paths)


def test_node_and_runtime_compatibility_mismatch_fail(tmp_path: Path):
    paths = _fixture(tmp_path)
    document = json.loads(paths["node"].read_text())
    document["nodes"][1]["ports"][0]["name"] = "changed"
    paths["node"].write_bytes(canonical_json(document) + b"\n")
    with pytest.raises(CatalogError, match="identity mismatch"):
        _generate(paths)
    paths = _fixture(tmp_path / "runtime")
    paths["runtime"].write_text(json.dumps({"schema": "wrong"}))
    with pytest.raises(CatalogError, match="runtime contract schema"):
        _generate(paths)


def test_qualified_and_field_catalog_classification_is_fail_closed(tmp_path: Path):
    paths = _fixture(tmp_path)
    _generate(paths)
    qualified = verify_catalog(paths["qualified"], expected_scope="qualified")
    assert [(entry["id"], entry["classification"]) for entry in qualified["entries"]] == [
        ("inspection-production", "production")
    ]
    assert set(qualified["profiles"]) == {"hil", "opti_track", "real"}
    assert qualified["entries"][0]["profiles"] == ["hil", "opti_track", "real"]
    assert qualified["profiles"]["opti_track"]["default_entry_id"] == "inspection-production"

    selected = tmp_path / "selected-field"
    field = materialize_field_catalog(
        candidates_directory=paths["field"],
        output=selected,
        include_experimental=["inspection-experimental"],
    )
    assert field["scope"] == "field"
    assert field["field_selection"]["included_experimental"] == ["inspection-experimental"]
    assert "EXPERIMENTAL" in field["field_selection"]["warning"]
    with pytest.raises(CatalogError, match="unknown or non-experimental"):
        materialize_field_catalog(
            candidates_directory=paths["field"],
            output=tmp_path / "invalid-field",
            include_experimental=["inspection-production"],
        )


def test_catalog_and_asset_tamper_are_detected(tmp_path: Path):
    paths = _fixture(tmp_path)
    _generate(paths)
    catalog_path = paths["local"] / "catalog.json"
    original = catalog_path.read_bytes()
    catalog_path.write_bytes(original + b" ")
    with pytest.raises(CatalogError, match="canonical JSON|byte checksum"):
        verify_catalog(paths["local"])
    catalog_path.write_bytes(original)
    catalog = json.loads(original)
    asset = paths["local"] / "assets/sha256" / catalog["assets"][0]["asset_id"].removeprefix("sha256:")
    asset.write_bytes(asset.read_bytes() + b"tamper")
    with pytest.raises(CatalogError, match="asset content hash mismatch"):
        verify_catalog(paths["local"])


def test_derived_model_and_groot_project_tamper_are_detected(tmp_path: Path):
    paths = _fixture(tmp_path)
    _generate(paths)
    models = paths["local"] / "models.xml"
    models.write_text("<root>tampered</root>\n")
    with pytest.raises(CatalogError, match="behavior-node model differs"):
        verify_catalog(paths["local"])

    _generate(paths)
    project_path = paths["local"] / "groot2-project.json"
    project = json.loads(project_path.read_text())
    project["catalog_hash"] = "sha256:" + "0" * 64
    project_path.write_bytes(canonical_json(project) + b"\n")
    with pytest.raises(CatalogError, match="not bound"):
        verify_catalog(paths["local"])


def test_catalog_identity_changes_for_asset_only_edit_without_interface_change(tmp_path: Path):
    paths = _fixture(tmp_path)
    first = _generate(paths)
    interface_digest = hashlib.sha256(paths["interface"].read_bytes()).hexdigest()
    _tree(paths["source"] / "behavior_trees/main.xml", attributes='target="different"')
    second = _generate(paths)
    assert second["local"] != first["local"]
    assert hashlib.sha256(paths["interface"].read_bytes()).hexdigest() == interface_digest


def test_invalid_profile_defaults_fail(tmp_path: Path):
    paths = _fixture(tmp_path)
    content = paths["registrations"].read_text().replace(
        "hil,opti_track,real,sim\thil,opti_track,real,sim",
        "hil,opti_track,real,sim\treal,sim",
    )
    paths["registrations"].write_text(content)
    with pytest.raises(CatalogError, match="exactly one default"):
        _generate(paths)


def test_opti_track_missions_may_use_only_allowlisted_and_builtin_nodes(tmp_path: Path):
    paths = _fixture(tmp_path)
    _tree(paths["source"] / "behavior_trees/main.xml", node="CableLanding")
    with pytest.raises(
        CatalogError,
        match=r"mission inspection-(experimental|production) \(behavior tree behavior_trees/main.xml "
        r"uses CableLanding\) is not available in the opti_track profile",
    ):
        _generate(paths)


def test_node_outside_the_allowlist_in_any_tree_of_the_file_fails(tmp_path: Path):
    paths = _fixture(tmp_path)
    (paths["source"] / "behavior_trees/main.xml").write_text(
        '<root BTCPP_format="4" main_tree_to_execute="Main">'
        '<BehaviorTree ID="Main"><Sequence><Action ID="TestAction" target="a"/><SubTree ID="Inner"/></Sequence>'
        '</BehaviorTree>'
        '<BehaviorTree ID="Inner"><CableLanding target="b"/></BehaviorTree>'
        "</root>\n"
    )
    with pytest.raises(CatalogError, match="uses CableLanding.*not available in the opti_track profile"):
        _generate(paths)


def test_opti_track_allowlist_binds_only_missions_registered_for_it(tmp_path: Path):
    paths = _fixture(tmp_path)
    source = paths["source"]
    _tree(source / "behavior_trees/cable.xml", node="CableLanding")
    _spec(source / "mission_specification/production.yaml", "behavior_trees/cable.xml", ["perception"])
    paths["registrations"].write_text(
        "cable-production\t"
        f"{source / 'mission_specification/production.yaml'}\tproduction\tactive\t"
        "hil,real,sim\thil,real,sim\n"
        "inspection-experimental\t"
        f"{source / 'mission_specification/experimental.yaml'}\texperimental\tactive\thil,real,sim\t\n"
        "lab-production\t"
        f"{source / 'mission_specification/test.yaml'}\tproduction\tactive\topti_track,sim\topti_track\n"
    )
    _generate(paths)
    catalog = verify_catalog(paths["local"], expected_scope="local")
    nodes = {asset["logical_name"]: asset["behavior_nodes"] for asset in catalog["assets"] if "behavior_nodes" in asset}
    assert nodes == {
        "behavior_trees/cable.xml": ["CableLanding", "Sequence"],
        "behavior_trees/main.xml": ["Sequence", "TestAction"],
    }
    assert catalog["profiles"]["opti_track"] == {
        "commissioned": True,
        "default_entry_id": "lab-production",
        "onboard": True,
    }
    qualified = verify_catalog(paths["qualified"], expected_scope="qualified")
    assert qualified["profiles"]["opti_track"]["default_entry_id"] == "lab-production"
    assert [entry["profiles"] for entry in qualified["entries"]] == [["hil", "real"], ["opti_track"]]


def test_opti_track_tree_including_other_files_fails(tmp_path: Path):
    paths = _fixture(tmp_path)
    (paths["source"] / "behavior_trees/main.xml").write_text(
        '<root BTCPP_format="4" main_tree_to_execute="Main"><include path="other.xml"/>'
        '<BehaviorTree ID="Main"><Sequence><Action ID="TestAction" target="a"/></Sequence></BehaviorTree>'
        "</root>\n"
    )
    with pytest.raises(CatalogError, match="includes other tree files.*not available in the opti_track profile"):
        _generate(paths)


@pytest.mark.parametrize(
    ("allowlists", "message"),
    [
        ({}, "defines no opti_track node allowlist"),
        ({"opti_track": ["Unregistered"]}, "allowlist names unavailable III nodes: Unregistered"),
        ({"opti_track": ["Sequence"]}, "allowlist names unavailable III nodes: Sequence"),
        ({"moon": ["TestAction"]}, "malformed node allowlist for profile 'moon'"),
    ],
)
def test_missing_or_invalid_node_allowlists_fail_closed(tmp_path: Path, allowlists, message):
    paths = _fixture(tmp_path)
    _node_contract(paths["node"], allowlists=allowlists)
    with pytest.raises(CatalogError, match=message):
        _generate(paths)


def test_a_mission_must_declare_the_capabilities_its_trees_need(tmp_path: Path):
    paths = _fixture(tmp_path)
    source = paths["source"]
    _tree(source / "behavior_trees/cable.xml", node="CableLanding")
    _spec(source / "mission_specification/production.yaml", "behavior_trees/cable.xml")
    paths["registrations"].write_text(
        "cable-production\t"
        f"{source / 'mission_specification/production.yaml'}\tproduction\tactive\t"
        "hil,real,sim\thil,real,sim\n"
        "inspection-experimental\t"
        f"{source / 'mission_specification/experimental.yaml'}\texperimental\tactive\thil,real,sim\t\n"
        "lab-production\t"
        f"{source / 'mission_specification/test.yaml'}\tproduction\tactive\topti_track,sim\topti_track\n"
    )

    with pytest.raises(CatalogError, match=r"undeclared capabilities: perception \(CableLanding\)"):
        _generate(paths)


@pytest.mark.parametrize("declared", [["camera"], ["payload", "payload"]])
def test_required_capabilities_must_be_known_and_distinct(tmp_path: Path, declared):
    paths = _fixture(tmp_path)
    _spec(paths["source"] / "mission_specification/production.yaml", capabilities=declared)

    with pytest.raises(CatalogError, match="required_capabilities must list distinct capabilities"):
        _generate(paths)


def test_declared_capabilities_reach_the_resolved_specification(tmp_path: Path):
    paths = _fixture(tmp_path)
    _spec(paths["source"] / "mission_specification/production.yaml", capabilities=["perception", "payload"])

    _generate(paths)
    catalog = verify_catalog(paths["local"], expected_scope="local")
    by_id = {entry["id"]: entry for entry in catalog["entries"]}

    assert by_id["inspection-production"]["specification"]["required_capabilities"] == ["payload", "perception"]
    assert by_id["inspection-experimental"]["specification"]["required_capabilities"] == []


def _fault_registrations(paths: dict[str, Path], line: str) -> None:
    source = paths["source"]
    # Every specification in the source must be registered.
    (source / "mission_specification/experimental.yaml").unlink()
    (source / "mission_specification/test.yaml").unlink()
    _tree(source / "behavior_trees/fault.xml", node="InjectFault")
    _spec(source / "mission_specification/fault.yaml", "behavior_trees/fault.xml")
    paths["registrations"].write_text(
        "inspection-production\t"
        f"{source / 'mission_specification/production.yaml'}\tproduction\tactive\t"
        "hil,opti_track,real,sim\thil,opti_track,real,sim\n"
        + line.format(spec=source / "mission_specification/fault.yaml")
    )


def test_a_fault_mission_may_inject_faults(tmp_path: Path):
    paths = _fixture(tmp_path)
    _fault_registrations(paths, "fault-exercise\t{spec}\texperimental\tactive\thil,real,sim\t\n")

    _generate(paths)
    by_id = {entry["id"]: entry for entry in verify_catalog(paths["local"], expected_scope="local")["entries"]}
    assert "fault-exercise" in by_id
    qualified = {entry["id"] for entry in verify_catalog(paths["qualified"], expected_scope="qualified")["entries"]}
    assert "fault-exercise" not in qualified


@pytest.mark.parametrize(
    ("line", "message"),
    [
        (
            "inspection-experimental\t{spec}\texperimental\tactive\thil,real,sim\t\n",
            r"uses InjectFault .*available only in fault-\* missions",
        ),
        ("fault-exercise\t{spec}\tproduction\tactive\thil,real,sim\t\n", "must be experimental or test"),
        ("fault-exercise\t{spec}\texperimental\tactive\thil,real,sim\tsim\n", "must not be a profile default"),
        ("fault-exercise\t{spec}\texperimental\tactive\thil,opti_track,sim\t\n", "opti_track"),
    ],
)
def test_fault_injection_is_confined_to_fault_missions(tmp_path: Path, line: str, message: str):
    paths = _fixture(tmp_path)
    _fault_registrations(paths, line)

    with pytest.raises(CatalogError, match=message):
        _generate(paths)


def test_a_fault_mission_must_inject_a_fault(tmp_path: Path):
    paths = _fixture(tmp_path)
    source = paths["source"]
    paths["registrations"].write_text(
        "inspection-production\t"
        f"{source / 'mission_specification/production.yaml'}\tproduction\tactive\t"
        "hil,opti_track,real,sim\thil,opti_track,real,sim\n"
        f"fault-nothing\t{source / 'mission_specification/experimental.yaml'}\texperimental\tactive\thil,real,sim\t\n"
    )
    (source / "mission_specification/test.yaml").unlink()

    with pytest.raises(CatalogError, match="injects no fault"):
        _generate(paths)
