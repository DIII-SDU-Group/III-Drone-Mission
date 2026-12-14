"""The arming authority is a boot-level entity: it must not use III managed
parameters (the Configurator; docs/runtime-launch-and-node-graph.md). Only the
managed nodes of the system specification may."""

from pathlib import Path
import re

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
SOURCES = (
    PACKAGE_ROOT / "src" / "arming",
    PACKAGE_ROOT / "include" / "iii_drone_mission" / "arming",
)
CONFIGURATOR = re.compile(
    r"iii_drone_configuration|configuration::Configurator|\bConfigurator\s*<|configurator\.hpp"
)


def test_the_arming_authority_uses_no_configurator():
    files = [path for root in SOURCES for path in root.rglob("*") if path.suffix in (".cpp", ".hpp")]
    assert files, "the arming authority's sources moved: update this test"
    offenders = [str(path.relative_to(PACKAGE_ROOT)) for path in files if CONFIGURATOR.search(path.read_text())]
    assert offenders == []


def test_the_arming_authority_links_no_configuration_library():
    cmake = (PACKAGE_ROOT / "CMakeLists.txt").read_text()
    match = re.search(r"set\(III_ARMING_AUTHORITY_DEPENDENCIES ([^)]*)\)", cmake)
    assert match, "III_ARMING_AUTHORITY_DEPENDENCIES not found"
    assert "iii_drone_configuration" not in match.group(1).split()
    assert "iii_drone_mission_lib" not in cmake.split("add_executable(arming_authority", 1)[1].split("install(", 1)[0]
