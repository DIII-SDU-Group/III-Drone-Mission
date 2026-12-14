"""Lifecycle publishers are not published to while inactive.

A LifecyclePublisher published to while its node is not active (a timer or
callback still running after the parent's on_deactivate deactivated the
publishers, as at every III shutdown) drops the message and logs "Trying to
publish message on the topic ..., but the publisher is not activated" as a
WARN into the flight record (W7 early pass 2: hough_transformer's status
timer, 24 times across the integration clones' SIM flights). Every publish
of a LifecyclePublisher member checks ``is_activated()`` first, except the
flight reference stream below, where a dropped reference must stay visible.
"""

from pathlib import Path
import re

PACKAGE = Path(__file__).resolve().parents[1]
MEMBER = re.compile(r"LifecyclePublisher<[^;]*?>::SharedPtr\s+(\w+)\s*;")

# Published only while a maneuver's reference stream is bound (under the
# stream's publication mutex); a WARN there is an ordering defect to see.
EXEMPT = {
    ("maneuver_scheduler.cpp", "reference_publisher_"),
    ("maneuver_scheduler.cpp", "reference_stream_publisher_"),
    ("maneuver_scheduler.cpp", "reference_callback_provider_publisher_"),
}


def _members(source: Path) -> set[str]:
    names = set(MEMBER.findall(source.read_text(errors="replace")))
    for header in PACKAGE.glob(f"include/**/{source.stem}.hpp"):
        names |= set(MEMBER.findall(header.read_text(errors="replace")))
    return names


def test_lifecycle_publishers_are_checked_before_publishing():
    unguarded = []
    for source in sorted(PACKAGE.glob("src/**/*.cpp")):
        members = _members(source)
        if not members:
            continue
        lines = source.read_text(errors="replace").splitlines()
        for index, line in enumerate(lines):
            for name in members:
                if f"{name}->publish(" not in line or (source.name, name) in EXEMPT:
                    continue
                window = "\n".join(lines[max(0, index - 6): index + 1])
                if f"{name}->is_activated()" not in window:
                    unguarded.append(f"{source.relative_to(PACKAGE)}:{index + 1}: {name}")
    assert not unguarded, "LifecyclePublisher published without is_activated():\n" + "\n".join(unguarded)
