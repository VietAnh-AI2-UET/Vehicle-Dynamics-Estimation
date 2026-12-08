"""Tuning configs: dataclass defaults, optional JSON override, and the tuning-table text.

Every tunable field is declared with ``tunable(default, doc)``, so its meaning
and its effect live next to its default value.
"""

import dataclasses
import json
from pathlib import Path
from typing import Any, TypeVar

T = TypeVar("T")


def tunable(default: Any, doc: str, unit: str = "-") -> Any:
    """Declares one tunable field.

    Args:
        default: Default value (a list is copied per instance).
        doc: What it does and what happens when it goes up or down.
        unit: SI unit, ``"-"`` when unitless.

    Returns:
        A dataclass field carrying ``doc`` and ``unit`` as metadata.
    """
    meta = {"doc": doc, "unit": unit}
    if isinstance(default, list):
        return dataclasses.field(default_factory=lambda: list(default), metadata=meta)
    return dataclasses.field(default=default, metadata=meta)


def load(cls: type[T], path: Path | None) -> T:
    """Builds a config: defaults, then any values found in a JSON file.

    Args:
        cls: Config dataclass.
        path: JSON file ``{"field": value}``, or None for pure defaults.

    Returns:
        The config.

    Raises:
        ValueError: If the file names a field that does not exist.
    """
    if path is None:
        return cls()
    values = json.loads(Path(path).read_text())
    known = {f.name for f in dataclasses.fields(cls)}
    unknown = sorted(set(values) - known)
    if unknown:
        raise ValueError(f"{path}: unknown tuning field(s) {', '.join(unknown)}")
    return cls(**values)


def tuning_rows(cls: type) -> list[tuple[str, Any, str, str]]:
    """Lists every tunable field of a config.

    Args:
        cls: Config dataclass.

    Returns:
        ``(name, default, unit, doc)`` per field, in declaration order.
    """
    default = cls()
    return [
        (f.name, getattr(default, f.name), f.metadata.get("unit", "-"), f.metadata.get("doc", ""))
        for f in dataclasses.fields(cls)
    ]


def tuning_markdown(cls: type, title: str) -> str:
    """Formats the tuning table of a config as Markdown (used for TUNING.md).

    Args:
        cls: Config dataclass.
        title: Section heading.

    Returns:
        A Markdown section with one row per field.
    """
    lines = [f"## {title}", "", "| Name | Default | Unit | Meaning and effect |", "| --- | --- | --- | --- |"]
    for name, value, unit, doc in tuning_rows(cls):
        lines.append(f"| `{name}` | `{value}` | {unit} | {doc.replace('|', chr(92) + '|')} |")
    return "\n".join(lines) + "\n"
