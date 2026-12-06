#!/usr/bin/env python3
"""Generate a documentation-derived STM32G4 register coverage report.

The peripheral coverage document cites registers and fields in its reference
column and marks fidelity in the final column. This tool extracts those
citations and classifies each register as implemented, partial, or missing so
gaps are visible without hand-maintaining another register list.

This is a documentation report, not a substitute for register fuzz or proof of
hardware conformance. A register appearing in an implemented row means the cited
behavior is documented as implemented; mixed evidence is reported as partial.
"""

from __future__ import annotations

import argparse
import collections
import json
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

STATUS_ORDER = {"implemented": 0, "partial": 1, "missing": 2}
MISSING_PATTERN = re.compile(
    r"\bunsupported\b|\bnot modeled\b|\bnot implemented\b|\babsent\b|"
    r"\bno [a-z0-9 /+-]{0,40}support\b|\bunverified\b",
    re.IGNORECASE,
)
PARTIAL_PATTERN = re.compile(
    r"\bsimplified\b|\bstorage[- ]only\b|\bpartial\b|\bmodel contract\b|"
    r"\bsimulation[- ]only\b|\bsimulation facility\b|\bpermissive\b|"
    r"\bdivergent\b|\bapproximate\b|\bapproximation\b|\bnot proof\b|"
    r"\bcharacteri[sz]es\b|\blimitations?\b|\bonly\b",
    re.IGNORECASE,
)
TOKEN_PATTERN = re.compile(r"`([^`]+)`")
REGISTER_PATTERN = re.compile(r"^[A-Z][A-Z0-9_]{0,15}$")


@dataclass
class Row:
    device: str
    behavior: str
    reference: str
    tests: str
    fidelity: str
    status: str
    registers: set[str] = field(default_factory=set)


@dataclass
class Register:
    name: str
    statuses: collections.Counter[str] = field(default_factory=collections.Counter)
    devices: set[str] = field(default_factory=set)
    rows: list[str] = field(default_factory=list)

    @property
    def status(self) -> str:
        if self.statuses["missing"] and not self.statuses["implemented"]:
            return "missing"
        if self.statuses["missing"] or self.statuses["partial"]:
            return "partial"
        return "implemented"


def classify(fidelity: str) -> str:
    if MISSING_PATTERN.search(fidelity):
        return "missing"
    if PARTIAL_PATTERN.search(fidelity):
        return "partial"
    return "implemented"


def register_tokens(reference: str) -> set[str]:
    registers: set[str] = set()
    for token in TOKEN_PATTERN.findall(reference):
        token = token.strip()
        if not token or " " in token or token.lower().startswith(("rm", "pg", "pm")):
            continue
        # Keep the register base from CFGR.SW/SWS, AHB2ENR.ADC12EN/ADC345EN.
        base = token.split(".", 1)[0]
        for candidate in (token, base):
            if REGISTER_PATTERN.fullmatch(candidate):
                registers.add(candidate)
    return registers


def split_row(line: str) -> list[str]:
    return [cell.strip() for cell in line.strip().strip("|").split("|")]


def parse_document(path: Path) -> list[Row]:
    rows: list[Row] = []
    device = ""
    for line in path.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if stripped.startswith("### "):
            device = stripped[4:].strip()
            continue
        if stripped.startswith("#### "):
            device = stripped[5:].strip()
            continue
        if not stripped.startswith("|"):
            continue
        cells = split_row(stripped)
        if len(cells) < 4:
            continue
        if cells[0].lower() == "behavior" or set(cells[0]) <= {"-", ":"}:
            continue
        behavior, reference, tests, fidelity = cells[0], cells[1], cells[2], cells[3]
        rows.append(Row(
            device=device,
            behavior=behavior,
            reference=reference,
            tests=tests,
            fidelity=fidelity,
            status=classify(fidelity),
            registers=register_tokens(reference),
        ))
    return rows


def aggregate(rows: list[Row]) -> dict[str, Register]:
    registers: dict[str, Register] = {}
    for row in rows:
        for name in row.registers:
            entry = registers.setdefault(name, Register(name))
            entry.statuses[row.status] += 1
            entry.devices.add(row.device)
            if len(entry.rows) < 8:
                entry.rows.append(row.behavior)
    return registers


def render_text(
    document: Path,
    rows: list[Row],
    registers: dict[str, Register],
) -> str:
    lines = [
        "STM32G4 documentation-derived register coverage",
        f"document: {document}",
        "",
        f"behavior rows: {len(rows)}"
        f" (implemented {sum(r.status == 'implemented' for r in rows)},"
        f" partial {sum(r.status == 'partial' for r in rows)},"
        f" missing {sum(r.status == 'missing' for r in rows)})",
        f"cited registers: {len(registers)}"
        f" (implemented {sum(r.status == 'implemented' for r in registers.values())},"
        f" partial {sum(r.status == 'partial' for r in registers.values())},"
        f" missing {sum(r.status == 'missing' for r in registers.values())})",
        "",
    ]
    for status in ("implemented", "partial", "missing"):
        lines.append(f"{status.upper()} REGISTERS")
        selected = sorted(
            (register for register in registers.values() if register.status == status),
            key=lambda register: (register.name, register.devices),
        )
        if not selected:
            lines.append("  (none)")
        for register in selected:
            counts = ", ".join(
                f"{name} {count}" for name, count in sorted(register.statuses.items())
            )
            devices = ", ".join(sorted(register.devices))
            lines.append(f"  {register.name:<16} {devices:<24} {counts}")
        lines.append("")
    return "\n".join(lines)


def render_json(
    document: Path,
    rows: list[Row],
    registers: dict[str, Register],
) -> str:
    return json.dumps({
        "schema_version": 1,
        "document": str(document),
        "rows": [
            {
                "device": row.device,
                "behavior": row.behavior,
                "status": row.status,
                "registers": sorted(row.registers),
                "tests": row.tests,
                "reference": row.reference,
            }
            for row in rows
        ],
        "registers": [
            {
                "name": register.name,
                "status": register.status,
                "devices": sorted(register.devices),
                "counts": dict(register.statuses),
                "behaviors": register.rows,
            }
            for register in sorted(registers.values(), key=lambda register: register.name)
        ],
    }, indent=2, sort_keys=True) + "\n"


def main() -> int:
    root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--document",
        type=Path,
        default=root / "docs/stm32g4_peripheral_coverage.md",
        help="coverage Markdown document to parse",
    )
    parser.add_argument("--json", action="store_true", help="emit JSON instead of text")
    parser.add_argument("--output", type=Path, help="write the report to a file")
    parser.add_argument(
        "--fail-on-missing",
        action="store_true",
        help="exit 1 when any cited register is missing or partial",
    )
    args = parser.parse_args()

    if not args.document.is_file():
        parser.error(f"coverage document does not exist: {args.document}")
    rows = parse_document(args.document)
    if not rows:
        parser.error(f"no coverage rows found in {args.document}")
    registers = aggregate(rows)
    text = render_json(args.document, rows, registers) if args.json else render_text(
        args.document, rows, registers
    )
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
    else:
        sys.stdout.write(text)

    if args.fail_on_missing and any(
        register.status != "implemented" for register in registers.values()
    ):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
