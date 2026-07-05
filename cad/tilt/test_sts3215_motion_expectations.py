#!/usr/bin/env python3
"""Expectation checks for the STS3215 lead-screw motion group."""

from __future__ import annotations

import argparse
import json
import re
import subprocess
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
MODEL = ROOT / "cad" / "tilt" / "sts3215_eq_tilt_drive.scad"
DEFAULT_OUT = ROOT / "renders" / "expect" / "sts3215_eq_tilt_motion"
TRAVEL_SAMPLES = [0, 8.5, 16, 25.5, 34]
EPSILON_MM = 0.001


CHECKS = [
    {
        "name": "base_vs_lead_screw",
        "expectation": "expected_empty",
        "note": "Fixed base must not occupy the moving lead-screw path.",
        "body": "intersection() { base_part(); lead_screw_ghost(TRAVEL, 1); }",
    },
    {
        "name": "lead_screw_vs_sled",
        "expectation": "expected_empty",
        "note": "Lead screw must clear the moving motor sled and cradle.",
        "body": "intersection() { lead_screw_ghost(TRAVEL, 1); sled_part(TRAVEL); }",
    },
    {
        "name": "lead_screw_vs_coupler",
        "expectation": "expected_empty",
        "note": "Lead screw must pass through the coupler bore with clearance.",
        "body": "intersection() { lead_screw_ghost(TRAVEL, 1); coupler_part(TRAVEL); }",
    },
    {
        "name": "moving_mount_vs_fixed_receiver",
        "expectation": "expected_empty",
        "note": "Moving mount, strap, and coupler must clear the fixed threaded receiver.",
        "body": (
            "intersection() { fixed_thread_receiver_ghost(); "
            "union() { sled_part(TRAVEL); strap_part(TRAVEL); coupler_part(TRAVEL); } }"
        ),
    },
    {
        "name": "lead_screw_vs_fixed_receiver",
        "expectation": "expected_nonempty",
        "note": "Lead screw is expected to pass through the fixed receiver envelope.",
        "body": "intersection() { lead_screw_ghost(TRAVEL, 1); fixed_thread_receiver_ghost(); }",
    },
]

NEGATIVE_CHECKS = [
    {
        "name": "negative_fixed_obstruction_vs_lead_screw",
        "expectation": "expected_empty",
        "expected_failure": "FAIL_COLLISION",
        "note": "A fake fixed obstruction placed in the screw path must be detected.",
        "body": (
            "intersection() { "
            "translate([screw_center_x(TRAVEL), 0, 36]) cube([4, 20, 20], center = true); "
            "lead_screw_ghost(TRAVEL, 1); "
            "}"
        ),
    },
    {
        "name": "negative_missing_receiver_contact",
        "expectation": "expected_nonempty",
        "expected_failure": "FAIL_MISSING_CONTACT",
        "note": "Moving the receiver away from the screw must fail the expected-contact check.",
        "body": (
            "intersection() { "
            "lead_screw_ghost(TRAVEL, 1); "
            "translate([500, 0, 0]) fixed_thread_receiver_ghost(); "
            "}"
        ),
    },
]

COUPLING_EXPRESSIONS = {
    "servo_x": "servo_x(t)",
    "sled_x": "sled_x(t)",
    "coupler_center_x": "coupler_center_x(t)",
    "screw_center_x": "screw_center_x(t)",
    "screw_start_x": "screw_start_x(t)",
    "servo_front_x": "servo_front_x(t)",
}

NEGATIVE_COUPLING_PROBES = [
    {
        "name": "negative_fixed_sled",
        "note": "A sled/motor mount stuck at travel 0 must fail coupled-motion expectations.",
        "expressions": {
            **COUPLING_EXPRESSIONS,
            "sled_x": "sled_x(0)",
        },
        "expected_failure": "FAIL_COUPLING",
    },
    {
        "name": "negative_fixed_lead_screw",
        "note": "A lead screw stuck at travel 0 while the servo moves must fail coupled-motion expectations.",
        "expressions": {
            **COUPLING_EXPRESSIONS,
            "screw_center_x": "screw_center_x(0)",
            "screw_start_x": "screw_start_x(0)",
        },
        "expected_failure": "FAIL_COUPLING",
    },
]


def run(cmd: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, cwd=ROOT, text=True, capture_output=True, check=False)


def parse_facets(text: str) -> int:
    match = re.search(r"Facets:\s+(\d+)", text)
    return int(match.group(1)) if match else 0


def write_wrapper(path: Path, body: str) -> None:
    path.write_text(f"use <{MODEL}>\n{body}\n", encoding="utf-8")


def classify_export(
    backend: str,
    wrapper: Path,
    stl: Path,
    expectation: str,
) -> dict[str, object]:
    if stl.exists():
        stl.unlink()

    proc = run([backend, "--export-format", "asciistl", "-o", str(stl), str(wrapper)])
    combined = "\n".join(part for part in [proc.stdout, proc.stderr] if part)
    stl_nonempty = stl.exists() and stl.stat().st_size > 0
    facets = parse_facets(combined)
    empty = not stl_nonempty and "Current top level object is empty" in combined

    if expectation == "expected_empty":
        status = "PASS" if empty else "FAIL_COLLISION"
    elif expectation == "expected_nonempty":
        status = "PASS_CONTACT" if stl_nonempty else "FAIL_MISSING_CONTACT"
    else:
        raise ValueError(f"unknown expectation: {expectation}")

    return {
        "status": status,
        "facets": facets,
        "stl": str(stl.relative_to(ROOT)) if stl_nonempty else None,
        "wrapper": str(wrapper.relative_to(ROOT)),
        "openscad_exit": proc.returncode,
        "openscad_tail": "\n".join(combined.strip().splitlines()[-8:]),
    }


COUPLING_RE = re.compile(
    r"COUPLING travel=(?P<travel>-?\d+(?:\.\d+)?) "
    r"servo_x=(?P<servo_x>-?\d+(?:\.\d+)?) "
    r"sled_x=(?P<sled_x>-?\d+(?:\.\d+)?) "
    r"coupler_center_x=(?P<coupler_center_x>-?\d+(?:\.\d+)?) "
    r"screw_center_x=(?P<screw_center_x>-?\d+(?:\.\d+)?) "
    r"screw_start_x=(?P<screw_start_x>-?\d+(?:\.\d+)?) "
    r"servo_front_x=(?P<servo_front_x>-?\d+(?:\.\d+)?)"
)


def run_coupling_probe(
    backend: str,
    out_dir: Path,
    name: str = "coupled_motion_probe",
    expressions: dict[str, str] | None = None,
) -> dict[str, object]:
    expressions = expressions or COUPLING_EXPRESSIONS
    samples = ",".join(f"{sample:g}" for sample in TRAVEL_SAMPLES)
    wrapper = out_dir / f"{name}.scad"
    wrapper.write_text(
        "\n".join(
            [
                f"use <{MODEL}>",
                f"for (t = [{samples}])",
                "  echo(str(",
                '    "COUPLING travel=", t,',
                f'    " servo_x=", {expressions["servo_x"]},',
                f'    " sled_x=", {expressions["sled_x"]},',
                f'    " coupler_center_x=", {expressions["coupler_center_x"]},',
                f'    " screw_center_x=", {expressions["screw_center_x"]},',
                f'    " screw_start_x=", {expressions["screw_start_x"]},',
                f'    " servo_front_x=", {expressions["servo_front_x"]}',
                "  ));",
                "",
            ]
        ),
        encoding="utf-8",
    )

    probe_stl = out_dir / f"{name}.stl"
    if probe_stl.exists():
        probe_stl.unlink()
    proc = run([backend, "--export-format", "asciistl", "-o", str(probe_stl), str(wrapper)])
    combined = "\n".join(part for part in [proc.stdout, proc.stderr] if part)

    rows: list[dict[str, float]] = []
    for match in COUPLING_RE.finditer(combined):
        rows.append({key: float(value) for key, value in match.groupdict().items()})

    if len(rows) != len(TRAVEL_SAMPLES):
        return {
            "status": "FAIL_PARSE",
            "samples": rows,
            "wrapper": str(wrapper.relative_to(ROOT)),
            "openscad_exit": proc.returncode,
            "openscad_tail": "\n".join(combined.strip().splitlines()[-12:]),
        }

    first = rows[0]
    invariant_names = [
        "sled_minus_servo",
        "coupler_minus_servo",
        "screw_minus_servo",
        "screw_start_minus_servo_front",
    ]
    baseline = {
        "sled_minus_servo": first["sled_x"] - first["servo_x"],
        "coupler_minus_servo": first["coupler_center_x"] - first["servo_x"],
        "screw_minus_servo": first["screw_center_x"] - first["servo_x"],
        "screw_start_minus_servo_front": first["screw_start_x"] - first["servo_front_x"],
    }

    failures: list[str] = []
    for row in rows:
        values = {
            "sled_minus_servo": row["sled_x"] - row["servo_x"],
            "coupler_minus_servo": row["coupler_center_x"] - row["servo_x"],
            "screw_minus_servo": row["screw_center_x"] - row["servo_x"],
            "screw_start_minus_servo_front": row["screw_start_x"] - row["servo_front_x"],
        }
        for name in invariant_names:
            if abs(values[name] - baseline[name]) > EPSILON_MM:
                failures.append(
                    f"{name} changed at travel {row['travel']}: "
                    f"{values[name]:.6f} vs baseline {baseline[name]:.6f}"
                )

        expected_delta = row["travel"] - first["travel"]
        for body in ["servo_x", "sled_x", "coupler_center_x", "screw_center_x"]:
            actual_delta = row[body] - first[body]
            if abs(actual_delta - expected_delta) > EPSILON_MM:
                failures.append(
                    f"{body} moved {actual_delta:.6f} mm at travel {row['travel']}, "
                    f"expected {expected_delta:.6f} mm"
                )

    return {
        "status": "PASS" if not failures else "FAIL_COUPLING",
        "samples": rows,
        "invariants": baseline,
        "failures": failures,
        "wrapper": str(wrapper.relative_to(ROOT)),
        "openscad_exit": proc.returncode,
        "openscad_tail": "\n".join(combined.strip().splitlines()[-12:]),
    }


def classify_negative_control(
    result: dict[str, object],
    expected_failure: str,
) -> dict[str, object]:
    caught = result["status"] == expected_failure
    return {
        **result,
        "expected_failure": expected_failure,
        "negative_status": "PASS_CAUGHT" if caught else "FAIL_NOT_CAUGHT",
    }


def write_report(out_dir: Path, result: dict[str, object]) -> None:
    md = out_dir / "report.md"
    lines = [
        "# STS3215 Lead-Screw Motion Expectations",
        "",
        f"- Source: `{result['source']}`",
        f"- OpenSCAD: `{result['openscad']}`",
        f"- Travel samples: `{result['travel_samples']}` mm",
        f"- Overall status: `{result['status']}`",
        "",
        "## Coupled Motion",
        "",
        f"- Status: `{result['coupled_motion']['status']}`",
        f"- Wrapper: `{result['coupled_motion']['wrapper']}`",
        "",
        "| Travel | Servo X | Sled X | Coupler X | Screw X |",
        "| ---: | ---: | ---: | ---: | ---: |",
    ]

    for sample in result["coupled_motion"].get("samples", []):
        lines.append(
            f"| {sample['travel']:.3f} | {sample['servo_x']:.3f} | "
            f"{sample['sled_x']:.3f} | {sample['coupler_center_x']:.3f} | "
            f"{sample['screw_center_x']:.3f} |"
        )

    failures = result["coupled_motion"].get("failures", [])
    if failures:
        lines.extend(["", "Coupling failures:"])
        lines.extend(f"- {failure}" for failure in failures)

    lines.extend(
        [
            "",
            "## Collision/Contact Sentinels",
            "",
            "| Check | Travel | Expectation | Status | Facets | Note |",
            "| --- | ---: | --- | --- | ---: | --- |",
        ]
    )

    for check in result["checks"]:
        lines.append(
            f"| `{check['name']}` | {check['travel_mm']:g} | "
            f"{check['expectation']} | `{check['status']}` | "
            f"{check['facets']} | {check['note']} |"
        )

    lines.extend(
        [
            "",
            "## Interpretation",
            "",
            "- `PASS` on expected-empty checks means OpenSCAD reported an empty intersection.",
            "- `PASS_CONTACT` is only expected for the lead screw passing through the fixed receiver envelope.",
            "- This is a deterministic geometry expectation test, not a force or material-failure simulation.",
            "",
        ]
    )

    lines.extend(
        [
            "",
            "## Negative Controls",
            "",
            "These checks intentionally model bad behavior and pass only when the harness catches it.",
            "",
            "| Control | Travel | Expected failure | Actual status | Harness status | Note |",
            "| --- | ---: | --- | --- | --- | --- |",
        ]
    )

    for control in result.get("negative_controls", []):
        lines.append(
            f"| `{control['name']}` | {control['travel_mm']:g} | "
            f"{control['expected_failure']} | "
            f"`{control['status']}` | `{control['negative_status']}` | "
            f"{control['note']} |"
        )

    for control in result.get("negative_coupling_controls", []):
        lines.append(
            f"| `{control['name']}` | all | {control['expected_failure']} | "
            f"`{control['status']}` | `{control['negative_status']}` | "
            f"{control['note']} |"
        )

    md.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--openscad", required=True, help="Path to OpenSCAD backend")
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT), help="Output directory")
    args = parser.parse_args()

    out_dir = Path(args.out_dir).resolve()
    interactions_dir = out_dir / "interactions"
    interactions_dir.mkdir(parents=True, exist_ok=True)

    checks: list[dict[str, object]] = []
    for sample in TRAVEL_SAMPLES:
        sample_token = f"t{sample:g}".replace(".", "p")
        for check in CHECKS:
            name = f"{check['name']}_{sample_token}"
            wrapper = interactions_dir / f"{name}.scad"
            stl = interactions_dir / f"{name}.stl"
            write_wrapper(wrapper, check["body"].replace("TRAVEL", f"{sample:g}"))
            classified = classify_export(args.openscad, wrapper, stl, check["expectation"])
            checks.append(
                {
                    "name": check["name"],
                    "travel_mm": sample,
                    "expectation": check["expectation"],
                    "note": check["note"],
                    **classified,
                }
            )

    negative_controls: list[dict[str, object]] = []
    negative_dir = out_dir / "negative_controls"
    negative_dir.mkdir(parents=True, exist_ok=True)
    for sample in [0, 16, 34]:
        sample_token = f"t{sample:g}".replace(".", "p")
        for control in NEGATIVE_CHECKS:
            name = f"{control['name']}_{sample_token}"
            wrapper = negative_dir / f"{name}.scad"
            stl = negative_dir / f"{name}.stl"
            write_wrapper(wrapper, control["body"].replace("TRAVEL", f"{sample:g}"))
            classified = classify_export(args.openscad, wrapper, stl, control["expectation"])
            negative_controls.append(
                classify_negative_control(
                    {
                        "name": control["name"],
                        "travel_mm": sample,
                        "expectation": control["expectation"],
                        "note": control["note"],
                        **classified,
                    },
                    control["expected_failure"],
                )
            )

    coupled_motion = run_coupling_probe(args.openscad, out_dir)
    negative_coupling_controls = []
    for control in NEGATIVE_COUPLING_PROBES:
        probe = run_coupling_probe(
            args.openscad,
            negative_dir,
            name=control["name"],
            expressions=control["expressions"],
        )
        negative_coupling_controls.append(
            classify_negative_control(
                {
                    "name": control["name"],
                    "note": control["note"],
                    **probe,
                },
                control["expected_failure"],
            )
        )

    failures = [
        check
        for check in checks
        if check["status"] not in {"PASS", "PASS_CONTACT"}
    ]
    if coupled_motion["status"] != "PASS":
        failures.append({"name": "coupled_motion", "status": coupled_motion["status"]})
    for control in negative_controls + negative_coupling_controls:
        if control["negative_status"] != "PASS_CAUGHT":
            failures.append(
                {
                    "name": control["name"],
                    "status": control["negative_status"],
                    "expected_failure": control["expected_failure"],
                    "actual_status": control["status"],
                }
            )

    result: dict[str, object] = {
        "source": str(MODEL.relative_to(ROOT)),
        "openscad": args.openscad,
        "travel_samples": TRAVEL_SAMPLES,
        "status": "PASS" if not failures else "FAIL",
        "coupled_motion": coupled_motion,
        "checks": checks,
        "negative_controls": negative_controls,
        "negative_coupling_controls": negative_coupling_controls,
        "failures": failures,
    }

    (out_dir / "report.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    write_report(out_dir, result)
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
