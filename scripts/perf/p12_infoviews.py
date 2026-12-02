#!/usr/bin/env python3
"""Pair serial P12 tape smoke runs using the same revisioned slot and tape."""

import argparse
import hashlib
import json
from pathlib import Path
import statistics
import subprocess


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def run(binary, args, observe):
    command = [
        str(binary), "p12-tape",
        "--root", str(args.root), "--slot", args.slot, "--manifest", str(args.manifest),
    ]
    if observe:
        command.append("--observe")
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if result.returncode:
        raise SystemExit(f"{binary.name} exited {result.returncode}\n{result.stderr}")
    return json.loads(result.stdout.splitlines()[-1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, required=True, help="Base binary with the tape harness")
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--base-sha", required=True)
    parser.add_argument("--candidate-sha", required=True)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--slot", default="p12-smoke")
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--pairs", type=int, default=3)
    args = parser.parse_args()
    if args.pairs < 1:
        parser.error("--pairs must be positive")

    args.base = args.base.resolve()
    args.candidate = args.candidate.resolve()
    args.root = args.root.resolve()
    args.manifest = args.manifest.resolve()
    slot = args.root / f"{args.slot}.zip"
    pins = {"slot": digest(slot), "tape": digest(args.manifest)}
    runs = []
    comparables = (
        "start_tick", "end_tick", "steps", "batches", "checked_receipts",
        "persons_per_agent", "start_agents", "end_agents", "start_residents", "end_residents",
        "hashes", "protocol", "workers",
    )
    for trial in range(args.pairs):
        modes = [
            ("base", args.base, False),
            ("candidate_off", args.candidate, False),
            ("candidate_on", args.candidate, True),
        ]
        if trial % 2:
            modes.reverse()
        pair = {name: run(binary, args, observe) for name, binary, observe in modes}
        if pair["base"]["build_revision"] != args.base_sha:
            raise SystemExit("base executable does not report the pinned revision")
        for name in ("candidate_off", "candidate_on"):
            if pair[name]["build_revision"] != args.candidate_sha:
                raise SystemExit(f"{name} executable does not report the pinned revision")
            for key in comparables:
                if pair[name][key] != pair["base"][key]:
                    raise SystemExit(f"pair {trial + 1} {name} differs in {key}")
        if pair["base"]["checked_receipts"] == 0:
            raise SystemExit("fixture produced no indexed receipt evidence")
        runs.append(pair)

    if pins != {"slot": digest(slot), "tape": digest(args.manifest)}:
        raise SystemExit("slot or tape changed while running paired trials")
    medians = {
        mode: statistics.median(row[mode]["elapsed_ms"] / row["base"]["elapsed_ms"] for row in runs)
        for mode in ("candidate_off", "candidate_on")
    }
    print(json.dumps({
        "kind": "serial-tape-smoke",
        "base_sha": args.base_sha,
        "candidate_sha": args.candidate_sha,
        "sha256": pins,
        "median_elapsed_ratios": medians,
        "runs": runs,
    }, indent=2))


if __name__ == "__main__":
    main()
