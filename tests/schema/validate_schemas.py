#!/usr/bin/env python3
# Copyright 2026 vda5050-cpp contributors
# SPDX-License-Identifier: Apache-2.0
"""Validate JSON files against the official VDA 5050 3.0.1 JSON schemas.

usage: validate_schemas.py <schema_dir> <sample_dir> [--allow-missing]
<sample_dir>/<schemaName>/*.json is validated with <schema_dir>/<schemaName>.schema
(JSON Schema draft 2020-12, including the date-time format check).
"""
import copy
import importlib.metadata
import json
import pathlib
import re
import sys

from jsonschema import Draft202012Validator, FormatChecker

# jsonschema only checks "date-time" when the optional rfc3339-validator package
# is installed. Register an RFC 3339 check here so the test does not depend on it.
FORMAT_CHECKER = FormatChecker()
_RFC3339 = re.compile(
    r"^\d{4}-(0[1-9]|1[0-2])-(0[1-9]|[12]\d|3[01])[Tt]([01]\d|2[0-3]):[0-5]\d:([0-5]\d|60)"
    r"(\.\d+)?([Zz]|[+-]([01]\d|2[0-3]):[0-5]\d)$")


@FORMAT_CHECKER.checks("date-time")
def _is_date_time(value):
    return not isinstance(value, str) or bool(_RFC3339.match(value))


def self_test(schema_dir: pathlib.Path) -> int:
    """The validator must reject obviously broken documents."""
    schema = json.loads((schema_dir / "connection.schema").read_text(encoding="utf-8"))
    v = Draft202012Validator(schema, format_checker=FORMAT_CHECKER)
    good = {"headerId": 1, "timestamp": "2017-04-15T11:40:03.123Z", "version": "3.0.1",
            "manufacturer": "m", "serialNumber": "s", "connectionState": "ONLINE"}
    bad = []
    for key, value in (("timestamp", "2017-04-15 11:40"), ("connectionState", "BROKEN"),
                       ("headerId", -1)):
        doc = copy.deepcopy(good)
        doc[key] = value
        bad.append(doc)
    missing = copy.deepcopy(good)
    del missing["version"]
    bad.append(missing)
    problems = 0
    if list(v.iter_errors(good)):
        print("SELFTEST FAIL: valid document rejected")
        problems += 1
    for doc in bad:
        if not list(v.iter_errors(doc)):
            print(f"SELFTEST FAIL: invalid document accepted: {doc}")
            problems += 1
    return problems


def main() -> int:
    schema_dir = pathlib.Path(sys.argv[1])
    sample_dir = pathlib.Path(sys.argv[2])
    allow_missing = "--allow-missing" in sys.argv[3:]
    failures = self_test(schema_dir)
    checked = 0
    per_schema = {}
    for schema_file in sorted(schema_dir.glob("*.schema")):
        name = schema_file.stem
        schema = json.loads(schema_file.read_text(encoding="utf-8"))
        Draft202012Validator.check_schema(schema)
        validator = Draft202012Validator(schema, format_checker=FORMAT_CHECKER)
        files = sorted((sample_dir / name).glob("*.json"))
        if not files:
            if not allow_missing:
                print(f"FAIL {name}: no samples")
                failures += 1
            continue
        per_schema[name] = len(files)
        for f in files:
            checked += 1
            doc = json.loads(f.read_text(encoding="utf-8"))
            errors = sorted(validator.iter_errors(doc), key=lambda e: list(e.path))
            for e in errors:
                failures += 1
                print(f"FAIL {name}/{f.name}: {'/'.join(map(str, e.path))}: {e.message}")
    print(f"jsonschema {importlib.metadata.version('jsonschema')}; "
          f"checked {checked} documents: " + ", ".join(f"{k}={v}" for k, v in per_schema.items()))
    print("OK" if failures == 0 else f"{failures} failure(s)")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
