"""Keep the onboard V1 parser aligned with the authoritative server fixtures."""

from __future__ import annotations

import json
from pathlib import Path
import unittest

from drone_client.v1_contract import parse_message, validate_message


FIXTURES = (
    Path(__file__).resolve().parents[3].parent / "drone_server" /
    "docs" / "protocol" / "fixtures.json"
)


class AuthoritativeFixtureTests(unittest.TestCase):
    def test_every_authoritative_fixture_has_the_expected_wire_verdict(self) -> None:
        cases = json.loads(FIXTURES.read_text(encoding="utf-8"))["cases"]
        failures: list[str] = []
        for case in cases:
            if "message" in case:
                message = case["message"]
            elif "raw_utf8" in case:
                message, _ = parse_message(case["raw_utf8"].encode("utf-8"))
            else:
                message, _ = parse_message(bytes.fromhex(case["raw_hex"]))
            actual = message is not None and validate_message(message)[0]
            if actual != case["valid"]:
                failures.append(case["id"])
        self.assertEqual(failures, [], f"fixture verdict mismatch: {failures}")


if __name__ == "__main__":
    unittest.main()
