"""Parity gate against drone_server's authoritative v2.1 vector suite."""

from __future__ import annotations

import json
import os
from pathlib import Path
import unittest

from drone_client import contract


def _find_fixtures() -> Path | None:
    candidates = []
    if os.environ.get("DRONE_SERVER_V2_FIXTURES"):
        candidates.append(Path(os.environ["DRONE_SERVER_V2_FIXTURES"]))
    candidates.extend([
        Path("/home/nvidia/drone_server/docs/protocol/v2/fixtures.json"),
        Path(__file__).resolve().parents[4] / "drone_server" / "docs" / "protocol" / "v2" / "fixtures.json",
    ])
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    return None


def _encode_case(case: dict) -> bytes:
    if "message" in case:
        return json.dumps(case["message"], ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode("utf-8")
    if "raw_utf8" in case:
        return case["raw_utf8"].encode("utf-8")
    return bytes.fromhex(case["raw_hex"])


class V2ServerFixturesTest(unittest.TestCase):
    def test_all_vectors_match_expected_verdict_and_layer(self) -> None:
        fixtures_path = _find_fixtures()
        if fixtures_path is None:
            self.skipTest(
                "docs/protocol/v2/fixtures.json not found; set DRONE_SERVER_V2_FIXTURES or checkout drone_server alongside drone_ws"
            )
        doc = json.loads(fixtures_path.read_text(encoding="utf-8"))
        cases = doc["cases"]
        self.assertGreaterEqual(len(cases), 249)
        for case in cases:
            raw = _encode_case(case)
            ok, layer, reason, _ = contract.classify(raw)
            self.assertEqual(
                ok, case["valid"], f"{case['id']}: expected valid={case['valid']}, got {ok} ({layer}: {reason})"
            )
            if not case["valid"] and case.get("layer"):
                self.assertEqual(layer, case["layer"], f"{case['id']}: {reason}")


if __name__ == "__main__":
    unittest.main()
