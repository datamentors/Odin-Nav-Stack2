import json
import pathlib
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))          # run without colcon too: python3 -m pytest test/
FIX = pathlib.Path(__file__).resolve().parent / "fixtures"


def jsonl(name):
    return [json.loads(line) for line in (FIX / name).read_text().splitlines() if line.strip()]


@pytest.fixture
def fixtures():
    return {"jsonl": jsonl, "dir": FIX}
