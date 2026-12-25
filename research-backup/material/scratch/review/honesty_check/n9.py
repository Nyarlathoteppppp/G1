"""The timed-out search (first search, seed 9) again, with more time than the published 240 s."""
from pathlib import Path
from realtime.benchmarks import find_object
if __name__ == "__main__":
    d = Path(__file__).parent / "n9"
    find_object.main(["--first", "9", "--runs", "1", "--jobs", "1", "--task", "new", "--max-time", "300", "--tmp", str(d), "--log", str(d / "n9.jsonl")])
