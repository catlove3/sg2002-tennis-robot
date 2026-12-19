"""Build the left-bin release directly from the cleaned workspace sources."""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from work.finals.assemble import assemble  # noqa: E402


def prepare(folder: Path):
    assemble(folder, 1, "Left")


if __name__ == "__main__":
    prepare(Path(sys.argv[1]))
