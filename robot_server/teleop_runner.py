"""lerobot-teleoperate with reversed joints honoured in degrees and each arm's follow_offsets.json
(lerobot_patch.py). Same arguments."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lerobot_patch  # noqa: E402

lerobot_patch.apply(sys.argv[1:])
lerobot_patch.sync_targets(sys.argv[1:])  # no swing to an old target when the arms are switched on
from lerobot.scripts.lerobot_teleoperate import main  # noqa: E402

if __name__ == "__main__":
    sys.argv[0] = "lerobot-teleoperate"
    sys.exit(main())
