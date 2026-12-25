"""lerobot-record with reversed joints honoured in degrees, each arm's follow_offsets.json and a calibration that
cannot be right refused before a port opens (lerobot_patch.py). Same arguments and keys (→ / ← / Esc) as
lerobot-record: for the old test hub's recorders (~/so101 record_gui.py, so101_mode_panel.py; 25 Dec 2026).
The Studio page uses record_runner.py."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import lerobot_patch  # noqa: E402

lerobot_patch.apply(sys.argv[1:])
lerobot_patch.sync_targets(sys.argv[1:])  # no swing to an old target when the arms are switched on
from lerobot.scripts.lerobot_record import main  # noqa: E402

if __name__ == "__main__":
    sys.argv[0] = "lerobot-record"
    sys.exit(main())
