"""Start the helicopter bring-up GUI:   python run_gui.py
Needs:  pip install pyserial matplotlib
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from heli.app import main  # noqa: E402

if __name__ == "__main__":
    main()
