import os
import sys

# Make the package importable from a plain checkout (no colcon build needed
# for the unit and SDK tests).
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
