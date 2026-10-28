import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))   # hardware/ (go_zero, motor_test)
sys.path.insert(0, str(HERE))          # sim_arm
