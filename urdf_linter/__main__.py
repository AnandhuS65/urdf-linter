"""Allows running the linter with:  python -m urdf_linter <files>"""

# sys.exit passes the return value of main() to the shell as the exit code
import sys

# main() is the real program, it lives in cli.py
from urdf_linter.cli import main

# Run the program and hand its exit code (0 = ok, 1 = problems) to the shell
sys.exit(main())
