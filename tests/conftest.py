"""pytest configuration: makes "import helpers" work inside the tests."""

# os and sys are used to add the tests folder to the import path
import os
import sys

# Add the folder of this file so the tests can import helpers.py
sys.path.insert(0, os.path.dirname(__file__))
