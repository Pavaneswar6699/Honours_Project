"""pytest path setup: tests import project modules the same way the nodes do (navigation/ + project root)."""
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
for p in (ROOT, os.path.join(ROOT, "navigation"), os.path.join(ROOT, "experiments", "sils"),
          os.path.join(ROOT, "visualisations")):
    if p not in sys.path:
        sys.path.insert(0, p)
