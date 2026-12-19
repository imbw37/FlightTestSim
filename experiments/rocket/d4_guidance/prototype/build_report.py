"""build_report.py - concatenates report_parts/*.md (sorted) into REPORT.md"""
import glob
import os

here = os.path.dirname(os.path.abspath(__file__))
parts = sorted(glob.glob(os.path.join(here, "report_parts", "*.md")))
with open(os.path.join(here, "REPORT.md"), "w") as out:
    for p in parts:
        with open(p) as f:
            out.write(f.read().rstrip() + "\n\n")
print("REPORT.md built from", len(parts), "parts")
