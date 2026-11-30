"""Check full-footprint clearance of firmware-generated virtual traces."""
import csv
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'pc-sim'))
from course_geometry import cone_clearances
for mode in (3,7):
    path=Path(__file__).resolve().parents[1]/'build'/f'slalom_mode_{mode}.csv'
    minimum=100.
    with path.open() as f:
        for row in csv.DictReader(f):
            minimum=min(minimum,*cone_clearances(float(row['x']),float(row['y']),float(row['heading'])))
    assert minimum>=.15, (mode,minimum)
    print(f'Firmware virtual path mode {mode}: minimum footprint gap {minimum:.6f} m')
