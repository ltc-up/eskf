#!/usr/bin/env python3
"""Extract the four archived NDT covariance diagonal entries by original Header."""
import csv
import gzip
import sys

if len(sys.argv) != 3:
    raise SystemExit('usage: extract_ndt_cov.py ndt.csv.gz output.csv')
with gzip.open(sys.argv[1], 'rt', newline='') as source, open(sys.argv[2], 'w', newline='') as target:
    reader = csv.DictReader(source)
    writer = csv.writer(target)
    writer.writerow(('stamp_ns', 'x', 'y', 'z', 'yaw'))
    for row in reader:
        writer.writerow((row['v0'], row['v6'], row['v7'], row['v8'], row['v9']))
