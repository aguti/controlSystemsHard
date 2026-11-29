"""Summarize step settling and the two simulated encoder disturbances."""

import csv
import sys
from itertools import groupby


def report(label, samples, direction=1):
    """Report when all remaining samples stay within two encoder counts."""
    errors = [row["position"] - row["reference"] for row in samples]
    outliers = [i for i, error in enumerate(errors) if abs(error) > 2]
    index = outliers[-1] + 1 if outliers else 0
    settling = (
        f'{samples[index]["ms"] - samples[0]["ms"]} ms'
        if index < len(samples)
        else "outside tolerance"
    )
    peak = max(direction * error for error in errors)
    print(f"{label}: settling {settling}, peak {peak} counts, final error {errors[-1]}")


with open(sys.argv[1], newline="") as stream:
    rows = [{name: int(value) for name, value in row.items()} for row in csv.DictReader(stream)]

steps = [list(group) for _, group in groupby(rows, key=lambda row: row["reference"])]
for step in steps[1:-1]:
    report(f'Reference {step[0]["reference"]}', step)

last_step = steps[-1]
offsets = [i for i, row in enumerate(last_step) if row["encoder_offset"]]
for start, end in zip(offsets, offsets[1:] + [len(last_step)]):
    offset = last_step[start]["encoder_offset"]
    report(f"Encoder offset {offset:+}", last_step[start:end], 1 if offset > 0 else -1)
