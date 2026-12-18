with open("pdf_text.txt", "r", encoding="utf-8") as f:
    text = f.read()

import re
# Find "threshold" or "normalize" or "norm" or "cbf"
lines = text.split('\n')
for i, line in enumerate(lines):
    if any(k in line.lower() for k in ["threshold", "normalize", "norm", "cbf", "barrier"]):
        print(f"Line {i+1}: {line}")
