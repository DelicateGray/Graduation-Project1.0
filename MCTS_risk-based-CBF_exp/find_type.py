with open("pdf_text.txt", "r", encoding="utf-8") as f:
    text = f.read()

import re
# Find "Type" or "T" and its description
lines = text.split('\n')
for i, line in enumerate(lines):
    if "type" in line.lower() or "coefficient" in line.lower() or " T " in line:
        print(f"Line {i+1}: {line}")
