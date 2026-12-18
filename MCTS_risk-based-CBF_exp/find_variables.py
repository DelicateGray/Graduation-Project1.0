with open("pdf_text.txt", "r", encoding="utf-8") as f:
    text = f.read()

import re
pattern = re.compile(r"(\bT\b|mass|velocity|virtual|consequence|\bM\b|\bv\b)", re.IGNORECASE)
lines = text.split('\n')
out = []
for i, line in enumerate(lines):
    if pattern.search(line):
        out.append(f"Line {i+1}: {line}\n")

with open("find_variables_out.txt", "w", encoding="utf-8") as f:
    f.writelines(out)

print("Saved output to find_variables_out.txt")
