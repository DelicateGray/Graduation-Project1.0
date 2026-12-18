import re
import sys

with open("pdf_text.txt", "r", encoding="utf-8") as f:
    text = f.read()

out_lines = []
for match in re.finditer(r"(virtual mass|M =|consequence|Equation|Table II|Table III)", text, re.IGNORECASE):
    start = max(0, match.start() - 250)
    end = min(len(text), match.end() + 250)
    out_lines.append(f"--- MATCH at {match.start()} ---\n{text[start:end]}\n")

with open("search_results.txt", "w", encoding="utf-8") as f:
    f.writelines(out_lines)

print("Search completed successfully, output in search_results.txt")
