import os
import re

dir_to_search = "g:\\risk\\automated-driving-system-master\\AD_system"
pattern = re.compile(r"\b(612|306|np_stage|parameter_dimension)\b")

for root, dirs, files in os.walk(dir_to_search):
    for f in files:
        if f.endswith((".m", ".txt", ".json")):
            path = os.path.join(root, f)
            try:
                with open(path, "r", encoding="utf-8") as fh:
                    for i, line in enumerate(fh):
                        if pattern.search(line):
                            print(f"{path}:{i+1}: {line.strip()}")
            except Exception as e:
                pass
