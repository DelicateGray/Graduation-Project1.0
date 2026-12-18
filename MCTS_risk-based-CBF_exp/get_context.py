with open("pdf_text.txt", "r", encoding="utf-8") as f:
    text = f.read()

# Let's find context around equation (5) and (6)
start_idx = text.find("M = m")
if start_idx != -1:
    print("Found 'M = m' at index", start_idx)
    print(text[start_idx:start_idx+1500])
else:
    print("Could not find 'M = m'")
