import fitz  # PyMuPDF

doc = fitz.open("Enhanced Driving Risk Field Based on Multimodal Trajectory.pdf")
print("Total pages:", len(doc))

with open("pdf_text.txt", "w", encoding="utf-8") as f:
    for i, page in enumerate(doc):
        f.write(f"--- PAGE {i+1} ---\n")
        f.write(page.get_text())
        f.write("\n\n")

print("Text extraction completed!")
