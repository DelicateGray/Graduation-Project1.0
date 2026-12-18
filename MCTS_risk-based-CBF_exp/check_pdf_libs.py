import os

try:
    import pypdf
    print("pypdf available")
except ImportError:
    pypdf = None

try:
    import pdfplumber
    print("pdfplumber available")
except ImportError:
    pdfplumber = None

try:
    import fitz # PyMuPDF
    print("fitz available")
except ImportError:
    fitz = None

try:
    from pdfminer.high_level import extract_text
    print("pdfminer available")
except ImportError:
    extract_text = None

print("Done checking libraries")
