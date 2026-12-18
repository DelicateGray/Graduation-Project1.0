import os

for root, dirs, files in os.walk("."):
    for f in files:
        if f.endswith((".m", ".txt", ".json", ".slx")):
            path = os.path.join(root, f)
            try:
                with open(path, "r", encoding="utf-8") as fh:
                    content = fh.read()
                    if "cbf_mpc_setup" in content:
                        print(f"Found in: {path}")
            except Exception:
                pass
