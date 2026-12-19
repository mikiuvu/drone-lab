import pathlib, sys
p = pathlib.Path(sys.argv[1])
lines = p.read_text(encoding="utf-8").splitlines()
blocks = []
cur = []
for line in lines:
    if line.startswith("|"):
        cur.append(line)
    elif cur:
        blocks.append(cur); cur = []
if cur: blocks.append(cur)
bad = 0
for i, block in enumerate(blocks):
    widths = {len([c for c in row.strip().strip("|").split("|")]) for row in block}
    if len(widths) != 1:
        bad += 1
        print(f"block {i} inconsistent widths {sorted(widths)}")
        for row in block: print("  " + row)
print(f"tables={len(blocks)} inconsistent={bad}")
sys.exit(1 if bad else 0)
