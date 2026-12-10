"""Summarize calibrate logs: init vs final extrinsic errors, segments proposed/selected; exit 1 on failure."""
import re, sys, os, glob
out, seqs = sys.argv[1], sys.argv[2:]
ok = True
for s in seqs:
    p = os.path.join(out, f"calibrate_{s}.log")
    if not os.path.exists(p):
        print(f"[demo] {s}: no log"); ok = False; continue
    txt = open(p, errors="replace").read()
    init = {int(m[0]): (float(m[1]), float(m[2])) for m in re.findall(r"Init error: (\d+) (\S+) (\S+)", txt)}
    fin = {int(m[0]): (float(m[1]), float(m[2])) for m in re.findall(r"Final absolute error: (\d+) (\S+) (\S+)", txt)}
    rel = re.findall(r"Final relative cam pair error: (\d+) (\d+) (\S+) (\S+) (\S+)", txt)
    props = re.findall(r"Segment (Session: \d+ Sequence: \d+) new segment\? (\d)", txt)
    saved = re.findall(r"Saving (\S+\.dat)", txt)
    print(f"[demo] {s}: segments proposed={len(props)} accepted-at-proposal={sum(int(a) for _, a in props)} "
          f"kept in final database={len(saved)} optimizing_started={'Starting to optimize' in txt}")
    if not fin:
        print(f"[demo] {s}: no final errors in log"); ok = False; continue
    for l in sorted(fin):
        ti, ri = init.get(l, (float('nan'),) * 2); tf, rf = fin[l]
        print(f"[demo] {s}: cam{l} abs error  t {ti*100:.2f} cm -> {tf*100:.2f} cm   R {ri*57.2958:.3f} deg -> {rf*57.2958:.3f} deg")
    for a, b, t, r, ang in rel:
        print(f"[demo] {s}: rel cam{a}-cam{b} error  t {float(t)*100:.2f} cm  R {float(r)*57.2958:.3f} deg  baseline dir {float(ang)*57.2958:.3f} deg")
    # pass: every camera's final error below its initial (perturbed) error
    for l in fin:
        if l in init and not (fin[l][0] < init[l][0] and fin[l][1] < init[l][1]):
            print(f"[demo] {s}: cam{l} did not improve"); ok = False
sys.exit(0 if ok else 1)
