"""Reuse actual assembly/operating regressions; no thresholds relaxed."""
from pathlib import Path
P=Path(__file__).resolve().parent
for name in ['verify_balanced_assembly.py','verify_balanced_moving.py']:
 src=P/name;text=src.read_text().replace('balanced-candidate','upper-rail-candidate')
 exec(compile(text,str(src),'exec'),{'__file__':str(src),'__name__':'__main__'})
