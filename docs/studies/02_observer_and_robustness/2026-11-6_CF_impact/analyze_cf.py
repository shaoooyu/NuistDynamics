"""C/F/C comparison using the previously fixed hand-push metric definitions."""
from pathlib import Path
import importlib.util

BASE=Path(__file__).resolve().parent
OUT=BASE/'analysis'
OUT.mkdir(exist_ok=True)
spec=importlib.util.spec_from_file_location('impact_engine',BASE.parent/'2026-11-6_impact_next/analyze_next_impact.py')
engine=importlib.util.module_from_spec(spec)
spec.loader.exec_module(engine)
engine.BASE=BASE
engine.OUT=OUT

if __name__=='__main__':engine.main()
