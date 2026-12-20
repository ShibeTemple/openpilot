import ast
from pathlib import Path

ONROAD = Path(__file__).resolve().parents[1] / "onroad.py"


def test_large_layout_never_reassigns_the_screen_height():
  # The horizon feather once reused `height`, so the steering column, developer sidebar and pedal bar that are drawn
  # after it got 46% of the screen: boxes bunched up with an empty gap below them.
  tree = ast.parse(ONROAD.read_text())
  large = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "_large")
  stores = [n for n in ast.walk(large) if isinstance(n, ast.Name) and n.id == "height" and isinstance(n.ctx, ast.Store)]
  assert len(stores) == 1, [n.lineno for n in stores]
