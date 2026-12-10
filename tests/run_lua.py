from pathlib import Path
import sys

here = Path(__file__).resolve().parent
from lupa.lua53 import LuaRuntime

src = here.parent
for test in sys.argv[1:] or ["mass", "damp", "integration"]:
    lua = LuaRuntime(unpack_returned_tuples=True)
    lua.globals().SRC = src.as_posix()
    lua.execute('package.path=SRC.."/?.lua;"..package.path')
    if test == "integration":
        lua.execute((src / "simulation/lib/mocks.lua").read_text(encoding="utf8"))
    lua.execute((here / f"{test}.lua").read_text(encoding="utf8"))
    print(f"{test} passed")
