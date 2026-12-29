"""Start Jeevan Scan:  python run.py   (add --help for real-hardware options)"""
import asyncio, sys

if sys.version_info < (3, 9):
    raise SystemExit("Python 3.9 or newer is needed: https://www.python.org/downloads/")

from jeevan.server import main

if sys.platform == "win32":
    # One click in a Windows console "selects" text and freezes the program, which the page shows as LINK LOST.
    import ctypes
    k32, mode = ctypes.windll.kernel32, ctypes.c_uint()
    console = k32.GetStdHandle(-10)
    if k32.GetConsoleMode(console, ctypes.byref(mode)):
        k32.SetConsoleMode(console, (mode.value | 0x80) & ~0x40)      # quick-edit off

try:
    asyncio.run(main())
except KeyboardInterrupt:
    pass
