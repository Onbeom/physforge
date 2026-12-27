"""Entry point of PhysForge.exe (windowed desktop app, built with PyInstaller)."""
import multiprocessing
import sys


def _run() -> int:
    from physforge.cli import COMMANDS
    argv = sys.argv[1:]
    if argv and argv[0] in COMMANDS:  # engine commands also work from the windowed exe
        from physforge.cli import main as cli_main
        return cli_main(argv)
    from physforge.gui.app import run_gui
    return run_gui(argv)


if __name__ == "__main__":
    multiprocessing.freeze_support()
    sys.exit(_run())
