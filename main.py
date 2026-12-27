"""PhysForge entry point.

  python main.py                       open the desktop app
  python main.py --screenshot out.png  open, draw ~120 frames, save the window picture, exit
  python main.py run case.json ...     engine only, no GUI (see physforge/cli.py)
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def main() -> int:
    import multiprocessing
    multiprocessing.freeze_support()  # batch runs use worker processes
    from physforge.cli import COMMANDS
    argv = sys.argv[1:]
    if argv and argv[0] in COMMANDS:
        from physforge.cli import main as cli_main
        return cli_main(argv)
    if argv and argv[0] in ("-h", "--help"):
        from physforge.cli import _utf8, build_parser
        _utf8()
        print(__doc__)
        build_parser().print_help()
        return 0
    from physforge.gui.app import run_gui
    return run_gui(argv)


if __name__ == "__main__":
    sys.exit(main())
