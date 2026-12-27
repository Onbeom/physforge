"""Entry point of PhysForgeCLI.exe (console engine, no GUI; built with PyInstaller)."""
import multiprocessing
import sys

if __name__ == "__main__":
    multiprocessing.freeze_support()
    from physforge.cli import main
    sys.exit(main(sys.argv[1:] or ["--help"]))
