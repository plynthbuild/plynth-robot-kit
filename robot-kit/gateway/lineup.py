"""The kit's old name: plynth.lineup is the same code, kept so commands written for gateway.lineup still work."""
from plynth.lineup import *  # noqa: F401,F403
if __name__ == "__main__":
    import sys
    from plynth.lineup import main
    sys.exit(main())
