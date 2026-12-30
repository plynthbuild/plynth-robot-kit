"""The kit's old name: plynth.inmap is the same code, kept so commands written for gateway.inmap still work."""
from plynth.inmap import *  # noqa: F401,F403
if __name__ == "__main__":
    import sys
    from plynth.inmap import main
    sys.exit(main())
