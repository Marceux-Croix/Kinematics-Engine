# /// script
# requires-python = ">=3.11"
# dependencies = ["fonttools", "brotli"]
# ///
"""Draws the diagrams in docs/images: uv run docs/images/src/build.py [name ...]"""

import importlib
import sys

sys.dont_write_bytecode = True

PICTURES = [
    "banner", "social_card", "how_it_works", "teaches_camera", "webcam_place", "any_machine", "safety", "architecture", "roadmap",
]

for name in sys.argv[1:] or PICTURES:
    importlib.import_module(name).build()
