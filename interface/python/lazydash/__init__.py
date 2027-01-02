"""Lazy-DaSH: hypergraph-based multi-robot task and motion planning on CoMotion.

  scene = lazydash.Scene.load("scene.json")   # or a scene built with lazydash.scene
  result = lazydash.solve(scene)

The scene tools (lazydash.scene, lazydash.scenarios) are pure Python; the planner is
the compiled module lazydash._core.
"""
import json
import sys
from pathlib import Path

__version__ = "1.0.0"

try:
    from ._core import Params, Result, Scene  # noqa: F401
except ImportError as error:  # e.g. not built, or built for another Python: the scene tools still work
    _built = ", ".join(sorted(p.name for p in Path(__file__).parent.glob("_core.*"))) or "none"
    _why = (f"the planner does not load in Python {sys.version_info[0]}.{sys.version_info[1]}: {error} "
            f"(compiled modules here: {_built})")

    def __getattr__(name):
        if name in ("Params", "Result", "Scene", "solve", "result_json"):
            raise ImportError(_why)
        raise AttributeError(f"module 'lazydash' has no attribute '{name}'")
else:
    from . import _core

    def _loaded(scene):
        # Scenes built with lazydash.scene go through their file format.
        return scene if isinstance(scene, Scene) else Scene.parse(json.dumps(scene.to_json()))

    def solve(scene, params=None):
        """Plan for a lazydash.Scene, or for a scene built with lazydash.scene."""
        return _core.solve(_loaded(scene), params or Params())

    def result_json(scene, result, stride=1):
        """A run as JSON text for the viewers; `stride` keeps every stride-th timestep."""
        return _core.result_json(_loaded(scene), result, stride)


def stats(result) -> dict:
    """The run's statistics, with the clocks of LazyDashStats (src/lazydash/LazyDash.h) in seconds."""
    return json.loads(result.stats_json)
