# Viewers

`python3 viewer/serve.py` opens them at http://127.0.0.1:8765/viewer/. The pages load three.js
from a CDN, so the browser needs network access.

- **Scene viewer** (`scene.html`): shows a scene, edits its JSON and checks it for schema errors,
  overlaps and blocks out of reach. These are quick tests; `build/check_scene <scene>` tests the grasps.
- **Result viewer** (`result.html`): plays back a file written by `lazydash_solve --out`, with the
  arms' timeline. Keys: space, arrows, `,` and `.`.
- **Results browser** (`results.html`): planning time, representation size, success and makespan against
  the paper's runs. It reads what `runner/run_eval.sh` writes, or
  `runner/aggregate_results.py` for any other trials.

Each page takes `?file=<path in the repository>`, for example
`scene.html?file=resources/scenes/paper/sorting-4robots-4objects.json`.

`render_video.py` turns a result into an mp4.
