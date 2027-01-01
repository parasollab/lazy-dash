# Viewers

`python3 interface/viewer/serve.py` opens them at http://127.0.0.1:8765/interface/viewer/. The pages load
three.js from a CDN and draw with WebGL, so the browser needs network access and graphics acceleration.

- **Scene viewer** (`scene.html`): shows a scene and its JSON, and checks it for schema errors,
  collisions, and blocks that no arm can pick, place or hand over. These are quick tests;
  `build/check_scene <scene>` tests the grasps.
- **Scene builder** (`scene.html?new=1`, or the Build tab on any scene): adds arms, blocks, walls,
  boxes and pillars, which the mouse then drags into place. Examples has scenes to start from. Save asks
  where to put the file and shows the command that solves it.
- **Result viewer** (`result.html`): plays back what `lazydash_solve --out` or one of the baselines
  writes, with the arms' timeline. Keys: space, arrows, `,` and `.`.
- **Results browser** (`results.html`): planning time, representation size, success and makespan against
  the paper's runs, or of all methods, as means with 95% confidence intervals. It lists the `results.json`
  files that [`experiments/run_eval.sh`](../../experiments/README.md) writes;
  `experiments/aggregate_results.py` makes one of any other trials.

Each page takes `?file=<path in the repository>`, for example
`scene.html?file=scenes/paper/sorting-4robots-4objects.json`.

`render_video.py` turns a result into an mp4. `experiments/make_videos.sh` does so for ten of the paper's
scenes, and `experiments/make_report.py` puts them on a page next to the paper's results.
