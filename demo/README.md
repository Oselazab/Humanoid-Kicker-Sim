# Discussion demo

Open `index.html` in Chrome or Edge. Keep the folder together. The talk itself is in [`PRESENTATION_GUIDE.md`](PRESENTATION_GUIDE.md).

| File | Content |
|---|---|
| `index.html`, `app.css`, `app.js` | Slides, layout, 3D scene and charts |
| `notes.js` | Script shown in the presenter window |
| `team.js` | Names for the title slide, empty by default |
| `data/` | CAD meshes and recorded simulations |
| `media/` | Pictures. A `real_robot.mp4` or `real_robot.jpg` here replaces the chart on slide 17 |
| `slides.pdf` | Backup slides |
| `tools/` | Scripts that made the data, the PDF and the video |
| `lib/`, `fonts/` | three.js (MIT) and Barlow (OFL), so no internet is needed |

## Make the data again

Needed after a change to the moves, the model or the planner. On a machine without a screen, set `MUJOCO_GL=glfw` and run the commands through `xvfb-run -a`.

```bash
pip install -r vision/requirements.txt networkx pillow
python demo/tools/record.py kick  rec
python demo/tools/record.py stats rec 0 6      # repeat with 6, 12, ... 54 for the 60 matches
python demo/tools/record.py match rec 55
python demo/tools/build_assets.py rec 55
cp rec/overhead_55.jpg demo/media/overhead.jpg
```

Text on the slides takes these numbers by itself, except the sizing, power, feedback and cost slides. Those numbers come from [`docs/DESIGN_CALCULATIONS.md`](../docs/DESIGN_CALCULATIONS.md) and sit in `app.js` and `index.html`. `notes.js`, the guide and the main README hold them as text: update them by hand. `tools/capture.js` makes the PDF and the video.
