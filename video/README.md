# Launch video

**The final video is 15 seconds long, for the portfolio.** It needs no credit. Two longer versions exist too.

| Version | Made by | Music |
|---|---|---|
| **15 s, final**, one continuous zoom, no small captions | `make_zoom.py`, from the 60 s pictures | "All The Fight Left", CC0, no credit needed |
| 30 s, a shorter cut | `make_short.py`, from the 60 s pictures and words | "Voltaic", **credit needed if published** |
| 60 s, the full script | `scene.py`, see Render | "Voltaic", **credit needed if published** |

How to run `make_zoom.py` and `make_short.py` is at the top of each file. Licenses are in [MUSIC.md](MUSIC.md).

`SCRIPT.md` is the shot plan. `scene.py` builds every shot in Blender 5.3 from the CAD model, the circuit board and the simulated motions. Nothing here is hand animated except the camera, the lights and the floating parts.

## Render the 60-second video
From the repo folder, with `blender` as the full path on a Mac: `/Applications/Blender.app/Contents/MacOS/Blender`

```bash
B="blender -b --factory-startup --python-exit-code 1 --python video/scene.py --"
$B --list                                             # shots and frame numbers
$B --frames 30,190,280,480,590,690 --scale 50         # a few test pictures
$B --frames 850,1130,1250,1430,1490,1530,1620,1770 --scale 50
$B                                                    # all 1800 pictures
$B --layer words                                      # all the words, on a transparent background
```

Pictures go to `video/render/picture/0001.png` and so on, words to `video/render/words/`. Finished files are skipped, so a stopped render continues where it left off. **Delete the old pictures of a shot before rendering it again** after a change. `--engine eevee` is a faster choice with simpler light. It has not been checked for looks.

Put them together:

```bash
ffmpeg -framerate 30 -i video/render/picture/%04d.png -framerate 30 -i video/render/words/%04d.png -i video/music.mp3 \
  -filter_complex "[0][1]overlay=format=auto,format=yuv420p[v]" -map "[v]" -map 2:a -t 60 -c:v libx264 -crf 16 -preset slow -c:a aac -b:a 192k -movflags +faststart video/pendubot_launch.mp4
```

## Motions
`motion_sample/` has **trial motions from Octave and MuJoCo on a cloud computer**. They are for test pictures only. The 200 arms in it are older ideal runs without noise, delay or friction, so **don't use it for the final video**.

The final motions come from MATLAB. This writes `motion/`, which `scene.py` uses first when it exists:

```matlab
cd ~/Documents/Pendubot/matlab
export_video_motions
```

It ends with four PASS or FAIL lines that say whether the words on screen are still true. The last one says FAIL when fewer than 200 of the 200 realistic swing-ups work. That's fine: the words layer takes the real count from `motion/check.csv`. The run of 2026-12-29 gave 199. Without that file, shot 10 says "XXX of 200 stand." Run it again after any change to the gains, friction or network. `mujoco.csv` comes from `python video/mujoco_motion.py` instead.

Before the final render, check that `scene.py` prints `motion:` paths in `motion/`, not `motion_sample/`. Only `mujoco.csv` may come from `motion_sample/`: that MuJoCo run used the final gains and matches the final MATLAB swing-ups to all 4 saved decimals.

## Files
| File | What it is | Made by |
|---|---|---|
| `parts.npz` | CAD and board shapes, plain number arrays | `make_parts.py` |
| `board_top.png` | Copper, openings and print of the board, from the Gerber files | `make_parts.py` |
| `stress.npz` | Stress on link 1 from section 11.2, solid-bar masses, 0.5 mm mesh | `make_stress.py` |
| `web_demo.mp4` | The real web demo, recorded frame by frame | `record_web_demo.py` |
| `music_15s.wav` | Music for the 15 s video, CC0 | `make_music_15s.py` |
| `music.mp3` | Music for the 30 s and 60 s videos. Credit needed if published, see `MUSIC.md` | `make_music.py` |
| `fonts/` | Inter, free under the SIL Open Font License | [rsms/inter](https://github.com/rsms/inter) |
