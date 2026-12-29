# Pendubot launch video script

An ad in the style of a phone launch film, for the portfolio. Fully animated in 3D, with music and a few big words. No voiceover.

**The final video is the 15-second one.** It's made from the pictures of the 60-second video, which is built in `scene.py`. See [README.md](README.md) for how to make each one.

## The final 15-second video

One continuous zoom with no cuts: every shot grows out of a spot in the one before. No small captions and no credit line. Made by `make_zoom.py`, with the music from `make_music_15s.py`.

| Time | What you see | Big words | Music |
|---|---|---|---|
| 0 to 3 s | The arm swings up and stops upright | none | Quiet start |
| 3 to 5 s | Every part floats apart, on white | **Every part, designed.** | The beat starts |
| 5 to 7 s | Over the circuit board | **Its own circuit board.** | Same beat |
| 7 to 10 s | Four arms let go at a steep lean, at half speed. Three fall, one stands up | **30° lean.** / **Only NMPC stands.** | Drops back at 7 s and rises, full beat from 9 s |
| 10 to 13 s | 200 arms in rows | **Noise. Delay. Friction.** / **199 of 200 stand.** | Full beat |
| 13 to 15 s | One last arm, balanced | **Pendubot** / Wesley Hon and Joyce Xu / honwesley.github.io/honwesley-portfolio | Last note |

Times are when a shot fills the screen. The zoom into it starts about a second earlier. The facts behind the words are in the table at the end.

There are two longer versions: 60 seconds (the full script below) and a 30-second cut of it, made by `make_short.py`.

## The 60-second video

**The idea:** treat the arm like a product being revealed. First its shape in the dark, then one huge swing, then what's inside it, then what it can survive. No graphs, no screen recordings, no tables.

### Shots

| # | Time | What you see | Big words |
|---|---|---|---|
| 1 | 0 to 4 s | Black. A line of light slides along a metal edge. Extreme close-ups: a rounded link end, a screw, the gold elbow disc. You can't tell what it is yet. | none |
| 2 | 4 to 8 s | The beat hits. The lights snap on and the arm whips from hanging to upright in one move, in real time, while the camera sweeps around it. It stops dead still. | none |
| 3 | 8 to 10 s | The arm stands balanced, the name behind it. | **Pendubot** |
| 4 | 10 to 14 s | Close-up of the motor turning the shoulder. Cut to the elbow swinging free. | **One motor.** / **Two joints.** |
| 5 | 14 to 20 s | The arm and motor float apart into every part, hang in the air while the camera glides through, then snap back together on the beat. In the last 2 s, one link glows with its stress colors. | **Every part, designed.** / **Stress checked.** |
| 6 | 20 to 24 s | The camera dives down the post, through the clear box and skims over the circuit board like a city at night. | **Its own circuit board.** |
| 7 | 24 to 32 s | Four arms, two by two, floating in the dark. All swing up together in real time and lock upright one by one. | **Four ways to balance.** A small name appears under each arm once it stands: LQR, PID, Fuzzy, NMPC |
| 8 | 32 to 36 s | A pulse of light hits all four. They bend, catch themselves and go still. | **Push it.** / **It recovers.** |
| 9 | 36 to 42 s | Music cuts out. Four arms frozen at a steep lean. Released at half speed: three fall, and their names and lights go out. One stands up. | **30° lean.** / **Only NMPC stands.** |
| 10 | 42 to 48 s | Music returns, full power. The camera pulls back and up to show 200 arms in rows, all swinging up like a wave until they stand. Twice real speed, then real time once the count appears. The one that misses is shown missing. | **Noise. Delay. Friction.** / **199 of 200 stand.** |
| 11 | 48 to 52 s | Two arms, one solid and one made of glowing lines, swing up and merge into one. In the last 2 s, a fifth arm swings up in violet light. | **Two physics engines. Same motion.** / **And one that taught itself.** |
| 12 | 52 to 56 s | A floating screen with the web demo on it. A cursor shoves the arm, and it stands back up. | **Try it yourself.** |
| 13 | 56 to 60 s | One last arm, balanced, slow push-in. Final note, fade to black. | **Pendubot** / **It exists only in simulation.** / Wesley Hon and Joyce Xu / honwesley.github.io/honwesley-portfolio |

**Small print, 60-second video only:** like in a real ad, one small line sits at the bottom of the shots. "Simulated motion, assumed values" for the arm, and "Design only, not built" for shots 1, 5 and 6. The animation will look real, so this line matters. The 15-second video doesn't have it, so the text next to it on the portfolio should say that the arm is simulated.

## Look

- **Setting:** black studio, glossy dark floor, thin bright edge lighting. One flip to pure white at shot 5 for contrast, then back to black.
- **Color:** blue anodized link 1, orange link 2, brushed metal joints. The 3D file has both links blue, so link 2 gets recolored.
- **Camera:** always moving slowly, except when the arm stops. When it stops, everything stops.
- **Words:** one short line at a time, huge, white, clean sans-serif. Each appears on a beat and is gone in under 2 seconds.
- **Shape:** one tall 4:5 video, 1080 x 1350. The important parts are in the middle 1080 x 1080, so it can be cropped to a square.
- **Cover image:** shot 3.
- **Style only:** no Apple logo, product, font, footage or music. The screen in shot 12 is a plain one, not an iPhone.

## Real motion

- Shots 2, 4 and 7 to 11 move with the project's own simulation data, not hand animation. The camera, lights, floating parts and shot 1 are made up for looks.
- The links in the 3D model are 11 in between joints, the same as in the simulation, so the motion fits it directly.
- The simulation uses lighter assumed masses than the 3D model's estimates. That's covered by "assumed values".

## Parts that were unfinished

- **11 Stress check:** done, in the last 2 s of shot 5.
- **14 Learned controller:** done, in the last 2 s of shot 11.
- **9 Embedded code:** left out until the C code passes on the simulated chip. Then shot 6 can end with "Runs its own code."

## Music

**15-second video: "All The Fight Left" by [HoliznaCC0](https://freemusicarchive.org/music/holiznacc0/waves-of-nostalgia-2/all-the-fight-left/)**, electronic pop at 120 beats per minute. It's CC0, so it needs no credit.

**30- and 60-second videos: "Voltaic" by Kevin MacLeod**, a driving electronic track at 120 beats per minute, so every cut lands on a beat. It's cut to the 60-second video in `music.mp3`:

| Time | Music | Picture |
|---|---|---|
| 0 to 4 s | No bass, rising | Close-ups in the dark |
| 4 s | Low hit, groove starts | The arm swings up |
| 14 s | Full beat | Every part floats apart |
| 36 s | Drops away, then builds | 30° lean |
| 42 s | Full beat again, the track's own finale | 200 arms |
| 58 s | Last note | Names |

"Voltaic" needs a credit if one of those two videos is ever published. Both licenses and the credit line are in [MUSIC.md](MUSIC.md).

## Where each fact comes from

The motion numbers are from Wesley's MATLAB, run on 2026-12-29 with the final elbow friction and swing-up gains (`motion/check.csv`).

| Shot | Fact | Source |
|---|---|---|
| 2 | LQR swing-up, upright from 2.27 s | `motion/check.csv`, MATLAB |
| 7 | Upright at 2.27 s LQR, 5.32 s PID, 1.88 s fuzzy, 1.41 s NMPC. One run each, so the video names no winner | `motion/check.csv`, MATLAB |
| 8 | 0.05 N·m on link 2 for 0.1 s. Back within 2° in 0.76 to 2.04 s | `motion/check.csv`, MATLAB |
| 9 | From 30°, NMPC settles in 0.96 s, and LQR, PID and fuzzy fall. It was 32° before the elbow friction was added | `motion/check.csv`, MATLAB |
| 10 | 50 realistic swing-ups for each controller: LQR, PID and NMPC 50 of 50, fuzzy 49 of 50. The one miss stood up after 9.97 s, later than the 9.5 s limit. `scene.py` counts and writes the number itself | `motion/check.csv`, MATLAB |
| 11 | Swing-up times match in MATLAB and MuJoCo. The MuJoCo run was on a cloud computer, so the small print says so | README |
| 5 | Highest stress 8.1 MPa, about 1/30 of the 240 MPa where the metal starts to bend. The picture uses the 0.5 mm mesh, with 8.0 MPa | `results/link_fea.csv`, loads from MATLAB, stress from Python |
| 11 | The learned controller swings up in 50 of 50 starts. The arm shown is the first of three trained networks | `results/rl_starts.csv`, MATLAB |
| 1, 5, 6 | Draft 3D model and finished board design, not built or tested | `cad/`, `pcb/` |

## Before the final render

1. Finish the controller tuning and any friction change.
2. Run `export_video_motions` in MATLAB. All four checks at the end must say PASS.
3. Wesley approves the test pictures and the music.
4. Render on Wesley's computer, then check every number against the final report.
