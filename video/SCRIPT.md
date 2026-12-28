# Pendubot launch video script

A 60-second ad in the style of a phone launch film, for LinkedIn and the portfolio. Fully animated in 3D, with music and a few big words. No voiceover. Nothing is rendered yet.

**The idea:** treat the arm like a product being revealed. First its shape in the dark, then one huge swing, then what's inside it, then what it can survive. No graphs, no screen recordings, no tables.

## Script

| # | Time | What you see | Big words |
|---|---|---|---|
| 1 | 0 to 4 s | Black. A line of light slides along a metal edge. Extreme close-ups: a rounded link end, a screw, the gold elbow disc. You can't tell what it is yet. | none |
| 2 | 4 to 8 s | The beat hits. The lights snap on and the arm whips from hanging to upright in one move, in real time, while the camera sweeps around it. It stops dead still. | none |
| 3 | 8 to 10 s | The arm stands balanced, the name behind it. | **Pendubot** |
| 4 | 10 to 14 s | Close-up of the motor turning the shoulder. Cut to the elbow swinging free. | **One motor.** / **Two joints.** |
| 5 | 14 to 20 s | The arm and motor float apart into every part, hang in the air while the camera glides through, then snap back together on the beat. | **Every part, designed.** |
| 6 | 20 to 24 s | The camera dives down the post, through the clear box and skims over the circuit board like a city at night. | **Its own circuit board.** |
| 7 | 24 to 32 s | Four arms side by side in the dark, each lit in its own color. All swing up together in real time and lock upright one by one. | **Four ways to balance.** Then a small name under each: LQR, PID, Fuzzy, NMPC |
| 8 | 32 to 36 s | A pulse of light hits all four. They bend, catch themselves and go still. | **Push it.** / **It recovers.** |
| 9 | 36 to 42 s | Music cuts out. Four arms frozen at a steep lean. Released at half speed: three fall and their lights go out. One stands up. | **32° lean.** / **Only NMPC stands.** |
| 10 | 42 to 48 s | Music returns, full power. The camera pulls back and up to show 200 arms in rows, all swinging up like a wave until every one is standing. | **Noise. Delay. Friction.** / **200 for 200.** |
| 11 | 48 to 52 s | Two arms, one solid and one made of glowing lines, swing up and merge into one. | **Two physics engines. Same motion.** |
| 12 | 52 to 56 s | A floating screen with the web demo on it. A cursor shoves the arm, and it stands back up. | **Try it yourself.** |
| 13 | 56 to 60 s | One last arm, balanced, slow push-in. Final note, fade to black. | **Pendubot** / **It exists only in simulation.** / Wesley Hon and Joyce Xu / honwesley.github.io/honwesley-portfolio |

**Small print:** like in a real ad, one small line sits at the bottom of the shots. "Simulated motion, assumed values" for the arm, and "Design only, not built" for shots 1, 5 and 6. The animation will look real, so this line matters.

## Look

- **Setting:** black studio, glossy dark floor, thin bright edge lighting. One flip to pure white at shot 5 for contrast, then back to black.
- **Color:** blue anodized link 1, orange link 2, brushed metal joints. The 3D file has both links blue, so link 2 gets recolored.
- **Camera:** always moving slowly, except when the arm stops. When it stops, everything stops.
- **Words:** one short line at a time, huge, white, clean sans-serif. Each appears on a beat and is gone in under 2 seconds.
- **Shape:** one tall 4:5 video, 1080 x 1350, for both places. Keep the important parts in the middle 1080 x 1080, so it can be cropped to a square. Check LinkedIn's preview before posting, because the guides I found disagree on whether it officially lists 4:5 for normal posts.
- **Cover image:** shot 3.
- **Style only:** no Apple logo, product, font, footage or music. The screen in shot 12 is a plain one, not an iPhone.

## Real motion

- Shots 2, 4 and 7 to 11 move with the project's own simulation data, not hand animation. The camera, lights, floating parts and shot 1 are made up for looks.
- The links in the 3D model are 11 in between joints, the same as in the simulation, so the motion fits it directly.
- The simulation uses lighter assumed masses than the 3D model's estimates. That's covered by "assumed values".

## Spots for unfinished parts

The video fills 60 seconds without any of these. Add each one only if its result is finished and checked.

| Section | Where | What it shows | If it isn't ready |
|---|---|---|---|
| 11 Stress check | Shot 5, last 2 s | [Stress colors glow across the links] | The parts float longer |
| 9 Embedded code | Shot 6, last 2 s | [The main chip lights up. Words: "Runs its own code."] Say so only if the C code passes on the simulated chip | The camera keeps moving over the board |
| 14 Learned controller | Shot 11, last 2 s | [A fifth arm lights up. Words: "And one that taught itself."] | Shot 11 runs the full 4 seconds |
| 13.4 MuJoCo video | Not needed | Shot 11 uses the saved MuJoCo motion instead of a recording | No change |

## Music

- **Style:** instrumental, deep bass, sharp percussion, 120 beats per minute, so every cut lands on a beat.
- **Shape:** one low note for 0 to 4 s, a hard hit at 4 s, full beat from 10 s, silence at 36 s, biggest part at 42 s, last note near 58 s.
- **Sound effects:** a whoosh on each swing, a click when parts snap together, a thud when arms fall.
- **Where:** [Pixabay Music](https://pixabay.com/music/). It's free, needs no credit, and its [FAQ](https://pixabay.com/service/faq/) allows social media videos. Search "product launch", "bass trailer" or "technology".
- **When you pick one:** save the track link, file name and [license page](https://pixabay.com/service/license-summary/) as proof. Avoid tracks with the shield icon, which are registered for automatic copyright claims on YouTube.
- The video still has to make sense muted, because feeds often start without sound.

## Where each fact comes from

| Shot | Fact | Source |
|---|---|---|
| 2 | LQR swing-up, upright from 2.28 s | README, MATLAB |
| 7 | Upright at 2.28 s LQR, 5.39 s PID, 1.32 s fuzzy, 2.01 s NMPC. One run each, so the video names no winner | README, MATLAB |
| 8 | 0.05 N·m on link 2 for 0.1 s. Back within 2° in 0.75 to 2.04 s | README, MATLAB |
| 9 | From 32°, NMPC settles in 0.85 s, and LQR, PID and fuzzy fall | README and `results/final_lean32.mp4`, MATLAB |
| 10 | 50 of 50 realistic swing-ups for each of the four controllers, so 200 of 200 | README, MATLAB |
| 11 | Swing-up times match in MATLAB and MuJoCo. The MuJoCo run was on a cloud computer, so the small print says so | README |
| 1, 5, 6 | Draft 3D model and finished board design, not built or tested | `cad/`, `pcb/` |

## Before rendering

1. Finish 9, 11 and 14, or decide to leave them out.
2. Wesley picks the music track.
3. Wesley runs one MATLAB script that saves the motions. It isn't written yet. Shot 10 needs its 200 runs repeated, because only the results were saved.
4. Wesley chooses whether to render on their computer or in the cloud. This style needs 3D software such as Blender, which is free, and it takes much more computing than plain plots.
5. Render a few still frames first for Wesley to approve, then the full video.
6. Check every number against the final report.
