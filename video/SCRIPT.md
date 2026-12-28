# Pendubot launch video script

60 seconds, for LinkedIn and the portfolio. Music and animation, no voiceover. Nothing is rendered yet.

**The idea:** an arm with one motor stands itself up. Then the video makes life harder for it, one step at a time, until only one controller survives.

## Script

| # | Time | What moves | Words on screen |
|---|---|---|---|
| 1 | 0 to 4 s | The arm hangs still for a moment, then whips upright and balances, in real time. No logo or title first. | none |
| 2 | 4 to 8 s | Slow zoom on the balancing arm. The shoulder lights up, then the elbow swings loose. | **One motor. Two joints.** |
| 3 | 8 to 10 s | The arm draws itself into the title. | **Pendubot** |
| 4 | 10 to 18 s | The screen splits into four arms, two by two. All swing up together in real time. Fuzzy settles first, PID last. | **Four controllers.** Name on each arm: LQR, PID, Fuzzy, NMPC |
| 5 | 18 to 22 s | The same push hits all four on the beat. All four recover. | **One push.** |
| 6 | 22 to 28 s | Freeze on four arms leaning 32°. Release at half speed. Three fall, NMPC stands up. | **32° lean.** Then: **Only NMPC recovers.** |
| 7 | 28 to 34 s | Four maps fill in square by square, one square per starting position. The saved area glows. | **441 starts each.** Then the share saved: 43.8%, 46.0%, 43.3%, 50.6% |
| 8 | 34 to 40 s | 200 tiny arms fill the screen and swing up at double speed, until every one is standing. | **Add noise, delay and friction.** Then: **200 of 200 swing up.** |
| 9 | 40 to 44 s | The MATLAB arm and the MuJoCo arm swing up, slide together and line up. | **Two physics engines. Same motion.** |
| 10 | 44 to 48 s | The 3D model turns once, with its arm moving. | **Designed in 3D.** |
| 11 | 48 to 52 s | The camera dives to the controller board on the base. Parts drop into place. | **Down to the circuit board.** |
| 12 | 52 to 56 s | The web demo. A cursor grabs the arm, shoves it, and it recovers. | **Try it yourself.** |
| 13 | 56 to 60 s | The arm swings up once more and stops on the last note. | **Pendubot**, **Wesley Hon and Joyce Xu**, honwesley.github.io/honwesley-portfolio |

A small line stays in the corner throughout: "Simulation, assumed values". In shots 10 and 11 it changes to "Design only, not built".

**About the words:** you said just music and animation, so I kept them to a few per shot. For a version with almost no words, keep only the controller names, the corner line and shot 13. Shots 7 and 8 are the hardest to follow without them.

## Spots for unfinished parts

The video is a full 60 seconds without any of these. Each one replaces a piece of a shot only if its result is finished and checked.

| Section | Where it goes | What it shows | If it isn't ready |
|---|---|---|---|
| 13.4 MuJoCo video | Shot 9, right side | [Joyce's MuJoCo recording] | Draw the MuJoCo arm from its saved motion |
| 11 Stress check | Shot 10, 46 to 48 s | [Stress colors spread over the links] | The 3D model keeps turning |
| 9 Embedded code | Shot 11, 50 to 52 s | [C code running on the simulated microcontroller] | The camera stays on the board |
| 14 Learned controller | Shot 12, 52 to 54 s | [A fifth arm balances. Words: "And one that taught itself."] | The web demo gets all 4 seconds |

If the learned controller doesn't work well enough, leave it out. Shot 4 stays at four controllers either way.

## Shape and look

- **Shape:** one tall 4:5 video, 1080 x 1350, 30 frames per second, for both places. It fills more of a phone screen than a wide video, and four arms fit well two by two.
- **Safe area:** keep everything important in the middle 1080 x 1080, so it can be cropped to a square if needed. The LinkedIn guides I found disagree on whether 4:5 is officially listed for normal posts, so check the preview before posting.
- **Look:** dark background, link 1 blue and link 2 orange in every shot, including the 3D model. Large plain text.
- **Cover image:** the arm balanced upright with the word "Pendubot".
- **It has to work muted,** because feeds often start videos without sound.

## Music

- **Style:** clean instrumental electronic, 120 beats per minute. Every cut then lands on a beat.
- **Shape of the track:** quiet for 0 to 10 s, full beat from 10 s, a drop to near silence at 22 s for the freeze, building from 28 s, biggest at 34 to 40 s, one final hit near 58 s.
- **Where:** [Pixabay Music](https://pixabay.com/music/). It's free, needs no credit, and its [FAQ](https://pixabay.com/service/faq/) allows use in social media videos. Search "minimal electronic" or "technology".
- **When you pick one:** save the track link, the file name and the [license page](https://pixabay.com/service/license-summary/) as proof. Avoid tracks with the shield icon, which are registered for automatic copyright claims on YouTube.
- Don't use a chart song. A personal streaming subscription doesn't cover it.

## Where each fact comes from

| Shot | Fact | Source |
|---|---|---|
| 1 | LQR is upright from 2.28 s | README, MATLAB |
| 4 | Upright at 2.28 s LQR, 5.39 s PID, 1.32 s fuzzy, 2.01 s NMPC. One run each, so the video doesn't call a winner | README, MATLAB |
| 5 | 0.05 N·m on link 2 for 0.1 s. Back within 2° in 0.75 to 2.04 s | README, MATLAB |
| 6 | From 32°, NMPC settles in 0.85 s, and LQR, PID and fuzzy fall | README and `results/final_lean32.mp4`, MATLAB |
| 7 | Recovery map, 441 starts from rest per controller | `results/recovery_map.csv`, MATLAB |
| 8 | 50 of 50 realistic swing-ups for each of the four controllers, so 200 of 200 | README, MATLAB |
| 9 | Swing-up times match in MATLAB and MuJoCo | README. The MuJoCo run was on a cloud computer, so add "MuJoCo: cloud run" in small text |
| 10, 11 | Draft 3D model and board, not built or tested | `cad/`, `pcb/` |

## Before rendering

1. Finish 9, 11, 13.4 and 14, or decide to leave them out.
2. Wesley picks the music track.
3. Wesley runs one MATLAB script that saves the motions for shots 1 to 8. The current videos are wide with a white background, so the arms get redrawn from the real motion. Shot 8 needs its 200 runs repeated, because only the results were saved. That script isn't written yet.
4. Wesley chooses whether to render on their computer or in the cloud.
5. Check every number against the final report.
