# Task: update the Pendubot demo on this portfolio site

You are in my portfolio repo (`honwesley-portfolio`): a static site written by `python3 _build/build.py`. It already has a live Pendubot simulation, on the home page and on `projects/pendubot.html`. Replace it with the new version in `pendubot-web-demo.zip`. If you can't find the zip, ask me where it is.

Unzip it to a temporary folder outside the repo, and don't add the zip or that folder to the repo. Don't commit or push. I do that myself.

## What's new

The simulation now runs the final controllers from my MATLAB project, https://github.com/honwesley/pendubot. It also has three new controls: a push on link 2, a 32° starting lean, and extra mass on the tip.

| File in the zip | What it is |
|---|---|
| `pendubot.js` | The whole simulation. Replaces the old one |
| `rig.html` | Markup for the panel. Replaces the `SIM` string in `build.py` |
| `rig.css` | A few new rules for `styles.css` |
| `tests/check.cjs` | Compares the simulation with the MATLAB results |
| `preview.html` | The finished panel on its own page, to show how it should look |

## Steps

Look at the current files first. They may have changed since these steps were written. If something doesn't match, keep my newer work and adapt.

1. Run `git status`. If there are uncommitted changes in the files below, tell me before you edit them.
2. The simulation is stored twice: in `_build/pendubot.js`, and as an identical block inside `main.js`, from the "Pendubot simulation" comment to its closing `})();`. Replace both with the new `pendubot.js`. Leave the rest of `main.js` alone.
3. In `_build/build.py`, replace the contents of the `SIM = """..."""` string with `rig.html`.
4. In `styles.css`, add the rules from `rig.css` right after the `.rig figcaption { ... }` rule. The new panel uses the existing styles and color variables for everything else.
5. In `_build/build.py`, update the text next to the panel:
   - Home page, the three steps in `<ol class="how">`:
     1. Choose PID, LQR, NMPC or fuzzy control.
     2. Drag link 1, push link 2, or add mass that the controller doesn't know about.
     3. Start from a 32° lean. NMPC catches it. The others fall and swing back up.
   - Project page, the paragraph under "Try it": "The same simulation as my MATLAB model, running in your browser. Pick a controller, then drag link 1 or push link 2. Try the 32° lean: NMPC catches it, while the others fall and swing back up. Extra tip mass shows what happens when the model is wrong."
6. In `README.md`, update "The hero simulation" section:
   - The controllers, gains and switching rule now follow the MATLAB project, and `tests/check.cjs` in the zip checks this.
   - Balance takes over when the LQR cost-to-go is below 40 **and** a 0.4 s simulation ahead says the controller will hold. It hands back to swing-up above 120.
   - NMPC: 0.4 s horizon, 8 blocks, a new plan every 10 ms, Gauss-Newton with a line search. On a slow device it plans every 20 ms, and the panel says so.
   - Fuzzy: 25 rules, min AND, weighted average, input peaks at 0, ±0.4 and ±1.
   - "Push link 2" is 0.05 N·m on the elbow for 0.1 s, so the elbow is no longer completely free of outside torque. Dragging still acts on link 1 only.
   - Remove the old claims about random-state recovery and the 7.7 s and 6 s times. They describe the old controllers.
7. Run `python3 _build/build.py`. If Pillow is installed, it may rewrite `.webp` images that have nothing to do with this. Restore only those images with `git restore`, and only if they were unchanged in step 1.

## Check it

1. `node <temporary folder>/tests/check.cjs _build/pendubot.js` must end with "Everything matches MATLAB." Adding `--all` also runs the many-start tests, which take about a minute.
2. Confirm that `main.js` contains `_build/pendubot.js` exactly.
3. Serve the site locally and open the home page and `projects/pendubot.html`, at desktop width and 375 px wide, in light and dark mode. There should be no console errors and no sideways scrolling.
4. With 0 extra mass, let each run finish. The line under the buttons should show about these times:

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Hanging, then Start motor | 2.28 s | 5.39 s | 1.32 s | 2.01 s |
| Push link 2, once it stands still | 0.75 s | 2.04 s | 0.77 s | 0.75 s |

   From the 32° lean, NMPC takes about 0.85 s without falling. The others fall and swing back up. On a slow computer the NMPC times can differ a little.

## Keep it honest

This is a simulation only. Nothing was built or measured, and the masses, friction and 3 N·m motor limit are assumptions. Keep the caption that says so, and don't add results that aren't in this file.

The write-up in `_build/projects.py` (`slug="pendubot"`) still describes a real build. For example, it says "I'm building it to compare four control strategies on the same hardware" and "masses and inertias taken from CAD". **Don't change this text yet.** Show me each sentence that no longer fits, with a suggested replacement, and wait for my answer.

When you're done, tell me which files changed, what the checks showed, and the git commands to commit and push.
