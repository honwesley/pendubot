# Task: update the Pendubot demo on this portfolio site

You are in my portfolio repo (`honwesley-portfolio`): a static site written by `python3 _build/build.py`. It already has a live Pendubot simulation, installed from an earlier version of this zip. Replace it with the new version in `pendubot-web-demo.zip`. If you can't find the zip, ask me where it is.

Unzip it to a temporary folder outside the repo, and don't add the zip or that folder to the repo. Don't commit or push. I do that myself.

## What's new

- The elbow now has a little friction (0.0014 N·m·s/rad, assumed). It used to have none.
- The swing-up is gentler, so link 2 no longer spins many times on the way up.
- The lean start is 30° instead of 32°, because NMPC no longer catches 32° with the new friction.

The controls and layout are the same.

## Steps

Look at the current files first. If something doesn't match, keep my newer work and adapt.

1. Run `git status`. If there are uncommitted changes in the files below, tell me before you edit them.
2. The simulation is stored twice: in `_build/pendubot.js`, and as an identical block inside `main.js`, from the "Pendubot simulation" comment to its closing `})();`. Replace both with the new `pendubot.js`. Leave the rest of `main.js` alone.
3. In `_build/build.py`, replace the contents of the `SIM = """..."""` string with `rig.html`.
4. `styles.css` needs no change if it already has the rules in `rig.css`. If not, add them right after the `.rig figcaption { ... }` rule.
5. In `_build/build.py`, change "32° lean" to "30° lean" in the text next to the panel, on the home page and the project page.
6. In `README.md`, section "The hero simulation":
   - The elbow is not frictionless anymore. It has no motor, and an assumed friction of 0.0014 N·m·s/rad. Fix this in the paragraph about the motor torque and in the swing-up bullet, which says that link 2 could spin forever.
   - Change the 32° lean to 30°.
7. Search the site for other text about this demo that says "frictionless" or "32°", in `_build/projects.py` too. Show me what you find there before you change it.
8. Run `python3 _build/build.py`. If Pillow is installed, it may rewrite `.webp` images that have nothing to do with this. Restore only those images with `git restore`, and only if they were unchanged in step 1.

## Check it

1. `node <temporary folder>/tests/check.cjs _build/pendubot.js` must end with "Everything matches MATLAB." Adding `--all` also runs the many-start tests, which take about a minute. NMPC may differ from MATLAB by one start there and still pass.
2. Confirm that `main.js` contains `_build/pendubot.js` exactly.
3. Serve the site locally and open the home page and `projects/pendubot.html`, at desktop width and 375 px wide, in light and dark mode. There should be no console errors and no sideways scrolling.
4. With 0 extra mass, let each run finish. The line under the buttons should show about these times:

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Hanging, then Start motor | 2.27 s | 5.32 s | 1.88 s | 1.41 s |
| Push link 2, once it stands still | 0.76 s | 2.04 s | 0.79 s | 0.77 s |

   From the 30° lean, NMPC takes about 0.96 s without falling. The others fall and swing back up. On a slow computer the NMPC times can differ a little.

## Keep it honest

This is a simulation only. Nothing was built or measured, and the masses, friction and 3 N·m motor limit are assumptions. Keep the caption that says so, and don't add results that aren't in this file.

When you're done, tell me which files changed, what the checks showed, and the git commands to commit and push.
