"""Shot 12: record the real web demo (web/preview.html) to web_demo.mp4, 4 s at 30 frames a second.

    pip install playwright       (uses the Google Chrome on this computer, and ffmpeg)
    python record_web_demo.py

The page's clock is stepped by hand, so every frame is exactly 1/30 s. The pointer shoves link 1 and lets go.
"""
import os, subprocess, tempfile
from playwright.sync_api import sync_playwright
HERE = os.path.dirname(os.path.abspath(__file__))
CLOCK = """(() => { let now = 0, q = []; performance.now = () => now;
  window.requestAnimationFrame = f => { q.push(f); return q.length; }; window.cancelAnimationFrame = () => {};
  window.__tick = ms => { now += ms; const r = q; q = []; r.forEach(f => f(now)); }; })()"""
CURSOR = """() => { const c = document.createElement('div'); c.id = 'cur';
  c.innerHTML = '<svg width="52" height="60" viewBox="0 0 26 30"><path d="M3 2v21l5.4-5 3.6 8.4 4-1.7-3.6-8.2 7.6-.5z" fill="#fff" stroke="#000" stroke-width="1.6"/></svg>';
  c.style.cssText = 'position:fixed;left:0;top:0;z-index:99999;pointer-events:none'; document.body.append(c); }"""
d = tempfile.mkdtemp()
with sync_playwright() as p:
    b = p.chromium.launch(channel="chrome"); g = b.new_page(viewport={"width": 760, "height": 1100}, device_scale_factor=2)
    g.add_init_script(CLOCK); g.goto("file://" + os.path.abspath(os.path.join(HERE, "..", "web", "preview.html")))
    g.evaluate("document.documentElement.dataset.theme='dark'; document.dispatchEvent(new Event('themechange'))"); g.evaluate(CURSOR)
    g.get_by_role("button", name="NMPC").first.click(); g.get_by_role("button", name="Upright").first.click()
    start = g.get_by_role("button", name="Start motor")
    if start.count(): start.first.click()
    for _ in range(30): g.evaluate("__tick(1000/30)")
    cv = g.locator("canvas").first; cv.scroll_into_view_if_needed(); r = cv.bounding_box()
    cx, cy, H = r["x"]+r["width"]/2, r["y"]+r["height"]/2, r["height"]
    grab = (cx, cy-0.18*H)
    def pos(i):
        s = lambda a, b: (lambda u: u*u*(3-2*u))(min(1, max(0, (i-a)/(b-a))))
        x = cx+190-190*s(6, 30)+75*s(34, 42)+120*s(50, 80); y = grab[1]+150-150*s(6, 30)+10*s(34, 42)+130*s(50, 80); return x, y
    for i in range(120):
        x, y = pos(i); g.mouse.move(x, y)
        if i == 32: g.mouse.down()
        if i == 43: g.mouse.up()
        g.evaluate(f"document.getElementById('cur').style.transform='translate({x-5}px,{y-4}px)'"); g.evaluate("__tick(1000/30)")
        g.screenshot(path=f"{d}/{i:04d}.png")
    b.close()
subprocess.run(["ffmpeg", "-v", "error", "-y", "-framerate", "30", "-i", d+"/%04d.png", "-c:v", "libx264", "-crf", "16", "-pix_fmt", "yuv420p", os.path.join(HERE, "web_demo.mp4")], check=True)
