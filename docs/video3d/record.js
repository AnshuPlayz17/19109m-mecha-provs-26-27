// Records a route's 3D video frame by frame (no skipped frames): node record.js <route.json> <out.mp4>
const { chromium } = require('playwright');
const { spawn } = require('child_process');
const path = require('path');
(async () => {
  const [route, out] = process.argv.slice(2);
  const browser = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist', '--allow-file-access-from-files'] });
  const page = await browser.newPage({ viewport: { width: 1920, height: 1080 } });
  await page.goto('file://' + path.resolve(__dirname, 'scene.html'));
  const total = await page.evaluate(async (u) => await window.load(u), 'file://' + path.resolve(route));
  const FPS = 60, INTRO = 1.4, OUTRO = 4.0;
  const n = Math.round((INTRO + total + OUTRO) * FPS);
  const ff = spawn('ffmpeg', ['-y', '-loglevel', 'error', '-f', 'image2pipe', '-framerate', String(FPS), '-c:v', 'mjpeg', '-i', '-',
    '-c:v', 'libx264', '-preset', 'medium', '-crf', '18', '-pix_fmt', 'yuv420p', '-r', String(FPS), '-movflags', '+faststart', out], { stdio: ['pipe', 'inherit', 'inherit'] });
  const only = process.env.ONLY ? process.env.ONLY.split(',').map(Number) : null;
  // SHARD=k/m renders only part k of m, so parts can run at the same time (join them with ffmpeg concat)
  const [sk, sm] = (process.env.SHARD || '0/1').split('/').map(Number);
  const f0 = Math.floor(n * sk / sm), f1 = Math.floor(n * (sk + 1) / sm);
  if (f0 > 0) await page.evaluate(([f0, FPS, INTRO]) => { for (let f = 0; f < f0; f++) window.render(f / FPS - INTRO, f === 0 ? 'jump' : 'cam'); }, [f0, FPS, INTRO]);
  for (let f = f0; f < f1; f++) {
    const t = f / FPS - INTRO;
    if (only && !only.some(o => Math.abs(o - t) < 0.009)) continue;
    await page.evaluate(([t, m]) => window.render(t, m), [t, f === 0 ? 'jump' : '']);
    const img = await page.screenshot({ type: 'jpeg', quality: 92 });
    if (only) require('fs').writeFileSync(out.replace('.mp4', `_${t.toFixed(1)}.jpg`), img);
    else if (!ff.stdin.write(img)) await new Promise(r => ff.stdin.once('drain', r));
    if (f % 600 === 0) console.log(out, f, '/', n);
  }
  ff.stdin.end(); await new Promise(r => ff.on('close', r));
  await browser.close();
})();
