// Make the backup slides (demo/slides.pdf) and the frames of the backup video from demo/index.html.
//   node demo/tools/capture.js pdf  OUT.pdf
//   node demo/tools/capture.js film OUT_DIR FIRST LAST     frames of slides FIRST..LAST, 1280 x 720, 15 fps
//   ffmpeg -framerate 15 -pattern_type glob -i 'OUT_DIR/*.jpg' -c:v libx264 -crf 24 -pix_fmt yuv420p -movflags +faststart docs/media/discussion_demo.mp4
// Needs playwright with chromium (npm i playwright) and, for the PDF, pdf-lib.
const path = require('path'), fs = require('fs');
const { chromium } = require('playwright');
const PAGE = 'file://' + path.resolve(__dirname, '../index.html').split(path.sep).join('/') + '?still=1';
// slide: the moment that tells its story best (PDF), seconds on screen (video)
const STILL = [3, 0, 5.4, 0, 1, 2.4, 3, 6.2, 6, 3, 0.9, 4, 0, 9, 13.5, 2, 0, 5, 3, 3, 8, 9], SECONDS = [9, 5, 8, 6, 11, 9, 6, 11, 6, 6, 6, 21, 5, 9, 18, 5, 5, 8, 5, 6, 10, 5], FPS = 15;
(async () => {
  const [mode, out, a, b] = process.argv.slice(2), film = mode === 'film';
  const browser = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const page = await browser.newPage({ viewport: film ? { width: 1280, height: 720 } : { width: 1920, height: 1080 } });
  await page.goto(PAGE); await page.waitForTimeout(2500);
  if (film) {
    fs.mkdirSync(out, { recursive: true });
    for (let s = +a; s <= +b; s++) for (let i = 0; i < SECONDS[s - 1] * FPS; i++) {
      await page.evaluate(([s, t]) => demo.seek(s, t), [s - 1, i / FPS]);
      await page.screenshot({ path: `${out}/${String(s).padStart(2, '0')}_${String(i).padStart(4, '0')}.jpg`, type: 'jpeg', quality: 88 });
    }
  } else {
    const { PDFDocument } = require('pdf-lib'), pdf = await PDFDocument.create();
    pdf.setTitle('Humanoid Kicker: project discussion');
    for (let s = 0; s < STILL.length; s++) {
      await page.evaluate(([s, t]) => demo.seek(s, t), [s, STILL[s]]); await page.waitForTimeout(150);
      const im = await pdf.embedJpg(await page.screenshot({ type: 'jpeg', quality: 88 }));
      pdf.addPage([960, 540]).drawImage(im, { x: 0, y: 0, width: 960, height: 540 });
    }
    fs.writeFileSync(out, await pdf.save());
  }
  await browser.close();
})();
