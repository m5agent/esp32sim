// Exercise the unmodified StopWatch UIFlow2 images in an exported Pages workbench.
// Usage: node tools/stopwatch-stock-workbench.mjs SITE PLAYWRIGHT_MODULE FRAME_OCR OUTPUT V253 V255
// FRAME_OCR accepts a PNG path and prints the text recognized in the frame.
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { join, resolve } from 'node:path';
import { pathToFileURL } from 'node:url';

const [site, playwright, ocr, out, ...images] = process.argv.slice(2);
assert(site && playwright && ocr && out && images.length === 2,
  'Expected SITE PLAYWRIGHT_MODULE FRAME_OCR OUTPUT V253 V255');
const versions = [
  ['v2.5.3', 'ef5e81b6da17ba04a0356b3bde782e9f0f8f93b217701a4414a52a8d8d8532c0'],
  ['v2.5.5', '2d97255a3f1429234606a5e7e68cbe16f5856068c310043979e9eb6c10507513'],
];
const sha256 = bytes => createHash('sha256').update(bytes).digest('hex');
const { chromium } = await import(pathToFileURL(resolve(playwright)));
const base = new URL(site);
const readAsset = async path => {
  const response = await fetch(new URL(path, base));
  assert(response.ok, `${path}: HTTP ${response.status}`);
  return Buffer.from(await response.arrayBuffer());
};
const manifestSha256 = sha256(await readAsset('public-site-manifest.json'));
const runtime = JSON.parse(await readAsset('platform/runtime/esp32sim/runtime.json'));
const wasmSha256 = sha256(await readAsset('platform/runtime/esp32sim/esp32sim.wasm'));
assert.equal(wasmSha256, runtime.wasm.sha256);
const browser = await chromium.launch({ channel: 'chrome', headless: true });
const cdp = await browser.newBrowserCDPSession();
const workerCount = async () => (await cdp.send('Target.getTargets')).targetInfos
  .filter(row => row.type === 'worker' && row.url.includes('/vendor/esp32sim/')).length;

async function exercise(version, firmwareSha256, image) {
  assert.equal(sha256(await readFile(image)), firmwareSha256);
  const dir = join(out, version);
  await mkdir(dir, { recursive: true });
  const page = await browser.newPage({ viewport: { width: 1380, height: 1000 } });
  const receipt = {
    version, firmwareSha256, manifestSha256, wasmSha256,
    runtimeCommit: runtime.source.commit, romSha256: runtime.rom.sha256, status: 'FAIL',
  };
  await page.route(url => url.origin !== base.origin || /\/api\/v1(?:\/|$)/.test(url.pathname),
    route => route.abort());
  try {
    await page.addInitScript(() => {
      const sample = globalThis.stock = { serial: {}, inputs: [], seconds: 0, frames: 0 };
      globalThis.Worker = class extends Worker {
        constructor(url, options) {
          super(url, options);
          this.stockRuntime = String(url).includes('/vendor/esp32sim/');
          if (!this.stockRuntime) return;
          this.addEventListener('message', ({ data }) => {
            if (data.bin && new Uint8Array(data.bin)[0] === 1) sample.frames++;
            if (!data.text) return;
            const event = JSON.parse(data.text);
            if (event.t === 'serial') {
              sample.serial[event.src] = ((sample.serial[event.src] || '') + event.data).slice(-32768);
            }
            if (event.t === 'stat') sample.seconds = event.time;
          });
        }

        postMessage(message, transfer) {
          if (this.stockRuntime && message.op === 'create') {
            sample.board = message.board;
            sample.jit = message.jit;
            sample.flashMb = message.flash_mb;
            sample.psramMb = message.psram_mb;
          }
          if (this.stockRuntime && message.op === 'text') {
            const event = JSON.parse(message.data);
            if (event.t === 'btn' || event.t === 'touch') sample.inputs.push(event);
          }
          return super.postMessage(message, transfer);
        }
      };
    });
    const url = new URL(base);
    url.search = new URLSearchParams({ device: 'stopwatch', mode: 'browser', engine: 'esp32sim', autostart: '0' });
    await page.goto(url.href, { waitUntil: 'domcontentloaded' });
    await page.waitForFunction(() => document.querySelector('#deviceMount')?.dataset.deviceId === 'stopwatch');
    await page.locator('[name=firmwareSource][value=local]').evaluate(el => el.click());
    await page.locator('#firmwareFile').setInputFiles(image);
    await page.locator('#startBtn').click();
    await page.waitForFunction(() => stock.frames > 0, null, { timeout: 90000 });
    assert.equal(await page.locator('#firmwareInputSha256').textContent(), firmwareSha256);
    receipt.runtimeFlashSha256 = await page.locator('#firmwareRuntimeSha256').textContent();
    const screen = page.locator('#rawFrameCanvas');
    if (!await screen.isVisible()) await page.locator('#nativeScreenBtn').click();
    assert.deepEqual(await screen.evaluate(canvas => [canvas.width, canvas.height]), [466, 466]);

    // Stock firmware draws its readiness state. It doesn't print the editor fixture's marker.
    async function view(label, matches) {
      const path = join(dir, `${label}.png`);
      const deadline = Date.now() + 90000;
      while (Date.now() < deadline) {
        const data = await screen.evaluate(canvas => canvas.toDataURL('image/png').split(',')[1]);
        const bytes = Buffer.from(data, 'base64');
        await writeFile(path, bytes);
        const recognized = execFileSync(resolve(ocr), [path], { encoding: 'utf8' });
        if (matches(recognized)) {
          (receipt.frames ??= {})[label] = sha256(bytes);
          return recognized;
        }
        await page.waitForTimeout(350);
      }
      throw new Error(`Expected stock ${label} view did not appear`);
    }

    await view('home', text => /OFFLINE/i.test(text) && /DEVELOP/i.test(text));
    const model = page.locator('#deviceMount canvas').first();
    await model.focus();
    const hold = async (down, up) => {
      const start = await page.evaluate(() => stock.seconds);
      await down();
      try {
        await page.waitForFunction(before => stock.seconds >= before + 0.24, start, { timeout: 15000 });
      } finally {
        await up();
      }
    };
    await hold(() => page.keyboard.down('a'), () => page.keyboard.up('a'));
    const brightness = text => text.match(/\b(25|50|75|100)\s*%/)?.[1];
    const settings = await view('settings', text => /BRIGHTNESS/i.test(text) && brightness(text));
    await screen.scrollIntoViewIfNeeded();
    const box = await screen.boundingBox();
    await page.mouse.move(box.x + box.width * 340 / 466, box.y + box.height * 242 / 466);
    await hold(() => page.mouse.down(), () => page.mouse.up());
    const touched = await view('brightness', text =>
      /BRIGHTNESS/i.test(text) && brightness(text) && brightness(text) !== brightness(settings));
    receipt.brightness = [Number(brightness(settings)), Number(brightness(touched))];

    const observed = await page.evaluate(() => stock);
    const { board, jit, flashMb, psramMb } = observed;
    receipt.profile = { board, jit, flashMb, psramMb };
    assert.deepEqual(receipt.profile, { board: 'm5stack-stopwatch', jit: false, flashMb: 16, psramMb: 8 });
    assert.deepEqual(observed.inputs.filter(event => event.t === 'btn').map(({ pin, v }) => [pin, v]),
      [[2, 1], [2, 0]]);
    assert.deepEqual(observed.inputs.filter(event => event.t === 'touch').map(event => event.down), [1, 0]);
    receipt.inputs = observed.inputs;
    receipt.guestSeconds = observed.seconds;
    receipt.console = Object.fromEntries(Object.entries(observed.serial).map(([source, text]) => [source, {
      powerOn: (text.match(/rst:0x1 \(POWERON\)/g) || []).length,
      entries: (text.match(/entry 0x403c8890/g) || []).length,
      i2cHandleMisses: (text.match(/this port has not been initialized/g) || []).length,
    }]));
    for (const source of ['uart0', 'usb']) {
      assert.equal(receipt.console[source]?.entries, 1);
      assert.equal(receipt.console[source]?.powerOn, 1);
    }
    assert.equal(await workerCount(), 1);
    receipt.status = 'PASS';
  } finally {
    if (await page.locator('#stopBtn').isVisible()) await page.locator('#stopBtn').click();
    for (let i = 0; i < 100 && await workerCount(); i++) await page.waitForTimeout(50);
    receipt.workersAfterStop = await workerCount();
    if (receipt.workersAfterStop) receipt.status = 'FAIL';
    await writeFile(join(dir, 'summary.json'), JSON.stringify(receipt, null, 2) + '\n');
    await page.close();
    assert.equal(receipt.workersAfterStop, 0);
  }
  console.log(JSON.stringify(receipt));
}

try {
  for (const [index, [version, hash]] of versions.entries()) await exercise(version, hash, images[index]);
} finally {
  await browser.close();
}
