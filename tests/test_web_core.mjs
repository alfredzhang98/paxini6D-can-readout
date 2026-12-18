// Tests for the protocol, filter and recording code inside paxini6d.html (no hardware needed).
// Run with: node --test tests/
import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import vm from "node:vm";

const html = readFileSync(new URL("../paxini6d.html", import.meta.url), "utf8");
const code = html.slice(html.indexOf("<script>") + 8, html.indexOf("</script>"));
const sandbox = { module: { exports: {} }, performance, setTimeout, clearTimeout, setInterval, clearInterval, console };
vm.runInNewContext(code, sandbox);
const core = sandbox.module.exports;
const sleep = ms => new Promise(r => setTimeout(r, ms));
const waitFor = async (cond, ms = 4000) => { const end = Date.now() + ms; while (Date.now() < end) { if (cond()) return true; await sleep(10); } return false; };

const packet = (id, data, kind = 0x11) => Uint8Array.from([0xAA, kind, 8, id & 0xFF, id >> 8, 0, 0, ...data, 0x55]);
const MANUAL = Buffer.from("000070410000004100004040" + "0000A0400000B0410000803F", "hex");

test("CAN frame encoding matches the Damiao driver template", () => {
  const want = [0x55, 0xAA, 0x1E, 3, 1, 0, 0, 0, 0x0A, 0, 0, 0, 0, 0x7F, 0x02, 0, 0, 0, 8, 0, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0];
  assert.deepEqual(Array.from(core.encodeCanFrame(0x27F, [3, 0, 0, 0, 0, 0, 0, 0])), want);
});

test("manual example decodes, even when split byte by byte", () => {
  const stream = [0x2FF, 0x3FF, 0x4FF].flatMap((id, k) => Array.from(packet(id, MANUAL.subarray(8 * k, 8 * k + 8))));
  const parser = new core.FrameParser(), asm = new core.WrenchAssembler(0x7F), out = [];
  for (const b of [0xAA, 0x01, ...stream]) for (const f of parser.feed(Uint8Array.of(b))) { const w = asm.feed(f); if (w) out.push(w); }
  assert.deepEqual(out.map(w => Array.from(w)), [[15, 8, 3, 5, 22, 1]]);
});

test("a missing frame never mixes two samples", () => {
  const asm = new core.WrenchAssembler(0x7F);
  const f = id => ({ kind: 0x11, id, data: new Uint8Array(8) });
  const out = [f(0x2FF), f(0x4FF), f(0x2FF), f(0x3FF), f(0x4FF)].map(x => asm.feed(x)).filter(Boolean);
  assert.equal(out.length, 1); assert.equal(asm.dropped, 1);
});

test("version strings from both manual variants", () => {
  assert.equal(core.parseVersion(Uint8Array.from([0, 7, 0x4C, 0x31, 0x2E, 0x30, 0x2E, 0x31])), "L1.0.1");
  assert.equal(core.parseVersion(Uint8Array.from([0, 0x56, 0x5F, 0x31, 0x2E, 0x30, 0x2E, 0x30])), "V_1.0.0");
});

test("client falls back to polling and delivers about the requested rate", async () => {
  const tr = new core.DemoTransport(0x7F); const times = [];
  const c = new core.PX6DClient(tr, { rate: 200, onSample: t => times.push(t) });
  const run = c.run();
  assert.ok(await waitFor(() => c.streaming)); assert.ok(c.polling);
  const n0 = times.length; await sleep(1000); const n = times.length - n0;
  assert.ok(n > 170 && n < 230, `got ${n} samples in 1 s`);
  await c.close(); await tr.close(); await run;
});

test("auto-switch from CANFD: sends the switch, asks for a power cycle, then recovers", async () => {
  const tr = new core.DemoTransport(0x7F, { fdMode: true });
  const c = new core.PX6DClient(tr, { rate: 100 });
  const run = c.run();
  assert.ok(await waitFor(() => /Power-cycle the sensor now/.test(c.status), 6000), c.status);
  assert.ok(tr.commands.some(([cmd, v]) => cmd === 0x11 && v === 0));
  tr.powerCycle();
  assert.ok(await waitFor(() => c.streaming, 6000), c.status);
  await c.close(); await tr.close(); await run;
});

test("auto-switch can be turned off", async () => {
  const tr = new core.DemoTransport(0x7F);
  const c = new core.PX6DClient(tr, { rate: 100, autoCan: false });
  const run = c.run();
  assert.ok(await waitFor(() => c.streaming));
  assert.ok(!tr.commands.some(([cmd]) => cmd === 0x11));
  await c.close(); await tr.close(); await run;
});

test("decimator keeps the save rate from a faster stream", () => {
  const d = new core.Decimator(100); let kept = 0;
  for (let i = 0; i < 800; i++) if (d.take(i / 800)) kept++;       // 800 Hz for 1 s
  assert.ok(kept >= 99 && kept <= 101, `kept ${kept}`);
  const all = new core.Decimator(0); assert.ok(all.take(0) && all.take(1e-6));
});

test("CSV header, rows and file name", () => {
  const cols = { raw: true, filtered: true };
  const head = core.csvHeader(cols).trim().split(",");
  assert.deepEqual(head.slice(0, 5), ["time_s", "unix_time_s", "Fx_N", "Fy_N", "Fz_N"]);
  assert.equal(head.length, 14); assert.ok(head.includes("Mz_Nm_filt"));
  const row = core.csvRow(0.5, 1700000000.123, [1, 2, 3, 0.1, 0.2, 0.3], [1, 2, 3, 0.1, 0.2, 0.3], cols).trim().split(",");
  assert.equal(row.length, 14); assert.equal(row[2], "1.00000"); assert.equal(row[5], "0.100000");
  assert.equal(core.recordingName(new Date(2026, 11, 18, 9, 5, 7), ""), "paxini6d_20261218_090507.csv");
  assert.equal(core.recordingName(new Date(2026, 11, 18, 9, 5, 7), " push test/1 "), "paxini6d_20261218_090507_push_test_1.csv");
});

function noisy(n, fs, f) { const xs = []; for (let i = 0; i < n; i++) { const t = i / fs; xs.push([t, f(t) + 0.05 * (Math.random() * 2 - 1)]); } return xs; }
const sd = a => { const m = a.reduce((s, v) => s + v, 0) / a.length; return Math.sqrt(a.reduce((s, v) => s + (v - m) ** 2, 0) / a.length); };

test("adaptive filter: quiet at rest, follows a fast step", () => {
  const flt = new core.OneEuro(1.0, 8, 50);
  const out = noisy(2000, 500, t => (t < 2 ? 0 : 10)).map(([t, x]) => [t, flt.step(x, t)]);
  const rest = out.filter(([t]) => t > 1 && t < 2).map(([, y]) => y);
  assert.ok(sd(rest) < 0.01, `rest noise ${sd(rest)}`);
  const after = out.find(([t]) => t >= 2.05)[1];                    // 50 ms after the step
  assert.ok(after > 9, `after 50 ms: ${after}`);
});

test("low-pass filter: removes 100 Hz, keeps 1 Hz, starts without a jump", () => {
  const flt = new core.Butterworth(5);
  const ys = []; for (let i = 0; i < 2500; i++) { const t = i / 500; ys.push([t, flt.step(3 + Math.sin(2 * Math.PI * 100 * t), t)]); }
  assert.ok(Math.abs(ys[1][1] - 3) < 0.5, `start ${ys[1][1]}`);
  const tail = ys.slice(1500).map(([, y]) => y);
  assert.ok(sd(tail) < 0.01, `100 Hz residual ${sd(tail)}`);
  const lp = new core.Butterworth(5); let peak = 0;
  for (let i = 0; i < 2500; i++) { const t = i / 500, y = lp.step(Math.sin(2 * Math.PI * 1 * t), t); if (t > 2) peak = Math.max(peak, y); }
  assert.ok(peak > 0.9, `1 Hz gain ${peak}`);
});

test("niceCeil", () => {
  assert.equal(core.niceCeil(0.3, 1), 1); assert.equal(core.niceCeil(23, 1), 30); assert.equal(core.niceCeil(0.06, 0.05), 0.075); assert.equal(core.niceCeil(0.14, 0.05), 0.15); assert.equal(core.niceCeil(0.29, 0.05), 0.3);
});
