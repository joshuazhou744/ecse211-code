"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const staticDir = path.resolve(__dirname, "..", "devtools", "static");
const htmlPath = path.join(staticDir, "index.html");
const cssPath = path.join(staticDir, "style.css");
const jsPath = path.join(staticDir, "app.js");

let passed = 0;
function test(name, fn) {
  try {
    fn();
    passed += 1;
    console.log(`PASS: ${name}`);
  } catch (err) {
    console.error(`FAIL: ${name}`);
    console.error(err);
    process.exitCode = 1;
  }
}

const html = fs.readFileSync(htmlPath, "utf8");
const css = fs.readFileSync(cssPath, "utf8");
const js = fs.readFileSync(jsPath, "utf8");

test("index.html contains control-token meta with __TOKEN__ placeholder", () => {
  assert.match(html, /<meta\s+name="control-token"\s+content="__TOKEN__"\s*\/?>/);
});

test("index.html contains id=\"script-timeout\" and key workbench controls", () => {
  assert.match(html, /id="script-timeout"/);
  assert.match(html, /id="stop-btn"/);
  assert.match(html, /id="script-select"/);
  assert.match(html, /id="map-card"/);
  assert.match(html, /id="log-viewer"/);
  assert.match(html, /211\s*\/\s*CONTROL/);
});

test("style.css has balanced braces and required mapping & script-options classes", () => {
  const opens = (css.match(/\{/g) || []).length;
  const closes = (css.match(/\}/g) || []).length;
  assert.equal(opens, closes, `Unbalanced braces in style.css: ${opens} vs ${closes}`);

  const requiredSelectors = [
    ".map-card",
    ".map-layout",
    ".map-legend",
    ".legend-street",
    ".legend-visited",
    ".legend-exit",
    ".legend-wall",
    ".legend-boundary",
    ".legend-origin",
    ".legend-robot",
    ".map-empty",
    ".script-options-group",
    ".script-option",
    ".option-values",
    ".multiple-values",
    ".flag-option",
    ".option-help",
    ".extra-arguments",
    ".extra-label",
  ];
  for (const sel of requiredSelectors) {
    assert.ok(css.includes(sel), `style.css missing selector ${sel}`);
  }
});

test("app.js parses cleanly with no JS syntax errors and no redacted placeholders", () => {
  new vm.Script(js, { filename: "app.js" });
  assert.ok(!js.includes("<SECRET>"), "app.js must not contain redacted <SECRET>");
  assert.ok(
    js.includes('meta[name="control-token"]'),
    "app.js must read control-token meta tag"
  );
  assert.ok(js.includes("X-Control-Token"), "app.js must send X-Control-Token header");
});

const app = require(jsPath);

test("formatElapsed formats seconds as MM:SS", () => {
  assert.equal(app.formatElapsed(0), "00:00");
  assert.equal(app.formatElapsed(65), "01:05");
  assert.equal(app.formatElapsed(600), "10:00");
  assert.equal(app.formatElapsed(-5), "00:00");
});

test("normalizeBounds defaults to 9x5 grid (x in [-1..7], y in [-1..3])", () => {
  const b = app.normalizeBounds(null);
  assert.deepEqual(b, { min_x: -1, max_x: 7, min_y: -1, max_y: 3 });
});

test("renderMappingSvg renders 9x5 grid, tiles, walls, exits, origin, and robot pose", () => {
  const sampleMapping = {
    status: "complete",
    summary: "Explored 6 street tiles, found 1 exit.",
    mode: "demo",
    scenario: "default",
    bounds: { min_x: -1, max_x: 7, min_y: -1, max_y: 3 },
    tiles: [
      { x: 0, y: 0, kind: "street", visited: true },
      { x: 1, y: 0, kind: "street", visited: true },
      { x: 2, y: 0, kind: "street", visited: false },
      { x: 2, y: 1, kind: "exit", visited: false },
      { x: 3, y: 0, kind: "blocked", visited: false },
    ],
    walls: [
      { x: 0, y: 0, side: "S", sensed: true },
      { x: 1, y: 0, side: "N", sensed: false },
    ],
    origin: { x: 0, y: 0 },
    pose: { x: 1, y: 0, heading: 90 },
    exits: [{ x: 2, y: 1, side: "N" }],
  };

  const svg = app.renderMappingSvg(sampleMapping);
  assert.ok(svg.startsWith("<svg "), "SVG should start with <svg");
  assert.ok(svg.endsWith("</svg>"), "SVG should end with </svg>");
  assert.ok(svg.includes('viewBox="0 0 510 300"'), "SVG must use viewBox 0 0 510 300");

  // 9 * 5 = 45 grid tiles
  const tileMatches = svg.match(/class="map-tile /g) || [];
  assert.equal(tileMatches.length, 45, `Expected 45 grid tiles, got ${tileMatches.length}`);

  assert.ok(svg.includes('class="map-wall-sensed"'), "Expected sensed wall element");
  assert.ok(svg.includes('class="map-wall-boundary"'), "Expected boundary wall element");
  assert.ok(svg.includes('class="map-exit-edge"'), "Expected exit edge element");
  assert.ok(svg.includes('class="map-origin"'), "Expected origin marker");
  assert.ok(svg.includes('class="map-robot"'), "Expected robot pose marker");
  assert.ok(svg.includes("rotate(-90)"), "Expected heading rotation on robot marker");
});

test("renderMappingSvg returns empty string for null/invalid input", () => {
  assert.equal(app.renderMappingSvg(null), "");
  assert.equal(app.renderMappingSvg(undefined), "");
});

if (process.exitCode) {
  process.exit(process.exitCode);
}
console.log(`All ${passed} frontend/map-view tests passed.`);
