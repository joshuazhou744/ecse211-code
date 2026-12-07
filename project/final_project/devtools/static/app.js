"use strict";

const POLL_INTERVAL_MS = 1000;
const MAP_SCRIPT = "scripts/map_street.py";
const COLLECTION_SCRIPT = "scripts/collect_street.py";
const SVG_WIDTH = 510;
const SVG_HEIGHT = 300;

function escapeXml(value) {
  return String(value ?? "")
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;")
    .replace(/'/g, "&apos;");
}

function formatElapsed(seconds) {
  const total = Math.max(0, Math.floor(Number(seconds) || 0));
  const mins = String(Math.floor(total / 60)).padStart(2, "0");
  const secs = String(total % 60).padStart(2, "0");
  return `${mins}:${secs}`;
}

function formatNumber(value, digits = 1) {
  const num = Number(value);
  return Number.isFinite(num) ? num.toFixed(digits) : "0.0";
}

function normalizeBounds(bounds) {
  const minX = Number.isFinite(Number(bounds?.min_x)) ? Number(bounds.min_x) : -1;
  const maxX = Number.isFinite(Number(bounds?.max_x)) ? Number(bounds.max_x) : 7;
  const minY = Number.isFinite(Number(bounds?.min_y)) ? Number(bounds.min_y) : -1;
  const maxY = Number.isFinite(Number(bounds?.max_y)) ? Number(bounds.max_y) : 3;
  return {
    min_x: Math.min(minX, maxX),
    max_x: Math.max(minX, maxX),
    min_y: Math.min(minY, maxY),
    max_y: Math.max(minY, maxY),
  };
}

function tileFillFor(tile) {
  if (!tile) {
    return "#13191c";
  }
  const kind = String(tile.kind || "").toLowerCase();
  if (kind === "exit") {
    return "#433622";
  }
  if (kind === "blocked") {
    return "#332022";
  }
  if (tile.visited || kind === "visited") {
    return "#2c4234";
  }
  if (kind === "street") {
    return "#223037";
  }
  return "#13191c";
}

function tileStrokeFor(tile) {
  if (!tile) {
    return "#1e272c";
  }
  const kind = String(tile.kind || "").toLowerCase();
  if (kind === "exit") {
    return "#f0b865";
  }
  if (tile.visited || kind === "visited") {
    return "#50784d";
  }
  if (kind === "street") {
    return "#2d3f48";
  }
  return "#1e272c";
}

function wallLineCoords(sx, sy, size, side) {
  const s = String(side || "").toUpperCase();
  if (s === "N" || s === "NORTH") {
    return [sx, sy, sx + size, sy];
  }
  if (s === "S" || s === "SOUTH") {
    return [sx, sy + size, sx + size, sy + size];
  }
  if (s === "E" || s === "EAST") {
    return [sx + size, sy, sx + size, sy + size];
  }
  if (s === "W" || s === "WEST") {
    return [sx, sy, sx, sy + size];
  }
  return null;
}

/**
 * Pure SVG renderer for street mapping results.
 * Renders a 9x5 tile grid (x in [-1..7], y in [-1..3]) inside viewBox="0 0 510 300".
 */
function renderMappingSvg(mapping) {
  if (!mapping || typeof mapping !== "object") {
    return "";
  }

  const bounds = normalizeBounds(mapping.bounds);
  const cols = bounds.max_x - bounds.min_x + 1;
  const rows = bounds.max_y - bounds.min_y + 1;
  const tileSize = Math.max(12, Math.floor(Math.min(432 / cols, 236 / rows)));
  const gridW = cols * tileSize;
  const gridH = rows * tileSize;
  const offsetX = Math.round((SVG_WIDTH - gridW) / 2) + 8;
  const offsetY = Math.round((SVG_HEIGHT - 28 - gridH) / 2);

  const screenX = (x) => offsetX + (x - bounds.min_x) * tileSize;
  const screenY = (y) => offsetY + (bounds.max_y - y) * tileSize;

  const tileIndex = new Map();
  if (Array.isArray(mapping.tiles)) {
    for (const tile of mapping.tiles) {
      if (tile && Number.isFinite(Number(tile.x)) && Number.isFinite(Number(tile.y))) {
        tileIndex.set(`${Number(tile.x)},${Number(tile.y)}`, tile);
      }
    }
  }

  const parts = [];
  parts.push(
    `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${SVG_WIDTH} ${SVG_HEIGHT}" role="img" aria-label="Street mapping grid">`
  );
  parts.push(`<rect x="0" y="0" width="${SVG_WIDTH}" height="${SVG_HEIGHT}" rx="8" fill="#101416"/>`);

  // Grid tiles
  parts.push(`<g class="map-tiles">`);
  for (let y = bounds.max_y; y >= bounds.min_y; y -= 1) {
    for (let x = bounds.min_x; x <= bounds.max_x; x += 1) {
      const tile = tileIndex.get(`${x},${y}`) || null;
      const sx = screenX(x);
      const sy = screenY(y);
      const fill = tileFillFor(tile);
      const stroke = tileStrokeFor(tile);
      const kind = tile ? escapeXml(tile.kind || (tile.visited ? "visited" : "unknown")) : "unknown";
      parts.push(
        `<rect class="map-tile map-tile-${kind}" data-x="${x}" data-y="${y}" x="${sx}" y="${sy}" width="${tileSize}" height="${tileSize}" fill="${fill}" stroke="${stroke}" stroke-width="1"/>`
      );
    }
  }
  parts.push(`</g>`);

  // Outer dashed boundary frame
  parts.push(
    `<rect class="map-grid-boundary" x="${offsetX}" y="${offsetY}" width="${gridW}" height="${gridH}" fill="none" stroke="#5b6d75" stroke-width="1.5" stroke-dasharray="5 4"/>`
  );

  // Exits overlay
  if (Array.isArray(mapping.exits) && mapping.exits.length > 0) {
    parts.push(`<g class="map-exits">`);
    for (const exit of mapping.exits) {
      if (!exit || !Number.isFinite(Number(exit.x)) || !Number.isFinite(Number(exit.y))) {
        continue;
      }
      const ex = Number(exit.x);
      const ey = Number(exit.y);
      const sx = screenX(ex);
      const sy = screenY(ey);
      const coords = wallLineCoords(sx, sy, tileSize, exit.side);
      if (coords) {
        parts.push(
          `<line class="map-exit-edge" x1="${coords[0]}" y1="${coords[1]}" x2="${coords[2]}" y2="${coords[3]}" stroke="#f0b865" stroke-width="4" stroke-linecap="round"/>`
        );
      } else {
        parts.push(
          `<rect class="map-exit-tile" x="${sx + 4}" y="${sy + 4}" width="${tileSize - 8}" height="${tileSize - 8}" rx="4" fill="none" stroke="#f0b865" stroke-width="2"/>`
        );
      }
    }
    parts.push(`</g>`);
  }

  // Walls: dashed boundary lines first, solid sensed walls on top
  if (Array.isArray(mapping.walls) && mapping.walls.length > 0) {
    const boundaryWalls = [];
    const sensedWalls = [];
    for (const wall of mapping.walls) {
      if (!wall || !Number.isFinite(Number(wall.x)) || !Number.isFinite(Number(wall.y))) {
        continue;
      }
      const sx = screenX(Number(wall.x));
      const sy = screenY(Number(wall.y));
      const coords = wallLineCoords(sx, sy, tileSize, wall.side);
      if (!coords) {
        continue;
      }
      if (wall.sensed === false) {
        boundaryWalls.push(coords);
      } else {
        sensedWalls.push(coords);
      }
    }

    if (boundaryWalls.length > 0) {
      parts.push(`<g class="map-walls-boundary">`);
      for (const [x1, y1, x2, y2] of boundaryWalls) {
        parts.push(
          `<line class="map-wall-boundary" x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="#5b6d75" stroke-width="2" stroke-dasharray="5 4"/>`
        );
      }
      parts.push(`</g>`);
    }

    if (sensedWalls.length > 0) {
      parts.push(`<g class="map-walls-sensed">`);
      for (const [x1, y1, x2, y2] of sensedWalls) {
        parts.push(
          `<line class="map-wall-sensed" x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="#e7ecef" stroke-width="3.5" stroke-linecap="round"/>`
        );
      }
      parts.push(`</g>`);
    }
  }

  if (Array.isArray(mapping.odometry_path)) {
    const points = mapping.odometry_path
      .filter((point) => point && Number.isFinite(point.x) && Number.isFinite(point.y))
      .map((point) => `${screenX(point.x) + tileSize / 2},${screenY(point.y) + tileSize / 2}`);
    if (points.length >= 2) {
      parts.push(`<polyline class="map-odometry-path" points="${points.join(" ")}" fill="none" stroke="#79d7ed" stroke-width="2.5" stroke-linecap="round" stroke-linejoin="round"/>`);
    }
  }

  // Origin marker
  if (
    mapping.origin &&
    Number.isFinite(Number(mapping.origin.x)) &&
    Number.isFinite(Number(mapping.origin.y))
  ) {
    const ox = screenX(Number(mapping.origin.x)) + tileSize / 2;
    const oy = screenY(Number(mapping.origin.y)) + tileSize / 2;
    parts.push(
      `<g class="map-origin">` +
        `<circle cx="${ox}" cy="${oy}" r="7" fill="none" stroke="#94a5ae" stroke-width="2"/>` +
        `<line x1="${ox - 4}" y1="${oy}" x2="${ox + 4}" y2="${oy}" stroke="#94a5ae" stroke-width="1.5"/>` +
        `<line x1="${ox}" y1="${oy - 4}" x2="${ox}" y2="${oy + 4}" stroke="#94a5ae" stroke-width="1.5"/>` +
        `</g>`
    );
  }

  // Robot pose marker with heading arrow
  if (
    mapping.pose &&
    Number.isFinite(Number(mapping.pose.x)) &&
    Number.isFinite(Number(mapping.pose.y))
  ) {
    const px = screenX(Number(mapping.pose.x)) + tileSize / 2;
    const py = screenY(Number(mapping.pose.y)) + tileSize / 2;
    const heading = Number.isFinite(Number(mapping.pose.heading))
      ? Number(mapping.pose.heading)
      : 0;
    const svgRotate = -heading;
    parts.push(
      `<g class="map-robot" transform="translate(${px} ${py}) rotate(${svgRotate})">` +
        `<circle cx="0" cy="0" r="10" fill="#b8ed87" stroke="#101416" stroke-width="2"/>` +
        `<polygon points="15,0 4,-6 6,0 4,6" fill="#b8ed87" stroke="#101416" stroke-width="1.2"/>` +
        `</g>`
    );
  }

  // Coordinate axis labels
  parts.push(
    `<g class="map-axes" fill="#6c7d86" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10">`
  );
  for (let x = bounds.min_x; x <= bounds.max_x; x += 1) {
    const lx = screenX(x) + tileSize / 2;
    const ly = offsetY + gridH + 16;
    parts.push(`<text x="${lx}" y="${ly}" text-anchor="middle">${x}</text>`);
  }
  for (let y = bounds.min_y; y <= bounds.max_y; y += 1) {
    const lx = offsetX - 10;
    const ly = screenY(y) + tileSize / 2 + 3;
    parts.push(`<text x="${lx}" y="${ly}" text-anchor="end">${y}</text>`);
  }
  parts.push(`</g>`);

  parts.push(`</svg>`);
  return parts.join("");
}

function normalizeOptionKind(opt) {
  if (!opt || typeof opt !== "object") {
    return "text";
  }
  if (opt.kind) {
    return String(opt.kind).toLowerCase();
  }
  if (Array.isArray(opt.choices) && opt.choices.length > 0) {
    return "choice";
  }
  const type = String(opt.type || "").toLowerCase();
  if (type === "bool" || type === "flag") {
    return "flag";
  }
  if (type === "int" || type === "float" || type === "number") {
    return "number";
  }
  return "text";
}

function optionFlagName(opt) {
  if (!opt || typeof opt !== "object") {
    return "";
  }
  if (opt.flag) {
    return String(opt.flag);
  }
  if (Array.isArray(opt.flags) && opt.flags.length > 0) {
    return String(opt.flags[0]);
  }
  if (opt.name) {
    return String(opt.name);
  }
  return "";
}

function optionValueCount(opt) {
  const raw = Number(opt?.count ?? opt?.nargs);
  if (Number.isInteger(raw) && raw >= 1 && raw <= 8) {
    return raw;
  }
  return 1;
}

if (typeof document !== "undefined") {
  const $ = (id) => document.getElementById(id);

  const tokenMeta = document.querySelector('meta[name="control-token"]');
  const CONTROL_TOKEN = tokenMeta ? tokenMeta.content : "";

  const uiState = {
    connected: false,
    lastState: null,
    scriptsKey: "",
    optionsKey: "",
    selectedScript: "",
    clearedLogCount: 0,
    lastLogText: "",
    localError: "",
    copyResetTimer: null,
    pollTimer: null,
  };

  function postApi(path, payload = {}) {
    return fetch(path, {
      method: "POST",
      headers: {
        "Content-Type": "application/json",
        "X-Control-Token": CONTROL_TOKEN,
      },
      body: JSON.stringify(payload),
    }).then(async (res) => {
      let data = null;
      try {
        data = await res.json();
      } catch (_err) {
        data = null;
      }
      if (!res.ok) {
        const msg = (data && (data.error || data.message)) || `Request failed (${res.status})`;
        throw new Error(msg);
      }
      return data;
    });
  }

  function getApi(path) {
    return fetch(path, {
      method: "GET",
      cache: "no-store",
    }).then(async (res) => {
      const data = await res.json();
      if (!res.ok) {
        throw new Error((data && data.error) || `Request failed (${res.status})`);
      }
      return data;
    });
  }

  function setConnectionState(stateName, label) {
    const pill = $("connection-pill");
    const text = $("connection-text");
    if (pill) {
      pill.dataset.state = stateName;
    }
    if (text) {
      text.textContent = label;
    }
  }

  function renderNotice(state) {
    const banner = $("notice-banner");
    const title = $("notice-title");
    const body = $("notice-body");
    if (!banner || !title || !body) {
      return;
    }

    if (uiState.localError) {
      banner.dataset.level = "error";
      title.textContent = "Error";
      body.textContent = uiState.localError;
      banner.classList.remove("hidden");
      return;
    }

    if (state && state.mapping_error) {
      banner.dataset.level = "error";
      title.textContent = "Mapping error";
      body.textContent = String(state.mapping_error);
      banner.classList.remove("hidden");
      return;
    }

    if (state && Array.isArray(state.missing_config) && state.missing_config.length > 0) {
      banner.dataset.level = "warn";
      title.textContent = "Missing config";
      body.textContent = `Uncalibrated values in config.py: ${state.missing_config.join(", ")}`;
      banner.classList.remove("hidden");
      return;
    }

    banner.classList.add("hidden");
  }

  function renderMode(state) {
    const badge = $("mode-badge");
    if (!badge || !state) {
      return;
    }
    const isDemo = Boolean(state.simulate);
    badge.dataset.mode = isDemo ? "demo" : "pi";
    badge.textContent = isDemo ? "DEMO" : "RASPBERRY PI";
  }

  function renderPose(state) {
    const pose = state && state.pose ? state.pose : { x: 0, y: 0, heading: 0 };
    const xEl = $("pose-x");
    const yEl = $("pose-y");
    const hEl = $("pose-heading");
    if (xEl) {
      xEl.textContent = `${formatNumber(pose.x, 1)} cm`;
    }
    if (yEl) {
      yEl.textContent = `${formatNumber(pose.y, 1)} cm`;
    }
    if (hEl) {
      hEl.textContent = `${formatNumber(pose.heading, 1)}\u00b0`;
    }
  }

  function renderScriptTimeoutVisibility() {
    const timeoutLabel = $("script-timeout");
    const mapCard = $("map-card");
    const isMapScript = uiState.selectedScript === MAP_SCRIPT;
    const showsCourseMap = isMapScript || uiState.selectedScript === COLLECTION_SCRIPT;
    if (timeoutLabel) {
      timeoutLabel.classList.toggle("hidden", isMapScript || uiState.selectedScript === COLLECTION_SCRIPT);
    }
    if (mapCard) {
      mapCard.classList.toggle("hidden", !showsCourseMap);
    }
  }

  function buildOptionControl(opt, index) {
    const wrapper = document.createElement("div");
    wrapper.className = "script-option";

    const flag = optionFlagName(opt);
    const kind = normalizeOptionKind(opt);
    const count = optionValueCount(opt);
    const defaultVal = opt.default;

    if (kind === "flag") {
      const label = document.createElement("label");
      label.className = "flag-option";

      const checkbox = document.createElement("input");
      checkbox.type = "checkbox";
      checkbox.dataset.flag = flag;
      checkbox.dataset.kind = "flag";
      checkbox.checked = Boolean(defaultVal);

      const text = document.createElement("span");
      text.className = "script-option-flag";
      text.textContent = opt.label || flag;

      label.appendChild(checkbox);
      label.appendChild(text);
      wrapper.appendChild(label);
    } else {
      const header = document.createElement("div");
      header.className = "script-option-header";

      const flagSpan = document.createElement("span");
      flagSpan.className = "script-option-flag";
      flagSpan.textContent = opt.label || flag;
      header.appendChild(flagSpan);
      wrapper.appendChild(header);

      const valuesDiv = document.createElement("div");
      valuesDiv.className = count > 1 ? "option-values multiple-values" : "option-values";

      for (let i = 0; i < count; i += 1) {
        let control;
        if (kind === "choice" && Array.isArray(opt.choices) && opt.choices.length > 0) {
          control = document.createElement("select");
          if (!opt.required) {
            const blank = document.createElement("option");
            blank.value = "";
            blank.textContent = "(default)";
            control.appendChild(blank);
          }
          for (const choice of opt.choices) {
            const optionEl = document.createElement("option");
            optionEl.value = String(choice);
            optionEl.textContent = String(choice);
            control.appendChild(optionEl);
          }
          if (defaultVal !== null && defaultVal !== undefined) {
            control.value = String(defaultVal);
          }
        } else {
          control = document.createElement("input");
          control.type = kind === "number" ? "number" : "text";
          if (kind === "number") {
            control.step = "any";
          }
          const metavar = Array.isArray(opt.metavar)
            ? opt.metavar[i] || opt.metavar[0]
            : opt.metavar;
          if (metavar) {
            control.placeholder = String(metavar);
          } else if (defaultVal !== null && defaultVal !== undefined) {
            control.placeholder = String(defaultVal);
          }
          if (Array.isArray(defaultVal) && defaultVal[i] !== undefined) {
            control.value = String(defaultVal[i]);
          } else if (count === 1 && defaultVal !== null && defaultVal !== undefined) {
            control.value = String(defaultVal);
          }
        }

        control.dataset.flag = flag;
        control.dataset.kind = kind;
        control.dataset.optionIndex = String(index);
        control.dataset.valueIndex = String(i);
        if (opt.required) {
          control.required = true;
        }
        valuesDiv.appendChild(control);
      }

      wrapper.appendChild(valuesDiv);
    }

    if (opt.help) {
      const help = document.createElement("p");
      help.className = "option-help";
      help.textContent = String(opt.help);
      wrapper.appendChild(help);
    }

    return wrapper;
  }

  function renderScriptOptions(state) {
    const container = $("script-options-container");
    if (!container) {
      return;
    }

    const script = uiState.selectedScript;
    const allOptions = (state && state.script_options) || {};
    const options = Array.isArray(allOptions[script]) ? allOptions[script] : [];
    const key = `${script}::${JSON.stringify(options)}`;
    if (key === uiState.optionsKey) {
      return;
    }
    uiState.optionsKey = key;
    container.innerHTML = "";

    if (options.length === 0) {
      return;
    }

    const requiredOpts = options.filter((o) => Boolean(o && o.required));
    const optionalOpts = options.filter((o) => !o || !o.required);

    if (requiredOpts.length > 0) {
      const fs = document.createElement("fieldset");
      fs.className = "script-options-group";
      const legend = document.createElement("legend");
      legend.textContent = "Required options";
      fs.appendChild(legend);
      requiredOpts.forEach((opt, idx) => fs.appendChild(buildOptionControl(opt, idx)));
      container.appendChild(fs);
    }

    if (optionalOpts.length > 0) {
      const fs = document.createElement("fieldset");
      fs.className = "script-options-group";
      const legend = document.createElement("legend");
      legend.textContent = "Optional parameters";
      fs.appendChild(legend);
      optionalOpts.forEach((opt, idx) =>
        fs.appendChild(buildOptionControl(opt, requiredOpts.length + idx))
      );
      container.appendChild(fs);
    }
  }

  function collectScriptArgv() {
    const container = $("script-options-container");
    if (!container) {
      return [];
    }
    const argv = [];
    const optionEls = container.querySelectorAll(".script-option");
    for (const optEl of optionEls) {
      const controls = Array.from(optEl.querySelectorAll("input, select"));
      if (controls.length === 0) {
        continue;
      }
      const first = controls[0];
      const flag = first.dataset.flag;
      const kind = first.dataset.kind;
      if (!flag) {
        continue;
      }
      if (kind === "flag") {
        if (first.checked) {
          argv.push(flag);
        }
        continue;
      }
      const values = controls.map((c) => c.value.trim()).filter((v) => v.length > 0);
      if (values.length === controls.length && values.length > 0) {
        argv.push(flag, ...values);
      }
    }
    return argv;
  }

  function renderScriptsDropdown(state) {
    const select = $("script-select");
    if (!select) {
      return;
    }
    const scripts = Array.isArray(state?.scripts) ? state.scripts : [];
    const key = JSON.stringify(scripts);
    if (key !== uiState.scriptsKey) {
      uiState.scriptsKey = key;
      const prev = select.value || uiState.selectedScript;
      select.innerHTML = "";
      if (scripts.length === 0) {
        const opt = document.createElement("option");
        opt.value = "";
        opt.textContent = "No scripts found";
        select.appendChild(opt);
        uiState.selectedScript = "";
      } else {
        for (const s of scripts) {
          const opt = document.createElement("option");
          opt.value = s;
          opt.textContent = s;
          select.appendChild(opt);
        }
        if (prev && scripts.includes(prev)) {
          select.value = prev;
        } else {
          select.value = scripts[0];
        }
        uiState.selectedScript = select.value;
      }
    }
    renderScriptTimeoutVisibility();
    renderScriptOptions(state);
  }

  function renderMapping(state) {
    const statusTag = $("map-status-tag");
    const summaryEl = $("map-summary");
    const emptyEl = $("map-empty");
    const svgHost = $("map-svg-host");
    if (!statusTag || !summaryEl || !emptyEl || !svgHost) {
      return;
    }

    const savedMapping = state && state.mapping ? state.mapping : null;
    const isCollectionTask = Boolean(
      state && String(state.task || "").startsWith(COLLECTION_SCRIPT)
    );
    const isCollectionRunning = isCollectionTask && Boolean(state.running);
    const mapping = savedMapping ? { ...savedMapping } : null;
    const isRunning = Boolean(state && state.mapping_running);
    const title = $("card-03-title");
    if (title) {
      title.textContent = uiState.selectedScript === COLLECTION_SCRIPT ? "Collection map" : "Mapping result";
    }

    if (!mapping) {
      statusTag.dataset.status = isRunning ? "running" : "idle";
      statusTag.textContent = isRunning ? "MAPPING…" : "NO MAP";
      summaryEl.textContent = isRunning
        ? "Exploring street grid…"
        : "Run scripts/map_street.py to explore and render the street grid.";
      emptyEl.classList.remove("hidden");
      svgHost.classList.add("hidden");
      svgHost.innerHTML = "";
      return;
    }

    const rawStatus = isCollectionRunning ? "running" :
      (isRunning ? "running" : String(mapping.status || "complete").toLowerCase());
    statusTag.dataset.status = rawStatus;
    statusTag.textContent = isCollectionRunning ? "COLLECTING" : rawStatus.toUpperCase();
    summaryEl.textContent = isCollectionRunning
      ? "Following the saved street path using wheel odometry; intake is running."
      : (mapping.summary ||
        `Scenario: ${mapping.scenario || "default"} (${mapping.mode || (state?.simulate ? "demo" : "hardware")})`);

    if (isCollectionTask && state.pose && Number.isFinite(Number(state.pose.x))
        && Number.isFinite(Number(state.pose.y))) {
      const tileCm = Number(mapping.tile_size_cm || mapping.map?.tile_size_cm || 30.48);
      mapping.pose = {
        x: Number(state.pose.x) / tileCm - 0.5,
        y: Number(state.pose.y) / tileCm - 0.5,
        heading: Number(state.pose.heading) || 0,
      };
    }

    const pathOnly = Array.isArray(mapping.odometry_path);
    for (const id of ["map-legend-street", "map-legend-wall", "map-legend-exit"]) {
      $(id)?.classList.toggle("hidden", pathOnly);
    }
    $("map-legend-path")?.classList.toggle("hidden", !pathOnly);
    svgHost.innerHTML = renderMappingSvg(mapping);
    emptyEl.classList.add("hidden");
    svgHost.classList.remove("hidden");
  }

  function renderTaskAndLogs(state) {
    const running = Boolean(state?.running);
    const exitCode = state?.exit;
    const stateEl = $("task-state");
    const nameEl = $("task-name");
    const elapsedEl = $("task-elapsed");
    const logViewer = $("log-viewer");

    let statusText = "IDLE";
    let statusKey = "idle";
    if (running) {
      statusText = "RUNNING";
      statusKey = "running";
    } else if (exitCode !== null && exitCode !== undefined && Number(exitCode) !== 0) {
      statusText = `FAILED (${exitCode})`;
      statusKey = "failed";
    }

    if (stateEl) {
      stateEl.dataset.state = statusKey;
      stateEl.textContent = statusText;
    }
    if (nameEl) {
      nameEl.textContent = state?.task || "No active task";
    }
    if (elapsedEl) {
      elapsedEl.textContent = formatElapsed(state?.elapsed);
    }

    // Disable start controls while a task is running
    const disableActions = running || !uiState.connected;
    document.querySelectorAll(".dpad-btn").forEach((btn) => {
      btn.disabled = disableActions;
    });
    const runBtn = $("run-script-btn");
    if (runBtn) {
      runBtn.disabled = disableActions || !uiState.selectedScript;
    }

    if (logViewer) {
      const logs = Array.isArray(state?.logs) ? state.logs : [];
      if (logs.length < uiState.clearedLogCount) {
        uiState.clearedLogCount = 0;
      }
      const visibleLines = logs.slice(uiState.clearedLogCount);
      const text = visibleLines.join("\n");
      if (text !== uiState.lastLogText) {
        const nearBottom =
          logViewer.scrollHeight - logViewer.scrollTop - logViewer.clientHeight < 36;
        logViewer.textContent = text;
        uiState.lastLogText = text;
        if (nearBottom) {
          logViewer.scrollTop = logViewer.scrollHeight;
        }
      }
    }
  }

  function applyState(state) {
    uiState.lastState = state;
    renderMode(state);
    renderPose(state);
    renderScriptsDropdown(state);
    renderMapping(state);
    renderTaskAndLogs(state);
    renderNotice(state);
  }

  async function pollOnce() {
    try {
      await postApi("/api/heartbeat", {});
      const state = await getApi("/api/state");
      uiState.connected = true;
      setConnectionState("connected", "Connected");
      applyState(state);
    } catch (err) {
      uiState.connected = false;
      setConnectionState("disconnected", "Disconnected");
      if (uiState.lastState) {
        renderTaskAndLogs(uiState.lastState);
      }
      renderNotice(uiState.lastState);
    }
  }

  async function triggerStop() {
    uiState.localError = "";
    try {
      await postApi("/api/stop", {});
      await pollOnce();
    } catch (err) {
      uiState.localError = err.message || "Failed to stop task";
      renderNotice(uiState.lastState);
    }
  }

  async function handleManualMove(direction) {
    uiState.localError = "";
    const distInput = $("distance-input");
    const turnInput = $("turn-input");
    const distance = Number(distInput?.value);
    const turn = Number(turnInput?.value);

    let payload;
    if (direction === "forward" || direction === "backward") {
      if (!Number.isFinite(distance) || distance < 0.5 || distance > 100) {
        uiState.localError = "Distance must be between 0.5 and 100 cm.";
        renderNotice(uiState.lastState);
        return;
      }
      payload = {
        action: "drive",
        value: direction === "forward" ? distance : -distance,
      };
    } else {
      if (!Number.isFinite(turn) || turn < 1 || turn > 180) {
        uiState.localError = "Turn angle must be between 1 and 180 degrees.";
        renderNotice(uiState.lastState);
        return;
      }
      payload = {
        action: "turn",
        value: direction === "left" ? turn : -turn,
      };
    }

    try {
      await postApi("/api/start", payload);
      await pollOnce();
    } catch (err) {
      uiState.localError = err.message || "Manual move failed";
      renderNotice(uiState.lastState);
    }
  }

  async function handleRunScript(event) {
    event.preventDefault();
    uiState.localError = "";
    const script = uiState.selectedScript;
    if (!script) {
      uiState.localError = "Select a script to run.";
      renderNotice(uiState.lastState);
      return;
    }

    const argv = collectScriptArgv();
    const extraArgs = ($("extra-args-input")?.value || "").trim();
    const timeoutVal = Number($("timeout-select")?.value) || 120;

    const payload = {
      action: "script",
      script,
      argv,
      args: extraArgs,
      timeout: Math.min(600, Math.max(1, timeoutVal)),
    };

    try {
      await postApi("/api/start", payload);
      await pollOnce();
    } catch (err) {
      uiState.localError = err.message || "Failed to start script";
      renderNotice(uiState.lastState);
    }
  }

  function handleClearLogs() {
    const logs = Array.isArray(uiState.lastState?.logs) ? uiState.lastState.logs : [];
    uiState.clearedLogCount = logs.length;
    uiState.lastLogText = "";
    const viewer = $("log-viewer");
    if (viewer) {
      viewer.textContent = "";
    }
  }

  async function handleCopyLogs() {
    const btn = $("copy-logs-btn");
    const viewer = $("log-viewer");
    const text = viewer ? viewer.textContent : "";
    try {
      if (navigator.clipboard && navigator.clipboard.writeText) {
        await navigator.clipboard.writeText(text);
      } else {
        const area = document.createElement("textarea");
        area.value = text;
        area.style.position = "fixed";
        area.style.opacity = "0";
        document.body.appendChild(area);
        area.select();
        document.execCommand("copy");
        document.body.removeChild(area);
      }
      if (btn) {
        btn.textContent = "Copied!";
        clearTimeout(uiState.copyResetTimer);
        uiState.copyResetTimer = setTimeout(() => {
          btn.textContent = "Copy logs";
        }, 2000);
      }
    } catch (err) {
      uiState.localError = "Could not copy logs to clipboard.";
      renderNotice(uiState.lastState);
    }
  }

  function handleSaveLogs() {
    const viewer = $("log-viewer");
    const text = viewer ? viewer.textContent : "";
    const blob = new Blob([text], { type: "text/plain;charset=utf-8" });
    const url = URL.createObjectURL(blob);
    const link = document.createElement("a");
    const stamp = new Date().toISOString().replace(/[:.]/g, "-");
    link.href = url;
    link.download = `ecse211-log-${stamp}.txt`;
    document.body.appendChild(link);
    link.click();
    document.body.removeChild(link);
    URL.revokeObjectURL(url);
  }

  function bindEvents() {
    const stopBtn = $("stop-btn");
    if (stopBtn) {
      stopBtn.addEventListener("click", triggerStop);
    }

    document.addEventListener("keydown", (event) => {
      if (event.key === "Escape") {
        event.preventDefault();
        triggerStop();
      }
    });

    document.querySelectorAll(".dpad-btn").forEach((btn) => {
      btn.addEventListener("click", () => handleManualMove(btn.dataset.move));
    });

    const scriptSelect = $("script-select");
    if (scriptSelect) {
      scriptSelect.addEventListener("change", () => {
        uiState.selectedScript = scriptSelect.value;
        uiState.optionsKey = "";
        renderScriptTimeoutVisibility();
        renderScriptOptions(uiState.lastState);
        if (uiState.lastState) {
          renderTaskAndLogs(uiState.lastState);
        }
      });
    }

    const refreshBtn = $("refresh-scripts-btn");
    if (refreshBtn) {
      refreshBtn.addEventListener("click", () => {
        uiState.scriptsKey = "";
        uiState.optionsKey = "";
        pollOnce();
      });
    }

    const scriptForm = $("script-form");
    if (scriptForm) {
      scriptForm.addEventListener("submit", handleRunScript);
    }

    const clearBtn = $("clear-logs-btn");
    if (clearBtn) {
      clearBtn.addEventListener("click", handleClearLogs);
    }

    const copyBtn = $("copy-logs-btn");
    if (copyBtn) {
      copyBtn.addEventListener("click", handleCopyLogs);
    }

    const saveBtn = $("save-logs-btn");
    if (saveBtn) {
      saveBtn.addEventListener("click", handleSaveLogs);
    }

  }

  function init() {
    bindEvents();
    pollOnce();
    uiState.pollTimer = setInterval(pollOnce, POLL_INTERVAL_MS);
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", init);
  } else {
    init();
  }
}

if (typeof module !== "undefined" && module.exports) {
  module.exports = {
    MAP_SCRIPT,
    SVG_WIDTH,
    SVG_HEIGHT,
    formatElapsed,
    normalizeBounds,
    renderMappingSvg,
  };
}
