// python/lsfm_analyzer/web/geometry.ts
function distanceSquared(lines, from, x, y) {
  const startX = lines[from];
  const startY = lines[from + 1];
  const alongX = lines[from + 2] - startX;
  const alongY = lines[from + 3] - startY;
  const size = alongX * alongX + alongY * alongY;
  const share = size > 0 ? Math.min(1, Math.max(0, ((x - startX) * alongX + (y - startY) * alongY) / size)) : 0;
  const awayX = startX + share * alongX - x;
  const awayY = startY + share * alongY - y;
  return awayX * awayX + awayY * awayY;
}
function sameRow(first, second, line) {
  const row = first.subarray(6 * line, 6 * line + 6);
  return row.every((value, index) => Object.is(value, second[6 * line + index]));
}
function sameNumbers(first, second) {
  if (first.length !== second.length) {
    return false;
  }
  for (let at = 0; at < first.length; at++) {
    if (!Object.is(first[at], second[at])) {
      return false;
    }
  }
  return true;
}
function nearestLine(lines, x, y, reach) {
  let best = -1;
  let squared = reach * reach;
  for (let from = 0; from < lines.length; from += 6) {
    const away = distanceSquared(lines, from, x, y);
    if (away <= squared) {
      best = from / 6;
      squared = away;
    }
  }
  return best;
}

// python/lsfm_analyzer/web/theme.ts
var STAGE = "#15181e";
var PLOT = {
  grid: "rgba(128, 138, 157, 0.3)",
  axis: "rgba(128, 138, 157, 0.8)",
  text: "#747e90",
  curve: "#3b82f6",
  band: "rgba(59, 130, 246, 0.2)",
  second: "#e5484d"
};
var THEME_STYLE = `
  :host {
    --_bg: var(--lsfm-bg, light-dark(#ffffff, #1b1f27));
    --_panel: var(--lsfm-panel, light-dark(#f6f7f9, #222732));
    --_sunken: var(--lsfm-sunken, light-dark(#eaecf0, #12151c));
    --_control: var(--lsfm-control, light-dark(#ffffff, #2b3240));
    --_hover: var(--lsfm-hover, light-dark(#eaecf0, #394253));
    --_line: var(--lsfm-border, light-dark(#e2e5ea, #323947));
    --_edge: var(--lsfm-control-border, light-dark(#cbd1da, #465064));
    --_text: var(--lsfm-text, light-dark(#1a1f29, #e6e9ef));
    --_muted: var(--lsfm-muted, light-dark(#5b6472, #a0aabb));
    --_accent: var(--lsfm-accent, light-dark(#2563eb, #2f6fed));
    --_accent-strong: var(--lsfm-accent-strong, light-dark(#1d4ed8, #4a84f5));
    --_danger: var(--lsfm-danger, light-dark(#b42318, #ff8a80));
    --_selected: var(--lsfm-selected, light-dark(#fbe4fb, #4b2352));
    --_radius: var(--lsfm-radius, 6px);
    --_font: var(--lsfm-font, 13px system-ui, -apple-system, "Segoe UI", Roboto, sans-serif);
    accent-color: var(--_accent);
    color-scheme: var(--lsfm-color-scheme, light dark);
  }
  * { scrollbar-width: thin; scrollbar-color: var(--_edge) transparent; }

  button, input::file-selector-button {
    padding: 3px 10px;
    font: inherit;
    color: var(--_text);
    background: var(--_control);
    border: 1px solid var(--_edge);
    border-radius: var(--_radius);
    cursor: pointer;
  }
  input::file-selector-button { margin-right: 8px; }
  button:hover:not(:disabled), input::file-selector-button:hover {
    background: var(--_hover);
  }
  button:disabled { opacity: 0.45; cursor: default; }
  button.primary {
    font-weight: 600;
    color: #fff;
    background: var(--_accent);
    border-color: var(--_accent);
  }
  button.primary:hover:not(:disabled) {
    background: var(--_accent-strong);
    border-color: var(--_accent-strong);
  }

  input[type="number"], input[type="text"], select, textarea {
    font: inherit;
    color: var(--_text);
    background-color: var(--_bg);
    border: 1px solid var(--_edge);
    border-radius: var(--_radius);
  }
  input[type="number"], input[type="text"] { padding: 3px 4px 3px 6px; }
  select {
    appearance: none;
    padding: 3px 22px 3px 8px;
    background-image:
      linear-gradient(45deg, transparent 50%, var(--_muted) 50%),
      linear-gradient(135deg, var(--_muted) 50%, transparent 50%);
    background-position: calc(100% - 11px) 55%, calc(100% - 7px) 55%;
    background-size: 4px 4px;
    background-repeat: no-repeat;
    text-overflow: ellipsis;
    cursor: pointer;
  }
  select:disabled, input:disabled { opacity: 0.5; cursor: default; }
  input[type="file"] { color: var(--_muted); }
  input[type="checkbox"] { width: 14px; height: 14px; }
  :is(button, input, select, textarea, summary):focus-visible {
    outline: 2px solid var(--_accent);
    outline-offset: 1px;
  }

  fieldset {
    min-width: 0;
    margin: 0;
    padding: 6px 0 2px;
    border: 0;
    border-top: 1px solid var(--_line);
  }
  legend {
    padding: 0 8px 0 0;
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.06em;
    text-transform: uppercase;
    color: var(--_muted);
  }
  details {
    margin: 0 0 4px;
    padding: 0 10px;
    background: var(--_bg);
    border: 1px solid var(--_line);
    border-radius: var(--_radius);
  }
  details[open] { padding-bottom: 6px; }
  summary { padding: 5px 0; font-weight: 600; cursor: pointer; }

  .tabs {
    display: flex;
    gap: 2px;
    padding: 2px;
    background: var(--_sunken);
    border-radius: calc(var(--_radius) + 2px);
  }
  .tabs button {
    flex: 1;
    padding: 3px 0;
    color: var(--_muted);
    background: transparent;
    border: 0;
  }
  .tabs button:hover:not(:disabled) { color: var(--_text); background: transparent; }
  .tabs button[aria-selected="true"] {
    font-weight: 600;
    color: var(--_text);
    background: var(--_control);
    box-shadow: 0 1px 2px rgba(16, 24, 40, 0.16);
  }
`;

// python/lsfm_analyzer/web/notice.ts
var DRAWING = {
  lost: "The browser has taken this view's drawing context away. Point at the view to draw it again.",
  refused: "The browser gives this view no drawing context. Close other views or reload the page, then point at the view.",
  unsupported: "This browser offers no WebGL2, which this view needs."
};
var Notice = class {
  box = null;
  /** Say `text` over `canvas`, in the element that holds it. */
  show(canvas, text) {
    const holder = canvas.parentElement;
    if (holder === null) {
      return;
    }
    if (this.box === null) {
      this.box = document.createElement("div");
      this.box.dataset.testid = "drawing-notice";
      this.box.setAttribute("role", "status");
      this.box.style.cssText = `position: absolute; inset: 0; display: flex; align-items: center; justify-content: center; padding: 16px; text-align: center; background: ${STAGE}; color: #e6e9ef; pointer-events: none;`;
    }
    this.box.textContent = text;
    holder.append(this.box);
  }
  hide() {
    this.box?.remove();
  }
};

// python/lsfm_analyzer/web/canvas.ts
function stageColor() {
  const channel = (at) => parseInt(STAGE.slice(at, at + 2), 16) / 255;
  return [channel(1), channel(3), channel(5)];
}
var GRID_SPACING = 50;
var PICK_DISTANCE = 6;
var GRAB_DISTANCE = 8;
var COLOR_MAPS = ["auto", "gray", "jet", "hot", "cold", "hues"];
var DISPLAY = {
  image: true,
  colors: false,
  smooth: false,
  map: "auto",
  arrowColor: "#00e659",
  lines: true,
  normals: false,
  marks: false,
  color: "#ffb000",
  length: 10,
  grid: false,
  /** Whether the grid lies behind the image and reaches over the whole view. */
  behind: false
};
var IMAGE_VERTEX = `#version 300 es
uniform vec4 rect;
uniform vec2 canvas;
out vec2 uv;
void main() {
  uv = vec2(gl_VertexID & 1, gl_VertexID >> 1);
  vec2 p = (rect.xy + uv * rect.zw) / canvas;
  gl_Position = vec4(p.x * 2.0 - 1.0, 1.0 - p.y * 2.0, 0.0, 1.0);
}`;
var IMAGE_FRAGMENT = `#version 300 es
precision highp float;
uniform sampler2D pixels;
// a number of COLOR_MAPS, or 0 for the texture's own colors
uniform int map;
in vec2 uv;
out vec4 color;
vec3 ramp(float v) {
  return clamp(3.0 * v - vec3(0.0, 1.0, 2.0), 0.0, 1.0);
}
void main() {
  vec3 own = texture(pixels, uv).rgb;
  float v = own.r;
  vec3 shown = own;
  if (map == 1) {
    shown = vec3(v);
  } else if (map == 2) {
    shown = clamp(1.5 - abs(4.0 * v - vec3(3.0, 2.0, 1.0)), 0.0, 1.0);
  } else if (map == 3) {
    shown = ramp(v);
  } else if (map == 4) {
    shown = ramp(v).bgr;
  } else if (map == 5) {
    // round the circle of hues, for a layer of angles
    shown = clamp(abs(mod(6.0 * v + vec3(0.0, 4.0, 2.0), 6.0) - 3.0) - 1.0, 0.0, 1.0);
  }
  color = vec4(shown, 1.0);
}`;
var LINE_VERTEX = `#version 300 es
uniform vec3 view;
uniform vec2 canvas;
uniform float halfWidth;
uniform float reach;
layout(location = 0) in vec4 ends;
layout(location = 1) in vec2 normal;
// lines of one buffer are drawn in two inks: each call draws the lines of one
// group, and without a group per line all are of the first
layout(location = 2) in float group;
uniform float only;
void main() {
  vec2 first = ends.xy;
  vec2 second = ends.zw;
  // with a reach, the line's normal of that length from its middle instead
  if (reach > 0.0) {
    first = (ends.xy + ends.zw) * 0.5;
    second = first + reach * normal;
  }
  vec2 a = (first + 0.5) * view.x + view.yz;
  vec2 b = (second + 0.5) * view.x + view.yz;
  float size = length(b - a);
  vec2 along = size > 0.0 ? (b - a) / size : vec2(1.0, 0.0);
  vec2 across = vec2(-along.y, along.x);
  vec2 p = (gl_VertexID >> 1) == 0 ? a - along * halfWidth : b + along * halfWidth;
  p += across * ((gl_VertexID & 1) == 0 ? -halfWidth : halfWidth);
  p /= canvas;
  gl_Position = group == only
    ? vec4(p.x * 2.0 - 1.0, 1.0 - p.y * 2.0, 0.0, 1.0)
    : vec4(2.0, 2.0, 2.0, 1.0); // outside, so not drawn
}`;
var MARK_VERTEX = `#version 300 es
uniform vec3 view;
uniform vec2 canvas;
uniform float size;
uniform bool head;
layout(location = 0) in vec4 ends;
void main() {
  vec2 a = (ends.xy + 0.5) * view.x + view.yz;
  vec2 b = (ends.zw + 0.5) * view.x + view.yz;
  vec2 p;
  if (head) {
    float far = length(b - a);
    vec2 along = far > 0.0 ? (b - a) / far : vec2(1.0, 0.0);
    vec2 across = vec2(-along.y, along.x);
    p = gl_VertexID == 0
      ? b
      : b - along * 2.0 * size + across * (gl_VertexID == 1 ? size : -size);
  } else {
    p = a + size * (2.0 * vec2(gl_VertexID & 1, gl_VertexID >> 1) - 1.0);
  }
  p /= canvas;
  gl_Position = vec4(p.x * 2.0 - 1.0, 1.0 - p.y * 2.0, 0.0, 1.0);
}`;
var ARROW_VERTEX = `#version 300 es
uniform vec3 view;
uniform vec2 canvas;
layout(location = 0) in vec4 ends;
void main() {
  vec2 a = (ends.xy + 0.5) * view.x + view.yz;
  vec2 b = (ends.zw + 0.5) * view.x + view.yz;
  vec2 p = gl_VertexID == 0 ? a : b;
  if (gl_VertexID == 3 || gl_VertexID == 5) {
    float turn = gl_VertexID == 3 ? 0.4 : -0.4;
    mat2 turned = mat2(cos(turn), sin(turn), -sin(turn), cos(turn));
    p = b + turned * (a - b) * 0.25;
  }
  p /= canvas;
  gl_Position = vec4(p.x * 2.0 - 1.0, 1.0 - p.y * 2.0, 0.0, 1.0);
}`;
var LINE_FRAGMENT = `#version 300 es
precision highp float;
uniform vec4 ink;
out vec4 color;
void main() {
  color = ink;
}`;
var MAX_SCALE = 64;
var ZOOM_MARGIN = 8;
function gridStep(scale) {
  for (let power = 1; ; power *= 10) {
    for (const digit of [1, 2, 5]) {
      if (digit * power * scale >= GRID_SPACING) {
        return digit * power;
      }
    }
  }
}
var TRUTH_INK = [77 / 255, 163 / 255, 1];
var MATCHED_INK = [47 / 255, 220 / 255, 90 / 255];
var UNMATCHED_INK = [1, 82 / 255, 82 / 255];
var MISSED_INK = [1, 240 / 255, 60 / 255];
var ARROWS = { cell: 8, threshold: 10, scaled: true };
var Canvas = class {
  constructor(element) {
    this.element = element;
    try {
      this.initialize();
    } catch (error) {
      this.notice.show(element, DRAWING.unsupported);
      throw error;
    }
    this.watch();
  }
  element;
  gl;
  imageProgram;
  lineProgram;
  texture;
  segments;
  lineLayout;
  noLayout;
  view = { scale: 1, left: 0, top: 0 };
  /** Whether the image is fitted and follows the canvas's size. */
  fitted = true;
  /** Whether the next image is another one, to be fitted. */
  another = false;
  width = 0;
  height = 0;
  /** Whether the image shown is a layer, which "auto" draws in colors. */
  layer = false;
  /** The image in its colors, drawn for the image where that is asked for. */
  colors = null;
  colorTexture;
  count = 0;
  scheduled = false;
  selected = -1;
  image = null;
  markProgram;
  grid;
  gridLayout;
  display = { ...DISPLAY };
  markLayout;
  /** The lines as they are: x1, y1, x2, y2 and the normal of each. */
  lines = new Float32Array();
  /** Where the selected line is drawn instead, or null. */
  moved = null;
  handles;
  handleLayout;
  /** The lines as they were before the last step, where they are shown. */
  before;
  beforeLayout;
  beforeCount = 0;
  arrowProgram;
  arrows;
  arrowLayout;
  arrowCount = 0;
  cross;
  crossLayout;
  crossShown = false;
  truth;
  truthLayout;
  truthCount = 0;
  truthGroups;
  lineGroups;
  /** Whether the lines, and the truth lines, have a group each. */
  grouped = false;
  missed = false;
  /** The chosen truth line, and its partners among the lines. */
  halo;
  haloLayout;
  haloCount = 0;
  partners;
  partnerLayout;
  partnerCount = 0;
  alone = false;
  /** What other parts of the view draw over the lines, by their names. */
  extraParts = /* @__PURE__ */ new Map();
  /** The same in the context's buffers. */
  extras = /* @__PURE__ */ new Map();
  press = null;
  /**
   * Called with the image position of a click, the reach of a click and whether
   * the click was on the selected line.
   */
  clicked = () => {
  };
  /** The end points of the selected line as it is shown, if it may be dragged. */
  grabbable = () => null;
  /** Called when a drag of the selected line begins. */
  dragStarted = () => {
  };
  /** Called with the end points a line has been dragged to. */
  dragged = () => {
  };
  /** Called with the pixel under the pointer, null where there is none. */
  hovered = () => {
  };
  /** Told of the view of each frame, all in the canvas's own pixels. */
  drawn = () => {
  };
  disposed = false;
  /** Says why nothing is drawn, while there is no context to draw with. */
  notice = new Notice();
  /** When the last lost context was replaced by a new element. */
  replaced = -Infinity;
  /** What is on the canvas besides what the fields above hold, to be drawn anew. */
  beforeEnds = null;
  arrowEnds = null;
  markEnds = null;
  overlay = null;
  sizes = new ResizeObserver(() => this.resize());
  sights = new IntersectionObserver((entries) => {
    if (entries.some((entry) => entry.isIntersecting)) {
      this.recover(false);
    }
  });
  /** Make the context's programs and buffers, which a lost context loses. */
  initialize() {
    const element = this.element;
    const gl = element.getContext("webgl2", { antialias: true });
    if (gl === null) {
      throw new Error("this browser offers no WebGL2");
    }
    this.gl = gl;
    this.imageProgram = this.program(IMAGE_VERTEX, IMAGE_FRAGMENT);
    this.lineProgram = this.program(LINE_VERTEX, LINE_FRAGMENT);
    this.markProgram = this.program(MARK_VERTEX, LINE_FRAGMENT);
    this.texture = gl.createTexture();
    this.colorTexture = gl.createTexture();
    this.segments = gl.createBuffer();
    this.noLayout = gl.createVertexArray();
    this.lineLayout = gl.createVertexArray();
    gl.bindVertexArray(this.lineLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 24, 0);
    gl.vertexAttribDivisor(0, 1);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 2, gl.FLOAT, false, 24, 16);
    gl.vertexAttribDivisor(1, 1);
    this.markLayout = gl.createVertexArray();
    gl.bindVertexArray(this.markLayout);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribDivisor(0, 1);
    this.handles = gl.createBuffer();
    this.handleLayout = gl.createVertexArray();
    gl.bindVertexArray(this.handleLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.handles);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.before = gl.createBuffer();
    this.beforeLayout = gl.createVertexArray();
    gl.bindVertexArray(this.beforeLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.before);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.arrowProgram = this.program(ARROW_VERTEX, LINE_FRAGMENT);
    this.arrows = gl.createBuffer();
    this.arrowLayout = gl.createVertexArray();
    gl.bindVertexArray(this.arrowLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.arrows);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.grid = gl.createBuffer();
    this.gridLayout = gl.createVertexArray();
    gl.bindVertexArray(this.gridLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.grid);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.cross = gl.createBuffer();
    this.crossLayout = gl.createVertexArray();
    gl.bindVertexArray(this.crossLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.cross);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.truth = gl.createBuffer();
    this.truthLayout = gl.createVertexArray();
    gl.bindVertexArray(this.truthLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.truth);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.truthGroups = gl.createBuffer();
    this.lineGroups = gl.createBuffer();
    for (const [layout, groups] of [
      [this.truthLayout, this.truthGroups],
      [this.lineLayout, this.lineGroups]
    ]) {
      gl.bindVertexArray(layout);
      gl.bindBuffer(gl.ARRAY_BUFFER, groups);
      gl.vertexAttribPointer(2, 1, gl.UNSIGNED_BYTE, false, 1, 0);
      gl.vertexAttribDivisor(2, 1);
    }
    this.halo = gl.createBuffer();
    this.haloLayout = gl.createVertexArray();
    this.partners = gl.createBuffer();
    this.partnerLayout = gl.createVertexArray();
    for (const [layout, ends] of [
      [this.haloLayout, this.halo],
      [this.partnerLayout, this.partners]
    ]) {
      gl.bindVertexArray(layout);
      gl.bindBuffer(gl.ARRAY_BUFFER, ends);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
      gl.vertexAttribDivisor(0, 1);
    }
  }
  /** Follow the element: its size, its visibility, the pointer and its context. */
  watch() {
    const element = this.element;
    this.sizes.observe(element);
    this.sights.observe(element);
    this.listen();
    element.addEventListener("pointerenter", () => this.recover(true));
    element.addEventListener("webglcontextlost", (event) => {
      event.preventDefault();
      this.scheduled = false;
      element.dataset.lost = "true";
      setTimeout(() => {
        this.recover(false);
        if (!this.disposed && element === this.element && this.gl.isContextLost()) {
          this.notice.show(this.element, DRAWING.lost);
        }
      }, 500);
    });
    element.addEventListener("webglcontextrestored", () => {
      if (element === this.element && !this.disposed) {
        this.initialize();
        this.restoreContent();
      }
    });
  }
  /**
   * Replace an element whose context stays lost, as that of a browser which has
   * given too many out. Without a person asking, that is done at most every ten
   * seconds, so that views which take each other's context do not loop.
   */
  recover(asked) {
    const hidden = this.element.getClientRects().length === 0;
    if (this.disposed || hidden || !this.gl.isContextLost()) {
      return;
    }
    const now = performance.now();
    if (!asked && now - this.replaced < 1e4) {
      return;
    }
    this.replaced = now;
    const fresh = this.element.cloneNode();
    delete fresh.dataset.lost;
    this.sizes.disconnect();
    this.sights.disconnect();
    this.element.replaceWith(fresh);
    this.element = fresh;
    this.press = null;
    this.watch();
    try {
      this.initialize();
    } catch {
      this.element.dataset.lost = "true";
      this.notice.show(this.element, DRAWING.refused);
      return;
    }
    this.restoreContent();
  }
  /** Hand a new context what was on the canvas. */
  restoreContent() {
    delete this.element.dataset.lost;
    this.notice.hide();
    const { image, lines, selected, moved } = this;
    const view = this.view;
    this.image = null;
    if (image !== null) {
      this.setImage(image, this.element.dataset.shown ?? "image");
    }
    this.setColors(this.colors);
    this.setLines(Float64Array.from(lines));
    this.setBefore(this.beforeEnds);
    this.setArrows(this.arrowEnds);
    this.setMark(this.markEnds);
    this.setOverlay(this.overlay);
    this.extras.clear();
    for (const [name, parts] of this.extraParts) {
      this.setExtra(name, parts);
    }
    this.moved = moved;
    this.selected = selected;
    this.view = view;
    this.resize();
  }
  program(vertex, fragment) {
    const gl = this.gl;
    const program = gl.createProgram();
    for (const [type, source] of [
      [gl.VERTEX_SHADER, vertex],
      [gl.FRAGMENT_SHADER, fragment]
    ]) {
      const shader = gl.createShader(type);
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      gl.attachShader(program, shader);
    }
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
      throw new Error(`the shaders do not link: ${gl.getProgramInfoLog(program)}`);
    }
    return program;
  }
  /**
   * Show another image. One of another size is fitted into the canvas.
   *
   * @param image - The gray values.
   * @param name - What it is: "image", shown in gray, or a layer's name,
   *   shown in colors.
   */
  setImage(image, name) {
    this.element.dataset.shown = name;
    if (image === this.image) {
      return;
    }
    this.image = image;
    const { width, height } = image;
    this.upload(this.texture, image.pixels, width, height, 1);
    this.layer = name !== "image";
    if (this.another || width !== this.width || height !== this.height) {
      this.another = false;
      this.width = width;
      this.height = height;
      this.fit();
    }
  }
  /** Draw segments over the lines under a name, or with null take them away. */
  setExtra(name, parts) {
    const gl = this.gl;
    for (const { layout, buffer } of this.extras.get(name) ?? []) {
      gl.deleteVertexArray(layout);
      gl.deleteBuffer(buffer);
    }
    const made = (parts ?? []).map(({ ends, ink, halfWidth }) => {
      const layout = gl.createVertexArray();
      const buffer = gl.createBuffer();
      gl.bindVertexArray(layout);
      gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
      gl.bufferData(gl.ARRAY_BUFFER, ends, gl.STATIC_DRAW);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
      gl.vertexAttribDivisor(0, 1);
      return { layout, buffer, count: ends.length / 4, ink, halfWidth };
    });
    const key = `extra${name[0].toUpperCase()}${name.slice(1)}`;
    if (parts === null || parts.length === 0) {
      this.extraParts.delete(name);
      this.extras.delete(name);
      delete this.element.dataset[key];
    } else {
      this.extraParts.set(name, parts);
      this.extras.set(name, made);
      this.element.dataset[key] = String(made.reduce((sum, { count }) => sum + count, 0));
    }
    this.redraw();
  }
  /**
   * Hand over the image in its colors, or with null none. It is drawn in the
   * image's place where `colors` of the display asks for it.
   */
  setColors(colors) {
    this.colors = colors;
    if (colors === null) {
      delete this.element.dataset.colored;
    } else {
      this.upload(this.colorTexture, colors.pixels, colors.width, colors.height, 3);
      this.element.dataset.colored = "true";
    }
    this.redraw();
  }
  /** Fill a texture, thinned out where it is larger than a texture can be. */
  upload(texture, pixels, width, height, channels) {
    const gl = this.gl;
    const limit = gl.getParameter(gl.MAX_TEXTURE_SIZE);
    const step = Math.ceil(Math.max(width, height) / limit);
    if (step > 1) {
      const thinned = new Uint8Array(
        channels * Math.ceil(width / step) * Math.ceil(height / step)
      );
      let next = 0;
      for (let y = 0; y < height; y += step) {
        for (let x = 0; x < width; x += step) {
          for (let channel = 0; channel < channels; channel++) {
            thinned[next++] = pixels[channels * (y * width + x) + channel];
          }
        }
      }
      pixels = thinned;
    }
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage2D(
      gl.TEXTURE_2D,
      0,
      channels === 1 ? gl.R8 : gl.RGB8,
      Math.ceil(width / step),
      Math.ceil(height / step),
      0,
      channels === 1 ? gl.RED : gl.RGB,
      gl.UNSIGNED_BYTE,
      pixels
    );
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
  }
  /** Give the graphics context back, of which a browser has only so many. */
  dispose() {
    this.disposed = true;
    this.notice.hide();
    this.sizes.disconnect();
    this.sights.disconnect();
    this.gl.getExtension("WEBGL_lose_context")?.loseContext();
  }
  /** Fit the next image shown, whatever its size. */
  loaded() {
    this.another = true;
  }
  /**
   * Show other lines. None of them is marked then, and a drag goes on until
   * `select` marks another line than the dragged one.
   *
   * @param lines - x1, y1, x2, y2 and the normal of each line.
   */
  setLines(lines) {
    const gl = this.gl;
    this.lines = new Float32Array(lines);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
    gl.bufferData(gl.ARRAY_BUFFER, this.lines, gl.DYNAMIC_DRAW);
    this.count = lines.length / 6;
    this.group(this.lineLayout, this.lineGroups, null);
    this.grouped = false;
    delete this.element.dataset.matched;
    this.selected = -1;
    this.moved = null;
    this.update();
  }
  /**
   * Show the lines as they were before, under the current ones.
   *
   * @param ends - x1, y1, x2, y2 of each line, or null to show none.
   */
  setBefore(ends) {
    this.beforeEnds = ends;
    if (ends === null) {
      this.beforeCount = 0;
      delete this.element.dataset.before;
    } else {
      const gl = this.gl;
      gl.bindBuffer(gl.ARRAY_BUFFER, this.before);
      gl.bufferData(gl.ARRAY_BUFFER, ends, gl.STATIC_DRAW);
      this.beforeCount = ends.length / 4;
      this.element.dataset.before = String(this.beforeCount);
    }
    this.redraw();
  }
  /**
   * Show arrows over the image, under the lines.
   *
   * @param ends - x1, y1, x2, y2 of each arrow, from tail to tip, or null to
   *   show none.
   */
  setArrows(ends) {
    this.arrowEnds = ends;
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.arrows);
    gl.bufferData(gl.ARRAY_BUFFER, ends ?? new Float32Array(), gl.STATIC_DRAW);
    this.arrowCount = ends === null ? 0 : ends.length / 4;
    if (ends === null) {
      delete this.element.dataset.arrows;
    } else {
      this.element.dataset.arrows = String(this.arrowCount);
    }
    this.redraw();
  }
  /**
   * Mark a place with a line over everything, or with null nothing.
   *
   * @param ends - x1, y1, x2, y2.
   */
  setMark(ends) {
    this.markEnds = ends;
    this.crossShown = ends !== null;
    if (ends === null) {
      delete this.element.dataset.mark;
    } else {
      const gl = this.gl;
      gl.bindBuffer(gl.ARRAY_BUFFER, this.cross);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(ends), gl.DYNAMIC_DRAW);
      this.element.dataset.mark = ends.join();
    }
    this.redraw();
  }
  /**
   * Draw the ground truth over the image, under the lines, or with null none.
   * It is uploaded here, so that a frame costs one call however much it is.
   */
  setOverlay(overlay) {
    this.overlay = overlay;
    const gl = this.gl;
    this.truthCount = overlay === null ? 0 : overlay.truth.length / 4;
    this.missed = !!overlay?.missed;
    this.grouped = overlay?.unmatched?.length === this.count;
    this.group(this.truthLayout, this.truthGroups, overlay?.missed ?? null);
    const unmatched = this.grouped ? overlay.unmatched : null;
    this.group(this.lineLayout, this.lineGroups, unmatched);
    delete this.element.dataset.truth;
    delete this.element.dataset.matched;
    this.highlight(overlay);
    if (overlay !== null) {
      gl.bindBuffer(gl.ARRAY_BUFFER, this.truth);
      gl.bufferData(gl.ARRAY_BUFFER, overlay.truth, gl.STATIC_DRAW);
      this.element.dataset.truth = String(this.truthCount);
      if (overlay.missed && unmatched) {
        const matched = (groups) => groups.reduce((sum, group) => sum - group, groups.length);
        this.element.dataset.matched = `${matched(unmatched)},${matched(overlay.missed)}`;
      }
    }
    this.redraw();
  }
  /** Upload the chosen truth line and its partners. */
  highlight(overlay) {
    const gl = this.gl;
    const chosen = overlay?.chosen ?? null;
    this.alone = overlay?.alone ?? false;
    this.haloCount = chosen === null ? 0 : 1;
    this.partnerCount = chosen === null ? 0 : chosen.partners.length;
    delete this.element.dataset.highlight;
    delete this.element.dataset.alone;
    if (this.alone) {
      this.element.dataset.alone = "true";
    }
    if (chosen === null) {
      return;
    }
    const at = 4 * chosen.truth;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.halo);
    gl.bufferData(gl.ARRAY_BUFFER, overlay.truth.slice(at, at + 4), gl.STATIC_DRAW);
    const ends = new Float32Array(4 * chosen.partners.length);
    chosen.partners.forEach((line, place2) => {
      ends.set(this.lines.subarray(6 * line, 6 * line + 4), 4 * place2);
    });
    gl.bindBuffer(gl.ARRAY_BUFFER, this.partners);
    gl.bufferData(gl.ARRAY_BUFFER, ends, gl.STATIC_DRAW);
    this.element.dataset.highlight = `${chosen.truth}:${chosen.partners.join()}`;
  }
  /** Draw lines of one of the buffers of ends in one ink. */
  drawEnds(layout, count, ink, halfWidth) {
    const gl = this.gl;
    const uniform = (name) => gl.getUniformLocation(this.lineProgram, name);
    if (count > 0) {
      gl.bindVertexArray(layout);
      gl.uniform1f(uniform("halfWidth"), halfWidth * window.devicePixelRatio);
      gl.uniform4f(uniform("ink"), ...ink, 1);
      gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, count);
    }
  }
  /** State what the lines' colors come from, or with null that they have none. */
  coloredBy(from) {
    if (from === null) {
      delete this.element.dataset.colors;
    } else {
      this.element.dataset.colors = from;
    }
  }
  /** Give each instance of a layout its group, or with null none. */
  group(layout, buffer, groups) {
    const gl = this.gl;
    gl.bindVertexArray(layout);
    if (groups === null) {
      gl.disableVertexAttribArray(2);
    } else {
      gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
      gl.bufferData(gl.ARRAY_BUFFER, groups, gl.STATIC_DRAW);
      gl.enableVertexAttribArray(2);
    }
  }
  /**
   * Draw the lines of the bound layout: all in one ink, or those of each group
   * in its own.
   *
   * @param reach - As the shader takes it: 0 for the lines themselves.
   */
  drawGroups(inks, count, reach = 0) {
    const gl = this.gl;
    const uniform = (name) => gl.getUniformLocation(this.lineProgram, name);
    gl.uniform1f(uniform("reach"), reach);
    inks.forEach((ink, group) => {
      gl.uniform1f(uniform("only"), group);
      gl.uniform4f(uniform("ink"), ...ink, 1);
      gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, count);
    });
    gl.uniform1f(uniform("only"), 0);
    gl.uniform1f(uniform("reach"), 0);
  }
  /** Mark a line, or none with -1. */
  select(line) {
    if (line !== this.selected) {
      this.restore();
      this.moved = null;
    }
    this.selected = line;
    if (this.press?.grab && this.press.grab.line !== line) {
      this.press = null;
    }
    this.element.dataset.selected = String(line);
    this.update();
  }
  /** Change how the lines are drawn. */
  show(display) {
    this.display = display;
    this.redraw();
  }
  /**
   * Draw the selected line elsewhere, or with null where it is.
   *
   * @param line - x1, y1, x2, y2 and, where known, the normal there.
   */
  place(line) {
    this.moved = line;
    this.update();
  }
  /** Put the selected line back into the buffer. */
  restore() {
    if (this.selected >= 0 && this.selected < this.count) {
      const gl = this.gl;
      const own = this.lines.subarray(6 * this.selected, 6 * this.selected + 6);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
      gl.bufferSubData(gl.ARRAY_BUFFER, 24 * this.selected, own);
    }
  }
  /** Bring the selected line and its handles to where they are shown. */
  update() {
    const elsewhere = this.press?.dragged ?? this.moved;
    delete this.element.dataset.moved;
    if (this.selected >= 0 && this.selected < this.count) {
      const gl = this.gl;
      const own = this.lines.subarray(6 * this.selected, 6 * this.selected + 6);
      let shown = own;
      if (elsewhere !== null) {
        this.element.dataset.moved = elsewhere.slice(0, 4).join();
        shown = elsewhereRow(elsewhere, own);
      }
      gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
      gl.bufferSubData(gl.ARRAY_BUFFER, 24 * this.selected, shown);
      const [x1, y1, x2, y2] = shown;
      gl.bindBuffer(gl.ARRAY_BUFFER, this.handles);
      gl.bufferData(
        gl.ARRAY_BUFFER,
        new Float32Array([x1, y1, x1, y1, x2, y2, x2, y2]),
        gl.DYNAMIC_DRAW
      );
    }
    this.redraw();
  }
  /** What of the selected line a place on the canvas takes hold of. */
  grab(x, y) {
    const ends = this.selected < 0 ? null : this.grabbable();
    if (ends === null) {
      return null;
    }
    const { scale, left, top } = this.view;
    const [x1, y1, x2, y2] = [0, 1, 2, 3].map(
      (at) => (at % 2 === 0 ? left : top) + (ends[at] + 0.5) * scale
    );
    const toStart = Math.hypot(x - x1, y - y1);
    const toEnd = Math.hypot(x - x2, y - y2);
    if (Math.min(toStart, toEnd) <= GRAB_DISTANCE) {
      return { line: this.selected, part: toStart <= toEnd ? "start" : "end", ends };
    }
    const near = distanceSquared([x1, y1, x2, y2], 0, x, y) <= PICK_DISTANCE ** 2;
    return near ? { line: this.selected, part: "line", ends } : null;
  }
  /** Pan to an image position if it lies outside the canvas. */
  reveal(x, y) {
    const { scale, left, top } = this.view;
    const { clientWidth, clientHeight } = this.element;
    const atX = left + (x + 0.5) * scale;
    const atY = top + (y + 0.5) * scale;
    if (atX < 0 || atY < 0 || atX > clientWidth || atY > clientHeight) {
      this.fitted = false;
      this.setView({
        scale,
        left: left + clientWidth / 2 - atX,
        top: top + clientHeight / 2 - atY
      });
    }
  }
  /** Zoom to a line, x1, y1, x2, y2, with a margin around it. */
  zoomTo(ends) {
    const { clientWidth, clientHeight } = this.element;
    if (this.width === 0 || clientWidth === 0 || clientHeight === 0) {
      return;
    }
    const [x1, y1, x2, y2] = [ends[0], ends[1], ends[2], ends[3]];
    const scale = Math.min(
      MAX_SCALE,
      clientWidth / (Math.abs(x2 - x1) + 2 * ZOOM_MARGIN),
      clientHeight / (Math.abs(y2 - y1) + 2 * ZOOM_MARGIN)
    );
    this.fitted = false;
    this.setView({
      scale,
      left: clientWidth / 2 - ((x1 + x2) / 2 + 0.5) * scale,
      top: clientHeight / 2 - ((y1 + y2) / 2 + 0.5) * scale
    });
  }
  /** Fit the whole image into the canvas. */
  fit() {
    this.fitted = true;
    const { clientWidth, clientHeight } = this.element;
    if (this.width === 0 || clientWidth === 0 || clientHeight === 0) {
      return;
    }
    const scale = Math.min(clientWidth / this.width, clientHeight / this.height);
    this.setView({
      scale,
      left: (clientWidth - this.width * scale) / 2,
      top: (clientHeight - this.height * scale) / 2
    });
  }
  setView(view) {
    this.view = view;
    this.element.dataset.view = `${view.scale},${view.left},${view.top}`;
    this.redraw();
  }
  resize() {
    const ratio = window.devicePixelRatio;
    this.element.width = Math.round(this.element.clientWidth * ratio);
    this.element.height = Math.round(this.element.clientHeight * ratio);
    if (this.fitted) {
      this.fit();
    }
    this.draw();
  }
  listen() {
    const element = this.element;
    const at = (event) => {
      const box = element.getBoundingClientRect();
      return [event.clientX - box.left, event.clientY - box.top];
    };
    element.addEventListener(
      "wheel",
      (event) => {
        event.preventDefault();
        if (this.width === 0) {
          return;
        }
        const [x, y] = at(event);
        const { scale, left, top } = this.view;
        const unit = event.deltaMode === WheelEvent.DOM_DELTA_LINE ? 30 : 1;
        const smallest = Math.min(
          element.clientWidth / this.width,
          element.clientHeight / this.height,
          1
        );
        const next = Math.min(
          MAX_SCALE,
          Math.max(smallest / 4, scale * Math.exp(-event.deltaY * unit * 15e-4))
        );
        this.fitted = false;
        this.setView({
          scale: next,
          left: x - (x - left) * next / scale,
          top: y - (y - top) * next / scale
        });
      },
      { passive: false }
    );
    const inImage = (x, y) => {
      const { scale, left, top } = this.view;
      return [(x - left) / scale - 0.5, (y - top) / scale - 0.5];
    };
    element.addEventListener("pointerdown", (event) => {
      if (event.button !== 0) {
        return;
      }
      element.setPointerCapture(event.pointerId);
      const [x, y] = at(event);
      this.press = {
        x,
        y,
        panned: [x, y],
        moved: false,
        grab: this.grab(x, y),
        from: inImage(x, y),
        dragged: null
      };
    });
    const hover = (x, y) => {
      const { scale, left, top } = this.view;
      const column = Math.floor((x - left) / scale);
      const row = Math.floor((y - top) / scale);
      const inside = column >= 0 && row >= 0 && column < this.width && row < this.height;
      this.hovered(inside ? { x: column, y: row } : null);
    };
    element.addEventListener("pointerleave", () => this.hovered(null));
    element.addEventListener("pointermove", (event) => {
      const [x, y] = at(event);
      hover(x, y);
      const press = this.press;
      if (press === null) {
        const part = this.grab(x, y)?.part;
        element.style.cursor = part === void 0 ? "" : part === "line" ? "move" : "grab";
        return;
      }
      const started = !press.moved;
      press.moved ||= Math.hypot(x - press.x, y - press.y) > 3;
      if (!press.moved) {
        return;
      }
      if (press.grab !== null) {
        if (started) {
          this.dragStarted();
        }
        const [toX, toY] = inImage(x, y);
        const [acrossX, acrossY] = [toX - press.from[0], toY - press.from[1]];
        const { part, ends } = press.grab;
        const first = part === "end" ? 0 : 1;
        const second = part === "start" ? 0 : 1;
        press.dragged = [
          ends[0] + first * acrossX,
          ends[1] + first * acrossY,
          ends[2] + second * acrossX,
          ends[3] + second * acrossY
        ];
        this.update();
        return;
      }
      this.fitted = false;
      const { scale, left, top } = this.view;
      const [fromX, fromY] = press.panned;
      press.panned = [x, y];
      this.setView({ scale, left: left + x - fromX, top: top + y - fromY });
    });
    element.addEventListener("pointerup", (event) => {
      const press = this.press;
      this.press = null;
      if (press === null) {
        return;
      }
      if (press.dragged !== null) {
        this.dragged(this.selected, press.dragged);
      } else if (!press.moved) {
        const [x, y] = inImage(...at(event));
        const reach = PICK_DISTANCE / this.view.scale;
        this.clicked(x, y, reach, press.grab !== null);
      }
    });
    element.addEventListener("pointercancel", () => {
      this.press = null;
      this.update();
    });
  }
  /** Draw once before the next frame, however often this is called. */
  redraw() {
    if (!this.scheduled) {
      this.scheduled = true;
      requestAnimationFrame(() => {
        if (this.scheduled) {
          this.draw();
        }
      });
    }
  }
  /** Mark the start and the end of every line. */
  drawMarks(ink, scale, left, top, ratio) {
    const gl = this.gl;
    const program = this.markProgram;
    const uniform = (name) => gl.getUniformLocation(program, name);
    const [red, green, blue] = ink;
    gl.useProgram(program);
    gl.uniform3f(uniform("view"), scale, left, top);
    gl.uniform2f(uniform("canvas"), this.element.width, this.element.height);
    gl.uniform4f(uniform("ink"), red, green, blue, 1);
    gl.uniform1i(uniform("head"), 0);
    gl.uniform1f(uniform("size"), 3 * ratio);
    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, this.count);
    gl.uniform1i(uniform("head"), 1);
    gl.uniform1f(uniform("size"), 4 * ratio);
    gl.drawArraysInstanced(gl.TRIANGLES, 0, 3, this.count);
    gl.useProgram(this.lineProgram);
  }
  /**
   * Draw the grid at round image coordinates: lines 1, 2 or 5 times a power of
   * ten pixels apart, those in view. Over the image they end at its edges;
   * behind it they reach over the whole view.
   */
  drawGrid(scale, left, top, ratio) {
    if (!this.display.grid) {
      delete this.element.dataset.grid;
      return;
    }
    const behind = this.display.behind;
    const gl = this.gl;
    const step = gridStep(this.view.scale);
    this.element.dataset.grid = String(step);
    const ends = [];
    const across = (size, start, room, add) => {
      const inView = Math.ceil((-start / scale - 0.5) / step);
      const first = behind ? inView : Math.max(0, inView);
      const last = (room - start) / scale - 0.5;
      const end = behind ? last : Math.min(size - 1, last);
      for (let at = first * step; at <= end; at += step) {
        add(at);
      }
    };
    const span = (size, start, room) => behind ? [-start / scale - 0.5, (room - start) / scale - 0.5] : [-0.5, size - 0.5];
    const [above, below] = span(this.height, top, this.element.height);
    const [before, after] = span(this.width, left, this.element.width);
    across(this.width, left, this.element.width, (x) => ends.push(x, above, x, below));
    across(this.height, top, this.element.height, (y) => ends.push(before, y, after, y));
    gl.bindBuffer(gl.ARRAY_BUFFER, this.grid);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(ends), gl.STREAM_DRAW);
    const program = this.lineProgram;
    const uniform = (name) => gl.getUniformLocation(program, name);
    gl.useProgram(program);
    gl.bindVertexArray(this.gridLayout);
    gl.uniform3f(uniform("view"), scale, left, top);
    gl.uniform2f(uniform("canvas"), this.element.width, this.element.height);
    gl.uniform1f(uniform("halfWidth"), 0.5 * ratio);
    gl.uniform1f(uniform("reach"), 0);
    gl.uniform4f(uniform("ink"), 0.45, 0.75, 1, 0.7);
    gl.enable(gl.BLEND);
    gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ZERO, gl.ONE);
    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, ends.length / 4);
    gl.disable(gl.BLEND);
  }
  /** Draw now. */
  draw() {
    this.scheduled = false;
    const gl = this.gl;
    const ratio = window.devicePixelRatio;
    const { width, height } = this.element;
    const scale = this.view.scale * ratio;
    const left = this.view.left * ratio;
    const top = this.view.top * ratio;
    this.drawn(scale, left, top, width, height);
    gl.viewport(0, 0, width, height);
    gl.clearColor(...stageColor(), 1);
    gl.clear(gl.COLOR_BUFFER_BIT);
    if (this.width === 0) {
      return;
    }
    const uniform = (program, name) => gl.getUniformLocation(program, name);
    const colored = this.display.colors && !this.layer && this.colors?.width === this.width && this.colors.height === this.height;
    const map = this.display.map === "auto" && this.layer ? "jet" : this.display.map;
    gl.useProgram(this.imageProgram);
    gl.bindVertexArray(this.noLayout);
    gl.bindTexture(gl.TEXTURE_2D, colored ? this.colorTexture : this.texture);
    const filter = this.display.smooth ? gl.LINEAR : gl.NEAREST;
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, filter);
    gl.uniform4f(
      uniform(this.imageProgram, "rect"),
      left,
      top,
      this.width * scale,
      this.height * scale
    );
    gl.uniform2f(uniform(this.imageProgram, "canvas"), width, height);
    gl.uniform1i(
      uniform(this.imageProgram, "map"),
      colored ? 0 : Math.max(1, COLOR_MAPS.indexOf(map))
    );
    if (this.display.behind) {
      this.drawGrid(scale, left, top, ratio);
      gl.useProgram(this.imageProgram);
      gl.bindVertexArray(this.noLayout);
    }
    if (this.display.image) {
      gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    }
    if (!this.display.behind) {
      this.drawGrid(scale, left, top, ratio);
    }
    if (this.arrowCount > 0) {
      gl.useProgram(this.arrowProgram);
      gl.bindVertexArray(this.arrowLayout);
      gl.uniform3f(uniform(this.arrowProgram, "view"), scale, left, top);
      gl.uniform2f(uniform(this.arrowProgram, "canvas"), width, height);
      gl.uniform4f(uniform(this.arrowProgram, "ink"), ...inkOf(this.display.arrowColor), 1);
      gl.drawArraysInstanced(gl.LINES, 0, 6, this.arrowCount);
    }
    const { lines, normals, marks, color, length } = this.display;
    const ink = inkOf(color);
    const [red, green, blue] = ink;
    gl.useProgram(this.lineProgram);
    gl.uniform3f(uniform(this.lineProgram, "view"), scale, left, top);
    gl.uniform2f(uniform(this.lineProgram, "canvas"), width, height);
    gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 0.75 * ratio);
    gl.uniform1f(uniform(this.lineProgram, "reach"), 0);
    const truthInks = this.missed ? [TRUTH_INK, MISSED_INK] : [TRUTH_INK];
    if (this.truthCount > 0 && !this.alone) {
      gl.bindVertexArray(this.truthLayout);
      gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 2.25 * ratio);
      this.drawGroups(truthInks, this.truthCount);
    }
    this.drawEnds(this.haloLayout, this.haloCount, [1, 1, 1], 4.5);
    this.drawEnds(this.haloLayout, this.haloCount, TRUTH_INK, 2.25);
    gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 0.75 * ratio);
    if (this.beforeCount > 0 && !this.alone) {
      gl.bindVertexArray(this.beforeLayout);
      gl.uniform4f(uniform(this.lineProgram, "ink"), 0, 0.8, 1, 1);
      gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, this.beforeCount);
    }
    if (lines && this.count > 0) {
      gl.bindVertexArray(this.lineLayout);
      const inks = this.grouped ? [MATCHED_INK, UNMATCHED_INK] : [[red, green, blue]];
      if (!this.alone) {
        if (normals) {
          this.drawGroups(inks, this.count, length);
        }
        this.drawGroups(inks, this.count);
        if (marks) {
          this.drawMarks(ink, scale, left, top, ratio);
        }
      }
      this.drawEnds(this.partnerLayout, this.partnerCount, MATCHED_INK, 2);
      if (this.selected >= 0) {
        gl.bindVertexArray(this.markLayout);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
        gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 24, 24 * this.selected);
        gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 2 * ratio);
        gl.uniform4f(uniform(this.lineProgram, "ink"), 1, 0, 1, 1);
        gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, 1);
        gl.bindVertexArray(this.handleLayout);
        gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 5 * ratio);
        gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, 2);
        gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 2.5 * ratio);
        gl.uniform4f(uniform(this.lineProgram, "ink"), 1, 1, 1, 1);
        gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, 2);
      }
    }
    for (const part of [...this.extras.values()].flat()) {
      this.drawEnds(part.layout, part.count, part.ink, part.halfWidth);
    }
    if (this.crossShown) {
      gl.bindVertexArray(this.crossLayout);
      gl.uniform1f(uniform(this.lineProgram, "halfWidth"), ratio);
      gl.uniform4f(uniform(this.lineProgram, "ink"), 1, 0.2, 0.2, 1);
      gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, 1);
    }
  }
};
function inkOf(color) {
  const [red, green, blue] = [1, 3, 5].map(
    (at) => parseInt(color.slice(at, at + 2), 16) / 255
  );
  return [red, green, blue];
}
function elsewhereRow(elsewhere, own) {
  const [x1, y1, x2, y2] = elsewhere;
  let [, , , , normalX, normalY] = elsewhere;
  if (normalY === void 0) {
    const far = Math.hypot(x2 - x1, y2 - y1) || 1;
    [normalX, normalY] = [(y1 - y2) / far, (x2 - x1) / far];
    if (normalX * own[4] + normalY * own[5] < 0) {
      [normalX, normalY] = [-normalX, -normalY];
    }
  }
  return new Float32Array([x1, y1, x2, y2, normalX, normalY]);
}
function grayOf(reply, index) {
  const [height, width] = reply.header.arrays[index].shape;
  return { pixels: new Uint8Array(reply.buffers[index]), width, height };
}
function sameGray(first, second) {
  return first !== null && first.width === second.width && first.height === second.height && first.pixels.every((value, index) => value === second.pixels[index]);
}
function endsOf(lines) {
  const ends = new Float32Array(lines.length / 6 * 4);
  for (let from = 0, to = 0; from < lines.length; from += 6, to += 4) {
    ends[to] = lines[from];
    ends[to + 1] = lines[from + 1];
    ends[to + 2] = lines[from + 2];
    ends[to + 3] = lines[from + 3];
  }
  return ends;
}

// resources/help/arrows.md
var arrows_default = "## Gradient arrows\n\nThe arrows show the gradient of the image: the direction in which it brightens, and how strongly. An edge runs at right angles to them.\n\nThe image is cut into blocks, and each block with enough gradient has one arrow, from the darker to the brighter side. Blocks of 5 to 10 pixels give an overview, blocks of 1 to 3 pixels the detail. Raise the threshold to hide noise.\n\n## Reading phase arrows\n\nA detector with a quadrature filter also gives the phase of each pixel. A phase arrow that points right marks a step edge, one that points down or up marks a line. Phase with direction first turns each pixel's phase by its gradient direction.\n";

// resources/help/image-properties.md
var image_properties_default = "## The image's properties\n\nFour properties of the image are measured, each from 0 to 1.\n\n| Property | How it is measured |\n|----------|--------------------|\n| contrast | standard deviation of the gray values |\n| noise | median absolute value of the Laplacian |\n| edge density | share of pixels with a strong gradient |\n| dynamic range | spread from the 5th to the 95th percentile |\n\nThey suggest a profile for the image. An image like most photos gets 50 on every slider and factors of 1, and only unusual properties move them. More noise lowers detail and precision and raises gap tolerance, min length and the noise factor. Many edges lower gap tolerance and raise min length, a wide dynamic range raises precision, and the contrast moves the contrast factor.\n";

// resources/help/inspector.md
var inspector_default = "## What it compares\n\nThe inspector shows which lines are wrong and why. Unlike the scores, which pair each line with one partner at most, one truth line may have several matching lines here, and one line may match several truth lines.\n\nA line matches a truth line when it passes every check that is switched on:\n\n| Check | Default | Passes when |\n|-------|---------|-------------|\n| distance | 1.5 px | both end points lie that close to the infinite truth line |\n| angle | 4 degrees | the orientations differ no more, whichever way the two point |\n| error | 1.0 | the error value is that small |\n\nThe error value is the mean distance of the line to the infinite truth line. A truth line without a match was missed.\n";

// resources/help/join-lines.md
var join_lines_default = "## What it does\n\nDetectors often split one edge into several short pieces. Joining merges pieces that lie nearly on one line.\n\n## When two lines are joined\n\nAll of these have to hold:\n\n```\nend distance: the nearest two ends\n    A =====●    ●===== B\n\nangle error: the angle between A and B\n\ndistance error: how far B's middle lies beside A\n    A ===================\n                  |\n            B =====\n\nparallel error: the gap along A\n    A =====   gap   ===== B\n```\n\nWith the gradient switched on, a pair whose gap is larger than the parallel error is still joined if the gradient along the connection is strong enough on average. The end distance, angle and distance checks still apply.\n\nThe pairs are merged over and over until none is left.\n\n## The joined line\n\n```\nconnecting the outermost ends\n  before:   A ●════●         ●════● B\n  after:    M ●════════════════════●\n\naveraging the two\n  before:   A ●════●\n                     ●════● B\n  after:      M ●═══════════●\n```\n";

// resources/help/line-profile.md
var line_profile_default = "## Reading the profile\n\nThe profile shows the values across the selected line, a few pixels to each side of it. On the gradient magnitude it tells how well the line sits on an edge.\n\n```\n  values\n    │        /\\\n    │       /  \\       a narrow peak at 0:\n    │  ____/    \\____  the line is on the edge\n    └─────────────────  offset across the line\n     -range   0   +range\n```\n\n- A sharp peak at 0 confirms a well placed edge.\n- A broad or shifted peak means the line is a little off.\n- A flat or ragged profile suggests a false or weak line.\n- Two peaks point to a neighboring edge.\n\nOne curve is the mean over the whole line, and the band is one standard deviation around it. A second, red curve can show the cross-section at one position along the line. Where it differs much from the mean, the edge changes along the line, fading or crossing another one.\n";

// resources/help/optimize-position.md
var optimize_position_default = "## What it does\n\nOptimizing moves a detected line to where its edge is strongest, to a fraction of a pixel. It searches over two degrees of freedom, a shift along the normal and a rotation about the center, for the position with the highest mean gradient magnitude along the line.\n\n```\n  detected line    o=================o\n  search           shift it and turn it\n  best position  o=================o\n                 (highest mean gradient)\n```\n\nA larger range lets a line that sits far off reach the true edge, but also lets it jump to a neighboring one. After a good run, the peak of the line's profile is sharper and lies at 0.\n";

// resources/help/presets.md
var presets_default = "The presets of a detector were tuned on photos with every line marked.\n\n| Preset | Tuned for | What you get |\n|--------|-----------|--------------|\n| fast | precision, with at least half the recall of balanced | clean results, few false lines |\n| balanced | F1, with at most 400 lines per photo of 640 x 480 pixels | the best compromise of finding lines and not inventing them |\n| accurate | recall, with at least three quarters of the precision of balanced | most lines, among them short and false ones |\n\nA preset is a starting point. Change one parameter at a time to see its effect.\n";

// resources/help/profile-sliders.md
var profile_sliders_default = "## Sliders and factors\n\nA profile sets a detector's main parameters from four values and two factors, so that you need not know the parameters behind them. All four sliders run from 0 to 100. At 50, a detector has its `balanced` preset.\n\n| Slider | Higher means |\n|--------|--------------|\n| detail | more segments, including fine features |\n| gap tolerance | wider gaps in edge chains are bridged |\n| min length | shorter segments are dropped |\n| precision | lines follow the edge pixels more closely |\n\n| Factor | Meaning |\n|--------|---------|\n| contrast factor | multiplies thresholds that depend on contrast; below 1 for a faint image |\n| noise factor | multiplies thresholds that depend on noise; above 1 for a noisy image |\n\nTo fine-tune, raise detail if fine features are missing and gap tolerance if edges come apart, and lower min length if short lines are dropped.\n";

// resources/help/quality-surface.md
var quality_surface_default = "## Reading the surface\n\nThe surface draws the mean gradient magnitude along a line for every shift and rotation of it, around where it is. Optimizing the position climbs this surface.\n\n```\n  gradient\n    │        /\\        the peak is the\n    │       /  \\       best position\n    │  ____/    \\____\n    └─────────────────  shift, and rotation\n                        on the second axis\n```\n\n- One sharp peak near the line's position: the line is well placed.\n- A flat surface: a weak edge, nothing to follow.\n- A ridge: the position is well defined one way and vague the other.\n- Several peaks: nearby edges compete. Narrow the range.\n- A peak at the border: widen the range.\n";

// resources/help/scores.md
var scores_default = "## How lines are matched\n\nThe scores measure the detected lines against ground truth, lines marked by hand or drawn with the image. Each detected line is paired with at most one truth line, the nearest pair first. The distance of a pair is the mean distance of their end points, taken in the better of the two orders, and a pair counts where it is at most the match threshold.\n\n| Score | Meaning |\n|-------|---------|\n| precision | share of detected lines that have a partner |\n| recall | share of truth lines that were found |\n| F1 | the harmonic mean of the two |\n| sAP | the mean F1 at 5, 10 and 15 pixels, whatever the threshold |\n\nThe counts are true positives, false positives (lines without a partner) and false negatives (missed truth lines).\n";

// resources/help/significance.md
var significance_default = "## What it does\n\nThe filter removes lines that noise would give as well. Each line gets the number of false alarms (NFA): how many lines as good are expected in an image of pure noise. The value used is `-log10(NFA)`, so higher is more significant.\n\n| Value | Expected false alarms |\n|-------|-----------------------|\n| -1 | 10, very likely noise |\n| 0 | 1, borderline |\n| 1 | 0.1, significant |\n| 2 | 0.01, very significant |\n\n## What is measured\n\n- By contrast: the smallest gradient magnitude along the line. A line with one faint spot counts as faint, and its value also depends on the other lines, which set how many tries there were.\n- By orientation: how many pixels along the line have a gradient square to it, within an angle tolerance.\n";

// python/lsfm_analyzer/web/guides/arrows.md
var arrows_default2 = "# Arrows\n\n<!-- help:include ../../../../resources/help/arrows.md -->\n\n| Value | Meaning |\n|-------|---------|\n| `source` | what the arrows show, see below |\n| `cell` | width of a block in pixels; larger gives fewer, coarser arrows |\n| `threshold` | mean magnitude, or mean energy, a block needs to have an arrow |\n| `scaled` | arrow length follows that mean |\n\n`color` changes the drawing alone.\n\n## Phase arrows\n\nA detector with a quadrature filter, such as `LsdEL QFSt Odd`, gives the phase.\nChoose it as `source`, as `phase` or `phase + direction`, and detect. An arrow is\nthe block's mean phase, weighted by the energy, and the `threshold` is then an\nenergy, whose scale differs from filter to filter.\n";

// python/lsfm_analyzer/web/guides/compare.md
var compare_default = "# Comparing and searching\n\nThe tab `Compare` runs several detectors on the same image, and tries values of\none detector's parameters. Load ground truth in `Evaluate` first, to have scores.\n\n## Compare detectors\n\n1. Tick the detectors. `All` and `None` tick all or none.\n2. Choose a `preset` for all of them, or `current values` to use what the session\n   holds. `runs, the fastest counts` repeats each detection for a steadier time.\n3. Press **Compare**. A row appears as each detector is done: lines, time, F1 of\n   whole lines and of the covered length. The row's tooltip has precision and\n   recall.\n4. Tick a row to draw its lines over the image in a color of its own. **Use**\n   chooses its detector and preset.\n\n`F1` counts whole lines, `cov. F1` the length they cover. A line found in pieces\ncounts for the second and hardly for the first.\n\n## Search parameters\n\n1. Choose the detector in the tab `Detect`.\n2. Tick the parameters to search and set `low`, `high` and `step`.\n3. Set how to search, and what counts as best.\n4. Press **Search**. The status states the best score so far. **Apply** sets the\n   values of a result.\n\n| Value | Meaning |\n|-------|---------|\n| `strategy` | `random` tries some configurations, `grid` every step of every range |\n| `configurations, at random` | how many a random search tries |\n| `seed, 0 for a new one` | the same seed gives the same random configurations |\n| `best by` | F1, precision or recall |\n| `measure` | pair whole lines by their end points, or count covered length |\n| `match threshold (px)` | largest end point distance of a pair |\n\nA search fits the settings to the images it scores on, here the one you see.\n\n**Cancel** stops either job after the detection that runs.\nSee also [the scores](scores.md) and [the detector](detector.md).\n";

// python/lsfm_analyzer/web/guides/detector.md
var detector_default = "# Detector and parameters\n\nA line segment detector turns the edges of the prepared image into straight\nsegments.\n\n## Preprocessing\n\nIt is applied to the loaded image before the detector sees it.\n\n| Value | Meaning |\n|-------|---------|\n| `scale` | factor on width and height, 1 for none |\n| `noise` | sigma of added Gaussian noise, in gray values |\n| `blur` | sigma of a Gaussian blur, in pixels |\n| `scaling` | how a scaled image is resampled |\n\n## Detectors\n\n| Name | How it finds lines |\n|------|--------------------|\n| `LsdEL` | thins the Sobel edges, links them into chains and splits these into lines |\n| `LsdED` | as `LsdEL`, with the edges drawn from anchor points |\n| `LsdES` | as `LsdEL`, with a simpler edge drawing |\n| `LsdEP` | as `LsdEL`, following edge patterns |\n| `LsdCC` | connected components of the edge pixels; fast and good for general use |\n| `LsdCP` | follows patterns over the edge pixels; copes with broken edges |\n| `LsdBurns` | the algorithm of Burns et al., on buckets of gradient directions |\n| `LsdFBW` | a faster variant of Burns |\n| `LsdHough`, `LsdHoughP` | the standard and the probabilistic Hough transform on the edge map |\n\n`LsdEL` also runs on other edges than the Sobel gradient's:\n\n- `QFSt`, `SQ`, `SQF` and `SQLGF` are quadrature filters. `Odd` finds step edges,\n  `Even` finds thin lines at their zero crossings.\n- `PCLG`, `PCSQ`, `PCLSq` and `PCLSqf` use phase congruency.\n- `RMG` and `RCMG` use the color gradient. `RCMG` needs a color image.\n\nInstalled packages can add detectors.\n\n## Presets and parameters\n\n<!-- help:include ../../../../resources/help/presets.md -->\n\nHover over a parameter to read what it does. **Reset parameters** goes back to\nthe detector's own values.\n\nFor a coarser way to tune, open [Profile](profile-sliders.md). The layers under\n`shown` help to see why a line is found or missed.\n";

// python/lsfm_analyzer/web/guides/getting-started.md
var getting_started_default = "# Getting started\n\nThe Line Analyzer detects line segments in an image, lets you tune the detector,\nchange and inspect single lines and measure the result against ground truth.\n\n## Detect lines\n\n1. **Load an image.** Use the file button, drop a file onto the page or choose one\n   under `example`. `easy` and `hard` are synthetic images that come with the\n   ground truth of their lines.\n2. The lines are detected at once. The status line counts them and states the\n   time.\n3. **Choose a detector** in the tab `Detect`. See [the detector](detector.md).\n4. **Choose a preset**, `fast`, `balanced` or `accurate`, or change single\n   parameters. Every change detects again.\n\n## Look at the picture\n\n- The wheel zooms about the pointer, dragging pans.\n- `shown` draws the image or one of the detector's layers, such as the gradient\n  magnitude. The pointer reads the position and value of a pixel.\n- `arrows` draws [the gradient or the phase](arrows.md).\n- `Display` chooses the colors, the line color, normals, marks and a grid, over\n  the image or behind it.\n  **Fit image** and **Zoom to line** move the view. None of this detects again.\n\n## Inspect and change a line\n\nClick a line in the image or in the table. Its [profile](line-profile.md) and\n[quality surface](quality-surface.md) are shown below, and the tab `Lines`\n[changes it](lines.md).\n\n## A full pass\n\n1. Load an image, detect, and try the presets.\n2. In `Evaluate`, load ground truth and read [the scores](scores.md).\n3. In `Lines`, run [Optimize position](optimize-position.md), then\n   [Join broken lines](join-lines.md) and, for noisy results,\n   [Filter by significance](significance.md).\n4. Evaluate again. The [inspector](inspector.md) compares line by line what has\n   changed.\n\nTo see several detectors side by side, or to search a detector's parameters,\nuse the tab [Compare](compare.md).\n";

// python/lsfm_analyzer/web/guides/inspector.md
var inspector_default2 = "# Ground truth inspector\n\n<!-- help:include ../../../../resources/help/inspector.md -->\n\n## Match\n\n1. Load ground truth and detect.\n2. Choose the checks and press **Match**.\n3. Click a truth line in the list or in the image: its matching lines are drawn\n   wider and listed with their errors. A truth line with an empty list was missed.\n   `highlighted only` hides everything else.\n4. With a truth line chosen, select any line: the values of the pair are stated,\n   the distances signed.\n\nThe counts that pair each line once are [the scores](scores.md).\n\n## Compare before and after\n\n1. Tick `compare with before a change`.\n2. Change the lines, for example with\n   [Optimize position](optimize-position.md).\n3. The matches of before and after stand one above the other. Where both have as\n   many matches, `gain %` states how much each error fell.\n\n**Save LaTeX** writes the tables to `analysis.txt`.\n";

// python/lsfm_analyzer/web/guides/join-lines.md
var join_lines_default2 = "# Join broken lines\n\n<!-- help:include ../../../../resources/help/join-lines.md -->\n\nIn the values below, `max_dist` is the end distance and `use_gradient` switches\nthe gradient on.\n\n## Steps\n\n1. Open the tool in the tab `Lines` and press **Run**. The line count drops.\n2. Look at the result and use **Show before** to compare.\n3. For more joining, raise `parallel_error` and `max_dist`; for less, lower\n   `angle_error`. **Undo** and run again.\n\n## Values\n\n| Value | Default | Meaning |\n|-------|---------|---------|\n| `max_dist` | 20 | largest distance between two ends, in pixels |\n| `angle_error` | 5 | largest angle between the lines, in degrees |\n| `distance_error` | 3 | largest distance beside each other, in pixels |\n| `parallel_error` | 10 | largest gap along the lines without the gradient |\n| `merge` | `endpoints` | connect the outermost ends, or `average` the two |\n| `use_gradient` | off | bridge larger gaps where the gradient is strong |\n| `accuracy` | 2 | pixels between two samples of the gradient |\n| `threshold` | 50 | least mean Sobel magnitude; a step of one gray value has 4 |\n\nRunning [Optimize position](optimize-position.md) first aligns the pieces and\nmakes joining more reliable.\n";

// python/lsfm_analyzer/web/guides/line-profile.md
var line_profile_default2 = "# Line profile\n\n<!-- help:include ../../../../resources/help/line-profile.md -->\n\nThe profile reads the layer chosen under `shown`, the image at first.\n[Optimize position](optimize-position.md) moves a line that is off.\n\n## The full profile\n\nTick `full` for more:\n\n| Value | Meaning |\n|-------|---------|\n| `range (px)` | half width across the line, in pixels |\n| `per px` | offsets per pixel |\n| `every (px)` | pixels between two samples along the line |\n| `interpolation` | how values between pixels are read |\n\nBelow the cross profile are the values along the line, at offset 0. The slider\npicks the position of the red curve, and a red line in the image marks the place.\n\n`auto fit` scales the plot to what it draws. Untick it to compare lines on one\nscale, **Fit** scales anew.\n";

// python/lsfm_analyzer/web/guides/lines-3d.md
var lines_3d_default = "# 3D lines\n\n3D lines are computed from the matches, so [match](matching.md) the lines first.\n\n## Calibration\n\nUnder **Calibration**, enter the values of a rectified pair: the focal length\nand the center in pixels of the loaded pictures, and the baseline, the distance\nof the two cameras. `center x right` is for a right camera with another center.\nPress **Use for a rectified pair**, or choose a Middlebury `calib.txt` instead.\nThe baseline sets the unit of the 3D lines.\n\n## Reconstruct\n\nPress **Reconstruct**. A match gets no 3D line where the line runs nearly along\nthe epipolar line, a row of a rectified pair, as its depth is then open, or\nwhere it would lie behind a camera. The status counts both.\n\n## Look around\n\nA drag turns the lines, Shift-drag moves them and the wheel zooms. A click\nselects the match of a line, and **Front view** looks the way the left camera\ndoes. `color` shows the depth or the match's descriptor distance. **L** and\n**R** mark the two cameras.\n\n## Save\n\n**Save OBJ** and **Save CSV** write the 3D lines.\n";

// python/lsfm_analyzer/web/guides/lines.md
var lines_default = "# Editing lines\n\n## Select\n\nClick a line in the image or in the table. It is marked in both. `table columns`\nshows each line's end points, length and angle, or its geometry: distance from\nthe origin, normal and center.\n\n## Change the selected line\n\n| Control | Effect |\n|---------|--------|\n| `shift (px)` | moves the line along its normal |\n| `rotate (°)` | turns it about its center, clockwise on screen |\n| `start (px)`, `end (px)` | move an end point along the line |\n\nUse the sliders, or type a larger value into the number field. In the image, drag\nan end handle to move that end, or drag the line to move it as a whole.\n\nThe image, the profile and the surface show the moved line at once. **Keep** makes\nthe move a step, **Reset** drops it.\n\n## All lines\n\n**Flip normals** gives every line the opposite normal and swaps its end points,\n**Flip direction** swaps the end points alone. Below them are the tools\n[Optimize position](optimize-position.md), [Join broken lines](join-lines.md) and\n[Filter by significance](significance.md).\n\n## Steps\n\nEvery change is a step. **Undo** takes back the last one, and **Show before**\ndraws the lines of before it in cyan. A new detection discards the steps;\n**Repeat N steps** then runs the tool steps again on the new lines.\n\n## Save\n\n**Save CSV** writes `x1,y1,x2,y2,normal_x,normal_y` of the current lines.\n**Python script** shows code that repeats your detection and steps.\n";

// python/lsfm_analyzer/web/guides/matching.md
var matching_default = "# Matching two pictures\n\n## Load\n\nChoose or drop one picture in each half. Both zoom and pan as one: the wheel\nzooms, a drag pans and **Fit** shows both again. Each picture has its own\ndetector settings, beside the views on the page of two pictures.\n\n## Match\n\nPress **Match**. Each line is in one match at most, and matched lines share a\ncolor. `all links` shows or hides the links between them.\n\n| Matcher | How it matches |\n|---------|----------------|\n| `lbd` | the look of each line (LBD descriptor), each line the other's best |\n| `pairwise` | the largest group of look-alike lines that lie to each other alike |\n| `graph` | each line and its neighborhood of connected lines |\n| `stereo` | rectified pairs only: the same rows, further left in the right picture |\n\n**Values** holds what the chosen matcher takes; each value's tooltip says what\nit does. Lines shorter than `min_length` pixels are not matched.\n\n## Change matches\n\nClick a line to select it and its partner. **Remove match** ends the selected\nmatch. To join two lines, click one in each picture, with Shift if the second\nhas a match, and press **Join the two lines**.\n\n## Save\n\n**Save CSV** writes the matches. See also [3D lines](lines-3d.md).\n";

// python/lsfm_analyzer/web/guides/optimize-position.md
var optimize_position_default2 = "# Optimize position\n\n<!-- help:include ../../../../resources/help/optimize-position.md -->\n\n## Steps\n\n1. Open the tool in the tab `Lines`.\n2. Set how far a line may move, `shift` and `rotation`. Tick `selected_only` to\n   optimize the selected line alone.\n3. Press **Run**. The run is a step: **Undo** takes it back.\n4. Check the line's [profile](line-profile.md). The\n   [surface](quality-surface.md) shows the position it went to.\n\n## Values\n\n| Value | Default | Meaning |\n|-------|---------|---------|\n| `shift` | 1 | how far a line may move, in pixels either way |\n| `rotation` | 1 | how far it may turn, in degrees either way |\n| `interpolation` | `bilinear` | how values between pixels are read; the nearest modes seldom move a line |\n| `selected_only` | off | the selected line alone |\n| `source` | `sobel` | the Sobel magnitude, or `mag`, the detector's layer |\n| `search` | `l-bfgs-b` | how the position is searched; `bfgs` and `cg` only in bindings built with cppoptlib, which the released ones are not |\n| `auto_rotation` | off | the rotation range follows the detector's gradient kernel size instead |\n| `step` | 1 | pixels between two samples along a line |\n| `points` | 0 | number of samples along a line, 0 to use `step` |\n| `fast` | off | read at whole pixels |\n| `stop` | `delta` | stop on a small change of the value, or of the `gradient` |\n| `stop_delta` | 1e-7 | how small |\n| `max_iterations` | 0 | upper bound, 0 for the library's own |\n";

// python/lsfm_analyzer/web/guides/profile-sliders.md
var profile_sliders_default2 = "# Profile sliders\n\n<!-- help:include ../../../../resources/help/profile-sliders.md -->\n\n## Steps\n\n1. **Apply** sets the detector's parameters from the sliders and detects. Until\n   then no parameter changes.\n2. **Auto from image** sets sliders and factors to what suits the image. Press\n   **Apply** afterwards.\n3. **Reset** puts the sliders back to 50 and the factors to 1.\n\nThe section also states the image's properties while it is open.\n\n<!-- help:include ../../../../resources/help/image-properties.md -->\n\nA detector without a profile has these controls disabled. See also\n[the detector](detector.md).\n";

// python/lsfm_analyzer/web/guides/quality-surface.md
var quality_surface_default2 = "# Quality surface\n\n<!-- help:include ../../../../resources/help/quality-surface.md -->\n\nThe white dot is the line as it is, the magenta one where\n[Optimize position](optimize-position.md) would move it with the same values.\n\n## Values\n\n| Value | Meaning |\n|-------|---------|\n| `shift (px)`, `rotation (°)` | half width of each axis |\n| `samples` | points along each axis |\n| `line step` | pixels between two samples along the line |\n| `source` | the Sobel magnitude, or the detector's layer `mag` |\n\n`plot` chooses mesh, faces, points or no plot, and `axes` the frame. Drag to turn and\ntilt. **Shift side** and **Rotation side** look from the side, **Reset view**\ngoes back.\n";

// python/lsfm_analyzer/web/guides/scores.md
var scores_default2 = "# Scores against ground truth\n\n\n## Steps\n\n1. Load the examples `easy` or `hard`, which bring their ground truth, or load your\n   own image and then a ground truth file.\n2. Detect.\n3. Press **Evaluate**. The lines are colored by whether they have a partner.\n4. Change the detector, a preset or run a tool, and evaluate again.\n\n## Ground truth files\n\nA CSV or text file with one line per segment, as `x1,y1,x2,y2`, or as\n`image_name,x1,y1,x2,y2` for several images. Coordinates are pixels of the\nprepared image. For normalized coordinates, tick the box before choosing the\nfile.\n\n<!-- help:include ../../../../resources/help/scores.md -->\n\nFor line by line errors use the [inspector](inspector.md).\n";

// python/lsfm_analyzer/web/guides/significance.md
var significance_default2 = "# Filter by significance\n\n<!-- help:include ../../../../resources/help/significance.md -->\n\nThe measures are `contrast` and `orientation`, with `tau` as the angle tolerance.\n\n## Values\n\n| Value | Default | Meaning |\n|-------|---------|---------|\n| `measure` | `contrast` | what a line is judged by |\n| `mode` | `threshold` | keep lines at or above the threshold, or the `best` ones |\n| `threshold` | 0 | with mode `threshold`: the least value kept |\n| `count` | 50 | with mode `best`: how many lines are kept |\n| `tau` | 22.5 | for `orientation`: how far a gradient may turn and still agree |\n| `p` | 0.125 | the chance of agreeing by accident, `tau` / 180 |\n\n## Steps\n\n1. Detect, then optionally run [Optimize position](optimize-position.md) and\n   [Join broken lines](join-lines.md).\n2. Open this tool in the tab `Lines` and press **Run**.\n3. Raise `threshold` to keep only the most significant lines, or choose `best`\n   with a `count`. **Undo** takes a run back.\n";

// python/lsfm_analyzer/web/markdown.ts
var INLINE = /(`[^`]+`|\*\*[^*]+\*\*|\[[^\]]+\]\([a-z0-9-]+\.md\))/;
var ITEM = /^(?:- |(\d+)\. )(.*)$/;
function titleOf(source) {
  return source.slice(2, source.indexOf("\n"));
}
function renderGuide(source) {
  const out = document.createDocumentFragment();
  const lines = source.split("\n").slice(1);
  let at = 0;
  const taken = (test) => {
    const found = [];
    while (at < lines.length && test(lines[at])) {
      found.push(lines[at++]);
    }
    return found;
  };
  while (at < lines.length) {
    const line = lines[at];
    if (line.trim() === "") {
      at += 1;
    } else if (line.startsWith("```")) {
      at += 1;
      const block = document.createElement("pre");
      block.textContent = taken((text) => !text.startsWith("```")).join("\n");
      out.append(block);
      at += 1;
    } else if (line.startsWith("## ")) {
      out.append(withText("h3", line.slice(3)));
      at += 1;
    } else if (line.startsWith("|")) {
      out.append(table(taken((text) => text.startsWith("|"))));
    } else if (ITEM.test(line)) {
      out.append(list(taken((text) => ITEM.test(text) || /^ +\S/.test(text))));
    } else {
      const text = taken((next) => next.trim() !== "" && !/^(```|## |\|)/.test(next));
      out.append(withText("p", text.join(" ")));
    }
  }
  return out;
}
function withText(tag, text) {
  const element = document.createElement(tag);
  element.append(
    ...text.split(INLINE).map((piece, index) => {
      if (index % 2 === 0) {
        return piece;
      }
      if (piece.startsWith("`")) {
        return withPlain("code", piece.slice(1, -1));
      }
      if (piece.startsWith("**")) {
        return withPlain("strong", piece.slice(2, -2));
      }
      const [, label, name] = /^\[(.*)\]\((.*)\.md\)$/.exec(piece);
      const link = withPlain("button", label);
      link.setAttribute("type", "button");
      link.className = "guide-link";
      link.dataset.guide = name;
      return link;
    })
  );
  return element;
}
function withPlain(tag, text) {
  const element = document.createElement(tag);
  element.textContent = text;
  return element;
}
function table(rows) {
  const element = document.createElement("table");
  rows.forEach((row, index) => {
    if (index === 1) {
      return;
    }
    const cells = row.slice(1, row.lastIndexOf("|")).split("|");
    const tr = element.insertRow();
    tr.append(...cells.map((cell2) => withText(index === 0 ? "th" : "td", cell2.trim())));
  });
  return element;
}
function list(lines) {
  const first = ITEM.exec(lines[0]);
  const element = document.createElement(first[1] === void 0 ? "ul" : "ol");
  if (element instanceof HTMLOListElement) {
    element.start = Number(first[1]);
  }
  const items = [];
  for (const line of lines) {
    const item = ITEM.exec(line);
    if (item === null) {
      items[items.length - 1] += ` ${line.trim()}`;
    } else {
      items.push(item[2]);
    }
  }
  element.append(...items.map((item) => withText("li", item)));
  return element;
}

// python/lsfm_analyzer/web/guides.ts
var SHARED = /* @__PURE__ */ new Map([
  ["arrows.md", arrows_default],
  ["image-properties.md", image_properties_default],
  ["inspector.md", inspector_default],
  ["join-lines.md", join_lines_default],
  ["line-profile.md", line_profile_default],
  ["optimize-position.md", optimize_position_default],
  ["presets.md", presets_default],
  ["profile-sliders.md", profile_sliders_default],
  ["quality-surface.md", quality_surface_default],
  ["scores.md", scores_default],
  ["significance.md", significance_default]
]);
function withShared(source) {
  return source.replace(/^<!-- help:include (\S+) -->$/gm, (_, path) => {
    const text = SHARED.get(path.slice(path.lastIndexOf("/") + 1));
    if (text === void 0) {
      throw new Error(`a guide includes ${path}, which is not a shared text`);
    }
    return text.trimEnd();
  });
}
var GUIDES = {
  "getting-started": [withShared(getting_started_default), "Load, look, tune and measure"],
  detector: [withShared(detector_default), "Preprocessing, the detector and its presets"],
  "profile-sliders": [withShared(profile_sliders_default2), "Tune with four sliders, or from the image"],
  lines: [withShared(lines_default), "Select, move, undo and save lines"],
  "optimize-position": [withShared(optimize_position_default2), "Place lines on their edges"],
  "join-lines": [withShared(join_lines_default2), "Merge the pieces of broken lines"],
  significance: [withShared(significance_default2), "Remove lines that noise would give"],
  "line-profile": [withShared(line_profile_default2), "The values across and along a line"],
  "quality-surface": [withShared(quality_surface_default2), "The gradient over shifts and rotations"],
  arrows: [withShared(arrows_default2), "Arrows of the gradient or of the phase"],
  scores: [withShared(scores_default2), "Ground truth, precision, recall and F1"],
  inspector: [withShared(inspector_default2), "Which lines are wrong, and why"],
  compare: [withShared(compare_default), "Detectors side by side, and a parameter search"],
  matching: [withShared(matching_default), "Matched lines of two pictures"],
  "lines-3d": [withShared(lines_3d_default), "3D lines from the matches and a calibration"]
};
var TOOL_GUIDES = /* @__PURE__ */ new Map([
  ["Optimize position", "optimize-position"],
  ["Join broken lines", "join-lines"],
  ["Filter by significance", "significance"]
]);
function guideButton(name, corner = false) {
  const title = titleOf(GUIDES[name][0]);
  return `<button type="button" class="guide${corner ? " corner" : ""}" part="guide" data-guide="${name}" data-testid="guide-${name}" aria-label="Guide: ${title}" title="Guide: ${title}">?</button>`;
}
var HELP_HTML = `    <details data-testid="help">
      <summary data-testid="help-summary">Help</summary>
      <ul class="help">${Object.entries(GUIDES).map(
  ([name, [source, about]]) => `<li><button type="button" class="guide-link" data-guide="${name}" data-testid="help-${name}">${titleOf(source)}</button>: ${about}</li>`
).join("")}</ul>
    </details>
`;
var GUIDE_STYLE = `
  .help { margin: 4px 0; padding-left: 2ch; color: var(--_muted); }
  .guide-row { margin: 4px 0; color: var(--_muted); }
  figure, .shown-view { position: relative; }
  button.guide {
    box-sizing: border-box;
    width: 16px;
    height: 16px;
    margin: 0 0 0 4px;
    padding: 0;
    border: 1px solid var(--_edge);
    border-radius: 50%;
    background: var(--_control);
    color: var(--_muted);
    font: 11px/1 system-ui, sans-serif;
    vertical-align: middle;
    cursor: pointer;
  }
  button.guide.corner { position: absolute; top: 2px; right: 4px; z-index: 1; }
  button.guide-link {
    margin: 0;
    padding: 0;
    border: 0;
    background: none;
    color: var(--_accent-strong);
    font: inherit;
    text-align: left;
    text-decoration: underline;
    cursor: pointer;
  }
  button.guide-link:hover:not(:disabled) { background: none; }
  .guide-panel {
    position: fixed;
    inset: 8px auto auto 8px;
    box-sizing: border-box;
    flex-direction: column;
    width: 440px;
    height: calc(100vh - 16px);
    margin: 0;
    padding: 0;
    border: 1px solid var(--_edge);
    border-radius: var(--_radius);
    background: var(--_bg);
    color: var(--_text);
    box-shadow: 0 4px 24px rgb(0 0 0 / 30%);
    font: var(--_font);
    line-height: 1.45;
    text-align: left;
  }
  .guide-panel:popover-open { display: flex; }
  .guide-panel header {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    padding: 6px 8px 6px 12px;
    border-bottom: 1px solid var(--_line);
  }
  .guide-panel h2 { margin: 0; font-size: 15px; }
  .guide-panel h3 { margin: 14px 0 4px; font-size: 13px; }
  .guide-panel p, .guide-panel ul, .guide-panel ol { margin: 0 0 8px; }
  .guide-panel ul, .guide-panel ol { padding-left: 3ch; }
  .guide-text { flex: 1; overflow: auto; padding: 8px 12px; }
  .guide-panel table { border-collapse: collapse; margin: 0 0 8px; }
  .guide-panel th, .guide-panel td {
    border: 1px solid var(--_line);
    padding: 2px 6px;
    text-align: left;
    vertical-align: top;
  }
  .guide-panel code { font: 12px ui-monospace, monospace; background: var(--_sunken); }
  .guide-panel pre {
    overflow: auto;
    margin: 0 0 8px;
    padding: 6px 8px;
    background: var(--_sunken);
    font: 11px/1.3 ui-monospace, monospace;
  }
`;
var installed = /* @__PURE__ */ new WeakSet();
var closeOpen = null;
var openPanel = null;
function installGuides(root) {
  if (installed.has(root)) {
    return;
  }
  installed.add(root);
  root.addEventListener("click", (event) => {
    const button = event.target.closest("[data-guide]");
    if (button === null) {
      return;
    }
    const name = button.dataset.guide;
    const panel = button.closest(".guide-panel");
    if (panel !== null) {
      show(panel, name);
    } else if (openPanel?.isConnected && openPanel.dataset.of === name) {
      closeOpen();
    } else {
      open(root, button, name);
    }
  });
}
function closeGuide(root) {
  if (openPanel !== null && openPanel.parentNode === root) {
    closeOpen();
  }
}
function show(panel, name) {
  const [source] = GUIDES[name];
  panel.dataset.of = name;
  panel.setAttribute("aria-label", titleOf(source));
  panel.querySelector("h2").textContent = titleOf(source);
  const text = panel.querySelector(".guide-text");
  text.replaceChildren(renderGuide(source));
  text.scrollTop = 0;
}
function open(root, button, name) {
  closeOpen?.();
  const panel = document.createElement("aside");
  panel.className = "guide-panel";
  panel.setAttribute("popover", "manual");
  panel.setAttribute("role", "dialog");
  panel.dataset.testid = "guide-panel";
  panel.innerHTML = '<header><h2></h2><button type="button" data-testid="guide-close">Close</button></header><div class="guide-text" tabindex="0"></div>';
  show(panel, name);
  root.append(panel);
  panel.showPopover();
  const part = button.closest(".controls, figure, .stage, .part") ?? button;
  const place2 = () => beside(panel, part);
  const resized = new ResizeObserver(place2);
  resized.observe(part);
  resized.observe(document.documentElement);
  place2();
  const close = () => {
    resized.disconnect();
    document.removeEventListener("keydown", escape);
    const focused = root.activeElement;
    const inside = focused !== null && panel.contains(focused);
    panel.remove();
    openPanel = null;
    closeOpen = null;
    if (inside && button.isConnected) {
      button.focus();
    }
  };
  const escape = (event) => {
    if (event.key === "Escape") {
      close();
    }
  };
  document.addEventListener("keydown", escape);
  panel.querySelector('[data-testid="guide-close"]').addEventListener("click", close);
  closeOpen = close;
  openPanel = panel;
}
function beside(panel, part) {
  const box = part.getBoundingClientRect();
  if (box.width === 0) {
    return;
  }
  const window2 = document.documentElement.clientWidth;
  const width = Math.min(440, window2 - 16);
  let left = box.left - width - 8;
  if (left < 8 && part.closest(".app") === null) {
    left = box.right + 8 + width <= window2 - 8 ? box.right + 8 : window2 - width - 8;
  }
  panel.style.width = `${width}px`;
  panel.style.left = `${Math.max(8, left)}px`;
}

// python/lsfm_analyzer/web/compare.ts
var INKS = [
  [0, 0.85, 1],
  [1, 0.2, 0.9],
  [0.2, 0.9, 0.3],
  [0.65, 0.35, 1],
  [0.35, 0.5, 1],
  [1, 0.3, 0.3]
];
var CHAIN_INK = [1, 1, 1];
var JUNCTION_INK = [1, 0.1, 0.9];
var CHAIN_NODES = ["Bend", "Corner"];
var POLL = 250;
var STYLE = `
<style>
  .compare .detectors { max-height: 120px; overflow: auto; }
  .compare .detectors { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); }
  .controls .compare .detectors label, .controls .compare table label {
    justify-content: flex-start; margin: 0;
  }
  .controls .compare input[type="checkbox"] { margin: 0; }
  .compare progress { width: 100%; }
  .compare .scroll { max-height: 220px; overflow: auto; }
  .compare table { border-collapse: collapse; width: 100%; font-size: 11px; }
  .compare table { font-variant-numeric: tabular-nums; }
  .compare th, .compare td { padding: 1px 3px; text-align: right; }
  .compare th:first-child, .compare td:first-child { text-align: left; }
  .compare th { border-bottom: 1px solid var(--_line); }
  .compare td.text { text-align: left; overflow-wrap: anywhere; }
  .controls .compare table input[type="number"] { width: 56px; }
  .compare table button { font: inherit; }
  .compare .swatch { display: inline-block; width: 10px; margin: 0 3px; }
  .graph-legend i { display: inline-block; width: 8px; height: 8px; }
  .graph-legend i { border: 1px solid var(--_muted); margin: 0 4px 0 8px; }
</style>
`;
var PANEL = `
<fieldset>
  <legend>Detectors ${guideButton("compare")}</legend>
  <div class="detectors" data-testid="compare-detectors"></div>
  <div class="buttons">
    <button type="button" data-testid="compare-all">All</button>
    <button type="button" data-testid="compare-none">None</button>
  </div>
  <label>preset
    <select data-testid="compare-preset">
      <option value="">current values</option>
      <option>fast</option>
      <option>balanced</option>
      <option>accurate</option>
    </select>
  </label>
  <label>runs, the fastest counts
    <input type="number" min="1" max="100" value="1" data-testid="compare-repeats">
  </label>
  <div class="buttons">
    <button type="button" class="primary" data-testid="compare-start">Compare</button>
    <button type="button" data-testid="compare-cancel" disabled>Cancel</button>
  </div>
</fieldset>
<progress data-testid="compare-progress" hidden></progress>
<div data-testid="compare-status"></div>
<div class="error" role="alert" data-testid="compare-error"></div>
<div class="scroll" tabindex="0" role="region" aria-label="Comparison results">
  <table data-testid="compare-results" hidden></table>
</div>
<p class="hint">
  F1 counts whole lines, cov. F1 the length they cover. Both need ground truth,
  which the Evaluate tab loads.
</p>
<fieldset>
  <legend>Parameter search ${guideButton("compare")}</legend>
  <div>detector <b data-testid="search-detector"></b></div>
  <div class="scroll" tabindex="0" role="region" aria-label="Parameter search space">
    <table data-testid="search-space"></table>
  </div>
  <label>strategy
    <select data-testid="search-strategy">
      <option>random</option>
      <option>grid</option>
    </select>
  </label>
  <label>configurations, at random
    <input type="number" min="1" max="100000" value="100" data-testid="search-samples">
  </label>
  <label>seed, 0 for a new one
    <input type="number" min="0" value="42" data-testid="search-seed">
  </label>
  <label>best by
    <select data-testid="search-metric">
      <option>f1</option>
      <option>precision</option>
      <option>recall</option>
    </select>
  </label>
  <label>measure
    <select data-testid="search-measure">
      <option value="endpoints">end points of whole lines</option>
      <option value="coverage">covered length</option>
    </select>
  </label>
  <label>match threshold (px)
    <input type="number" min="0.5" max="50" step="any" value="5"
      data-testid="search-threshold">
  </label>
  <div class="buttons">
    <button type="button" class="primary" data-testid="search-start">Search</button>
    <button type="button" data-testid="search-cancel" disabled>Cancel</button>
  </div>
</fieldset>
<progress data-testid="search-progress" hidden></progress>
<div data-testid="search-status"></div>
<div class="error" role="alert" data-testid="search-error"></div>
<div class="scroll" tabindex="0" role="region" aria-label="Search results">
  <table data-testid="search-results" hidden></table>
</div>
`;
function fixed(value, decimals) {
  if (value === void 0) {
    return "–";
  }
  return typeof value === "number" ? value.toFixed(decimals) : value;
}
function stated(value) {
  return typeof value === "number" && !Number.isInteger(value) ? String(Number(value.toPrecision(4))) : String(value);
}
function cell(row, content) {
  const made = row.insertCell();
  made.append(content);
  return made;
}
function head(table2, names) {
  const row = table2.createTHead().insertRow();
  for (const name of names) {
    const made = document.createElement("th");
    made.textContent = name;
    row.append(made);
  }
}
var Compare = class {
  constructor(host) {
    this.host = host;
    const { root } = host;
    root.append(document.createRange().createContextualFragment(STYLE));
    const tabs = root.querySelector('[role="tablist"][aria-label="What to do"]');
    const tab = document.createElement("button");
    tab.type = "button";
    tab.id = "tab-compare";
    tab.role = "tab";
    tab.textContent = "Compare";
    tab.dataset.testid = "tab-compare";
    tab.setAttribute("aria-controls", "panel-compare");
    tab.setAttribute("aria-selected", "false");
    tab.tabIndex = -1;
    tabs.append(tab);
    this.panel = document.createElement("div");
    this.panel.className = "panel compare";
    this.panel.role = "tabpanel";
    this.panel.tabIndex = 0;
    this.panel.id = "panel-compare";
    this.panel.setAttribute("aria-labelledby", "tab-compare");
    this.panel.dataset.testid = "panel-compare";
    this.panel.hidden = true;
    this.panel.innerHTML = PANEL;
    root.querySelector(".controls").append(this.panel);
    const display = root.querySelector('[data-testid="display"]');
    const label = document.createElement("label");
    label.className = "check";
    this.graph = document.createElement("input");
    this.graph.type = "checkbox";
    this.graph.dataset.testid = "show-graph";
    label.append(this.graph, " line graph");
    display.querySelector(".switches").append(label);
    this.legend = document.createElement("div");
    this.legend.className = "graph-legend";
    this.legend.dataset.testid = "graph-legend";
    display.append(this.legend);
    this.graph.addEventListener("change", () => {
      this.graphed = -1;
      this.update();
    });
    this.find("compare-all").addEventListener("click", () => this.tick(true));
    this.find("compare-none").addEventListener("click", () => this.tick(false));
    this.find("compare-start").addEventListener("click", () => void this.compare());
    this.find("search-start").addEventListener("click", () => void this.search());
    for (const name of ["compare-cancel", "search-cancel"]) {
      this.find(name).addEventListener("click", () => void this.cancel());
    }
  }
  host;
  panel;
  shown = false;
  disposed = false;
  detector = "";
  parameters = [];
  /** The detectors offered, as they were listed last. */
  listed = "";
  /** The detector the search space is of, "" while there is none. */
  spaceOf = "";
  ranged = [];
  running = null;
  entries = [];
  lines = [];
  /** The entries whose lines are drawn. */
  drawn = /* @__PURE__ */ new Set();
  /** Whether the comparison shown is of an image shown before. */
  stale = false;
  graph;
  legend;
  /** Counts the times the lines have become others. */
  stamp = 0;
  /** The stamp the graph is drawn or asked for, -1 for none. */
  graphed = -1;
  /** The tab is opened or closed. */
  open(shown) {
    this.shown = shown;
    if (shown) {
      void this.showSpace();
    }
  }
  /** The detectors of the session, the chosen one and its parameters. */
  offer(detectors, chosen, parameters) {
    const names = JSON.stringify(detectors);
    if (names !== this.listed) {
      this.listed = names;
      this.find("compare-detectors").replaceChildren(
        ...detectors.map((name) => {
          const box = document.createElement("input");
          box.type = "checkbox";
          box.value = name;
          box.checked = !name.includes(" ");
          const label = document.createElement("label");
          label.className = "check";
          label.append(box, name);
          return label;
        })
      );
    }
    this.detector = chosen;
    this.parameters = parameters;
    this.find("search-detector").textContent = chosen;
    if (this.shown) {
      void this.showSpace();
    }
  }
  /** The lines shown are other ones, or about to be. */
  follow() {
    this.stamp += 1;
    this.host.draw("graph", null);
    this.legend.textContent = "";
  }
  /** Nothing that changes the lines is unanswered: draw what waited for that. */
  update() {
    if (!this.graph.checked) {
      this.graphed = -1;
      this.host.draw("graph", null);
      this.legend.textContent = "";
    } else if (this.graphed !== this.stamp && this.host.settled()) {
      this.graphed = this.stamp;
      void this.showGraph(this.stamp);
    }
  }
  /** The image shown is another one, which what was compared does not fit. */
  imageChanged() {
    this.follow();
    if (this.entries.length > 0 || this.running !== null) {
      this.outdate();
    }
  }
  dispose() {
    this.disposed = true;
    if (this.running !== null && !this.running.ended) {
      this.host.ask({ op: "cancel_job" }).catch(() => {
      });
    }
  }
  find(name) {
    return this.host.root.querySelector(`[data-testid="${name}"]`);
  }
  report(kind, error) {
    this.find(`${kind}-error`).textContent = error instanceof Error ? error.message : String(error);
  }
  async showGraph(stamp) {
    let reply;
    try {
      reply = await this.host.ask({ op: "line_graph" });
    } catch (error) {
      if (stamp === this.stamp) {
        this.legend.textContent = error instanceof Error ? error.message : String(error);
      }
      return;
    }
    if (stamp !== this.stamp || !this.graph.checked) {
      return;
    }
    const types = reply.header.types;
    const positions = new Float64Array(reply.buffers[0]);
    const links = new Float64Array(reply.buffers[1]);
    const chain = [];
    const junctions = [];
    types.forEach((type, node) => {
      if (type !== "Endpoint") {
        const [x, y] = [positions[2 * node], positions[2 * node + 1]];
        (CHAIN_NODES.includes(type) ? chain : junctions).push(x, y, x, y);
      }
    });
    this.host.draw("graph", [
      { ends: new Float32Array(links), ink: JUNCTION_INK, halfWidth: 0.75 },
      { ends: new Float32Array(chain), ink: CHAIN_INK, halfWidth: 3 },
      { ends: new Float32Array(junctions), ink: JUNCTION_INK, halfWidth: 4 }
    ]);
    const swatch = (color, text) => {
      const mark = document.createElement("i");
      mark.style.background = color;
      return [mark, text];
    };
    this.legend.replaceChildren(
      ...swatch("#fff", `${chain.length / 4} on one edge`),
      ...swatch("#ff1ae6", `${junctions.length / 4} between edges`)
    );
  }
  tick(on) {
    for (const box of this.find("compare-detectors").querySelectorAll("input")) {
      box.checked = on;
    }
  }
  async compare() {
    const boxes = this.find("compare-detectors").querySelectorAll("input");
    const preset = this.find("compare-preset").value;
    const candidates = [...boxes].filter((box) => box.checked).map((box) => ({ detector: box.value, preset: preset === "" ? null : preset }));
    const repeats = Number(this.find("compare-repeats").value);
    this.find("compare-error").textContent = "";
    if (candidates.length === 0) {
      this.report("compare", "Choose at least one detector.");
      return;
    }
    await this.start("comparison", { op: "start_comparison", candidates, repeats });
  }
  async search() {
    this.find("search-error").textContent = "";
    const space = {};
    for (const { parameter, on, inputs } of this.ranged) {
      if (on.checked) {
        const range = {};
        for (const [end, input] of Object.entries(inputs)) {
          if (input.value !== "") {
            range[end] = Number(input.value);
          }
        }
        space[parameter.name] = range;
      }
    }
    if (Object.keys(space).length === 0) {
      this.report("search", "Choose at least one parameter to search.");
      return;
    }
    const value = (name) => this.find(`search-${name}`).value;
    await this.start("search", {
      op: "start_search",
      space,
      strategy: value("strategy"),
      samples: Number(value("samples")),
      seed: Number(value("seed")),
      metric: value("metric"),
      measure: value("measure"),
      threshold: Number(value("threshold"))
    });
  }
  async start(kind, request) {
    const short2 = kind === "search" ? "search" : "compare";
    this.holdStarts(true);
    let reply;
    try {
      reply = await this.host.ask(request);
    } catch (error) {
      this.holdStarts(false);
      this.report(short2, error);
      return;
    }
    const job = {
      id: reply.header.job,
      kind,
      total: reply.header.total,
      ended: false
    };
    this.running = job;
    if (kind === "comparison") {
      this.entries = [];
      this.lines = [];
      this.drawn.clear();
      this.stale = false;
      this.showEntries();
    } else {
      this.find("search-results").hidden = true;
    }
    this.find(`${short2}-cancel`).disabled = false;
    const progress = this.find(`${short2}-progress`);
    progress.max = job.total;
    progress.value = 0;
    progress.hidden = false;
    this.find(`${short2}-status`).textContent = `0 of ${job.total}`;
    await this.poll(job);
  }
  /** Ask for the progress of a job until it has ended. */
  async poll(job) {
    const short2 = job.kind === "search" ? "search" : "compare";
    const status = this.find(`${short2}-status`);
    try {
      while (!job.ended && !this.disposed) {
        const reply = await this.host.ask({ op: "job", have: this.lines.length });
        if (this.disposed) {
          return;
        }
        if (reply.header.job !== job.id) {
          status.textContent = "Another view has started something else.";
          break;
        }
        job.ended = reply.header.state !== "running";
        this.take(job, reply);
        if (!job.ended) {
          await new Promise((resolve) => setTimeout(resolve, POLL));
        }
      }
    } catch (error) {
      this.report(short2, error);
    }
    job.ended = true;
    this.find(`${short2}-cancel`).disabled = true;
    this.find(`${short2}-progress`).hidden = true;
    this.holdStarts(false);
  }
  /** Show what an answer about a job holds. */
  take(job, reply) {
    const header = reply.header;
    const short2 = job.kind === "search" ? "search" : "compare";
    const done = header.done;
    const state = String(header.state);
    this.find(`${short2}-progress`).value = done;
    let text = `${done} of ${job.total}`;
    if (state !== "running") {
      text = state === "cancelled" ? `Cancelled after ${text}.` : `Ran ${text}.`;
    }
    if (header.current_image === false) {
      this.outdate();
      text += " Of an image shown before.";
    }
    if (state === "failed") {
      this.report(short2, header.failure);
    }
    if (job.kind === "comparison") {
      const entries = header.entries;
      const first = header.first;
      reply.buffers.forEach((buffer, at) => {
        const rows = new Float64Array(buffer);
        const ends = new Float32Array(rows.length / 6 * 4);
        for (let line = 0; line < rows.length / 6; line += 1) {
          ends.set(rows.subarray(6 * line, 6 * line + 4), 4 * line);
        }
        this.lines[first + at] = ends;
      });
      if (entries.length !== this.entries.length) {
        this.entries = entries;
        this.showEntries();
      }
    } else {
      const found = header.result;
      if (state === "running") {
        text += `, best ${fixed(header.best, 3)}`;
      }
      if (found !== null) {
        if (found.failed > 0) {
          text += ` ${found.failed} refused: ${found.refused}`;
        }
        this.showTrials(found);
      }
    }
    this.find(`${short2}-status`).textContent = text;
  }
  async cancel() {
    try {
      await this.host.ask({ op: "cancel_job" });
    } catch (error) {
      this.report(this.running?.kind === "search" ? "search" : "compare", error);
    }
  }
  /** One job runs at a time, so none can be started beside it. */
  holdStarts(held) {
    this.find("compare-start").disabled = held;
    this.find("search-start").disabled = held;
  }
  outdate() {
    if (!this.stale) {
      this.stale = true;
      this.drawn.clear();
      this.showEntries();
      if (this.entries.length > 0) {
        this.find("compare-status").textContent = "Of an image shown before.";
      }
    }
  }
  showEntries() {
    const table2 = this.find("compare-results");
    table2.hidden = this.entries.length === 0;
    table2.replaceChildren();
    head(table2, ["detector", "lines", "ms", "F1", "cov. F1", ""]);
    const body = table2.createTBody();
    this.entries.forEach((entry, at) => {
      const row = body.insertRow();
      row.dataset.testid = `compare-entry-${at}`;
      const name = document.createElement("label");
      const box = document.createElement("input");
      box.type = "checkbox";
      box.disabled = this.stale || entry.error !== null;
      box.checked = this.drawn.has(at);
      box.title = "draw its lines";
      box.addEventListener("change", () => {
        if (box.checked) {
          this.drawn.add(at);
        } else {
          this.drawn.delete(at);
        }
        this.drawEntries();
      });
      const swatch = document.createElement("span");
      swatch.className = "swatch";
      const [red, green, blue] = INKS[at % INKS.length].map((share2) => 255 * share2);
      swatch.style.background = `rgb(${red}, ${green}, ${blue})`;
      name.append(box, swatch, entry.detector);
      cell(row, name);
      if (entry.error !== null) {
        const failed = cell(row, entry.error);
        failed.colSpan = 5;
        failed.className = "text error";
        return;
      }
      const length = fixed(entry.length, 0);
      const share = (scores) => scores === null ? "no ground truth" : `precision ${fixed(scores.precision, 3)}, recall ${fixed(scores.recall, 3)}`;
      row.title = `length ${length} px
whole lines: ${share(entry.evaluation)}
covered length: ${share(entry.coverage)}`;
      cell(row, String(entry.count));
      cell(row, fixed(1e3 * entry.seconds, 1));
      cell(row, fixed(entry.evaluation?.f1, 3));
      cell(row, fixed(entry.coverage?.f1, 3));
      const use = document.createElement("button");
      use.type = "button";
      use.textContent = "Use";
      use.title = "choose this detector and preset";
      use.addEventListener("click", () => {
        const requests = [{ op: "set_detector", detector: entry.detector }];
        if (entry.preset !== null) {
          requests.push({ op: "apply_preset", preset: entry.preset });
        }
        void this.host.apply(requests);
      });
      cell(row, use);
    });
    this.drawEntries();
  }
  drawEntries() {
    const parts = [...this.drawn].map((at) => ({
      ends: this.lines[at],
      ink: INKS[at % INKS.length],
      halfWidth: 1
    }));
    this.host.draw("comparison", parts.length === 0 ? null : parts);
  }
  showTrials(found) {
    const table2 = this.find("search-results");
    table2.hidden = false;
    table2.replaceChildren();
    head(table2, ["values", "P", "R", "F1", "lines", ""]);
    const body = table2.createTBody();
    const add = (trial, label, id) => {
      const row = body.insertRow();
      row.dataset.testid = id;
      const values = Object.entries(trial.values).map(([name, value]) => `${name} ${stated(value)}`).join(", ");
      cell(row, label + values).className = "text";
      cell(row, fixed(trial.precision, 3));
      cell(row, fixed(trial.recall, 3));
      cell(row, fixed(trial.f1, 3));
      cell(row, fixed(trial.lines, 0));
      return row;
    };
    if (found.baseline !== null) {
      cell(add(found.baseline, "current: ", "search-baseline"), "");
    }
    found.trials.forEach((trial, at) => {
      const row = add(trial, "", `search-trial-${at}`);
      const apply = document.createElement("button");
      apply.type = "button";
      apply.textContent = "Apply";
      apply.addEventListener("click", () => {
        void this.host.apply([
          { op: "set_detector", detector: found.detector },
          { op: "set_parameters", values: trial.values }
        ]);
      });
      cell(row, apply);
    });
  }
  /** List the chosen detector's parameters with their default ranges. */
  async showSpace() {
    const detector = this.detector;
    if (detector === "" || detector === this.spaceOf) {
      return;
    }
    this.spaceOf = detector;
    const table2 = this.find("search-space");
    table2.replaceChildren();
    this.ranged = [];
    let reply;
    let parameters;
    try {
      [reply, parameters] = await Promise.all([
        this.host.ask({ op: "search_space" }),
        this.host.ask({ op: "parameters" })
      ]);
    } catch (error) {
      this.spaceOf = "";
      this.report("search", error);
      return;
    }
    if (reply.header.detector !== this.detector) {
      this.spaceOf = "";
      void this.showSpace();
      return;
    }
    this.parameters = parameters.header.parameters;
    const space = reply.header.space ?? {};
    head(table2, ["parameter", "low", "high", "step"]);
    const body = table2.createTBody();
    this.ranged = [];
    for (const parameter of this.parameters) {
      const { name, type, value, description } = parameter;
      if (type === "str") {
        continue;
      }
      const row = body.insertRow();
      row.title = description;
      const on = document.createElement("input");
      on.type = "checkbox";
      on.checked = name in space;
      on.dataset.testid = `search-on-${name}`;
      const label = document.createElement("label");
      label.append(on, ` ${name}`);
      cell(row, label);
      const inputs = {};
      for (const end of ["low", "high", "step"]) {
        if (type === "bool") {
          cell(row, "");
          continue;
        }
        const input = document.createElement("input");
        input.type = "number";
        input.step = type === "int" ? "1" : "any";
        input.dataset.testid = `search-${end}-${name}`;
        input.setAttribute("aria-label", `${end} of ${name}`);
        const given = space[name]?.[end] ?? (end === "step" ? null : value);
        input.value = given === null ? "" : String(given);
        inputs[end] = input;
        cell(row, input);
      }
      this.ranged.push({ parameter, on, inputs });
    }
  }
};

// python/lsfm_analyzer/web/controls.ts
var INTERPOLATIONS = ["nearest", "nearest_round", "bilinear", "bicubic"];
function control(parent, id, label, type, entered) {
  const input = document.createElement("input");
  input.type = type;
  input.dataset.testid = id;
  input.addEventListener("input", () => input.dataset.editing = "true");
  const commit = () => {
    if (input.dataset.editing === void 0) {
      return;
    }
    delete input.dataset.editing;
    if (type === "checkbox") {
      entered(input.checked);
    } else if (type === "text") {
      entered(input.value);
    } else if (input.value !== "") {
      entered(Number(input.value));
    } else {
      input.value = input.dataset.value ?? "";
    }
  };
  input.addEventListener("change", commit);
  input.addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      commit();
    }
  });
  input.addEventListener("blur", () => {
    if (input.dataset.editing !== void 0) {
      delete input.dataset.editing;
      input.value = input.dataset.value ?? input.value;
    }
  });
  const wrapper = document.createElement("label");
  wrapper.append(label, input);
  parent.append(wrapper);
  return input;
}
function show2(input, value) {
  const field = input;
  field.dataset.value = String(value);
  if (field.dataset.editing !== void 0) {
    return;
  }
  if (field.type === "checkbox") {
    field.checked = value === true;
  } else {
    field.value = String(value);
  }
}
function choice(parent, id, label) {
  const select = document.createElement("select");
  select.dataset.testid = id;
  select.append(...INTERPOLATIONS.map((name) => new Option(name)));
  const wrapper = document.createElement("label");
  wrapper.append(label, select);
  parent.append(wrapper);
  return select;
}
function short(value) {
  return String(Number(value.toPrecision(3)));
}
var VALUES_STYLE = `
  .values label, .position { display: flex; gap: 4px; align-items: center; }
  .values input, .values select { margin: 0; font: inherit; }
  .values { display: flex; flex-wrap: wrap; gap: 4px 12px; padding: 4px 8px; }
  .values input { width: 52px; }
`;
function save(name, text, type) {
  const link = document.createElement("a");
  link.href = URL.createObjectURL(new Blob([text], { type }));
  link.download = name;
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1e4);
}

// python/lsfm_analyzer/web/detector.ts
var PROFILE_SLIDERS = {
  detail: { label: "detail", least: 0, most: 100, start: 50 },
  gap_tolerance: { label: "gap tolerance", least: 0, most: 100, start: 50 },
  min_length: { label: "min length", least: 0, most: 100, start: 50 },
  precision: { label: "precision", least: 0, most: 100, start: 50 },
  contrast_factor: { label: "contrast factor", least: 0.1, most: 2, start: 1 },
  noise_factor: { label: "noise factor", least: 0.5, most: 2, start: 1 }
};
var SLIDER_NAMES = Object.keys(PROFILE_SLIDERS);
var FIRST_SLIDERS = Object.fromEntries(
  SLIDER_NAMES.map((name) => [name, PROFILE_SLIDERS[name].start])
);
var PROPERTIES = {
  contrast: "contrast",
  noise_level: "noise",
  edge_density: "edge density",
  dynamic_range: "dynamic range"
};
var SCALINGS = ["nearest", "linear", "cubic", "area", "lanczos"];
var PREPROCESSING = { scale: 0.1, noise: 1, blur: 0.5 };
function buildSliderRows(list2, changed) {
  for (const name of SLIDER_NAMES) {
    const { label, least, most } = PROFILE_SLIDERS[name];
    const row = document.createElement("div");
    row.className = "slider";
    const text = document.createElement("span");
    text.textContent = label;
    const slider = document.createElement("input");
    slider.type = "range";
    slider.min = String(least);
    slider.max = String(most);
    slider.step = "any";
    slider.dataset.testid = `tune-${name}`;
    slider.setAttribute("aria-label", label);
    const stated3 = document.createElement("output");
    stated3.dataset.testid = `tune-${name}-value`;
    slider.addEventListener("input", () => {
      const fine = most > 10 ? 1 : 100;
      changed(name, Math.round(Number(slider.value) * fine) / fine);
    });
    row.append(text, slider, stated3);
    list2.append(row);
  }
}
function showSliderValues(find, sliders) {
  for (const name of SLIDER_NAMES) {
    const value = sliders[name];
    find(`tune-${name}`).value = String(value);
    find(`tune-${name}-value`).textContent = String(Number(value.toFixed(2)));
  }
}
function suggestedSliders(found) {
  return Object.fromEntries(SLIDER_NAMES.map((name) => [name, found[name]]));
}
function propertyItems(found) {
  return Object.entries(PROPERTIES).flatMap(([name, label]) => {
    const term = document.createElement("dt");
    term.textContent = label;
    const value = document.createElement("dd");
    value.dataset.testid = `property-${name}`;
    value.textContent = found === null ? "–" : Number(found[name]).toFixed(3);
    return [term, value];
  });
}
function showParameters(list2, parameters, built, set) {
  const names = JSON.stringify(parameters.map((p) => [p.name, p.type, p.description]));
  if (names !== built) {
    list2.replaceChildren();
    for (const { name, type, description } of parameters) {
      const kind = type === "bool" ? "checkbox" : type === "str" ? "text" : "number";
      const input = control(list2, `param-${name}`, name, kind, (value) => set(name, value));
      input.step = type === "int" ? "1" : "any";
      input.title = description;
      input.parentElement.title = description;
    }
  }
  for (const { name, value } of parameters) {
    show2(list2.querySelector(`[data-testid="param-${name}"]`), value);
  }
  return names;
}

// python/lsfm_analyzer/web/latest.ts
var Latest = class {
  constructor(follows) {
    this.follows = follows;
  }
  follows;
  asking = false;
  /** The key of what is shown. */
  done = "";
  /** The key of the request that has just failed. */
  refused = "";
  /** Ask for what is wanted, unless it is shown or a request is unanswered. */
  async update() {
    const follows = this.follows;
    let wanted = follows.want();
    if (wanted === null) {
      this.forget();
      follows.clear();
      return;
    }
    if (this.asking || this.settled(wanted.key)) {
      return;
    }
    this.asking = true;
    follows.busy(1);
    while (wanted !== null && !this.settled(wanted.key)) {
      this.refused = "";
      try {
        const reply = await follows.ask(wanted.header);
        const now = follows.want();
        const near = wanted.near !== void 0 && now?.near === wanted.near;
        if (now?.key === wanted.key || near) {
          follows.show(reply, wanted);
          this.done = wanted.key;
        }
      } catch (error) {
        if (follows.want()?.key === wanted.key) {
          this.refused = wanted.key;
          this.done = follows.fail(error, wanted) ?? "";
        }
      }
      wanted = follows.want();
    }
    this.asking = false;
    follows.busy(-1);
  }
  /** What was shown is not any more, so it is asked for again. */
  forget() {
    this.done = "";
    this.refused = "";
  }
  settled(key) {
    return key === this.done || key === this.refused;
  }
};

// python/lsfm_analyzer/web/table.ts
var ROW_HEIGHT = 20;
var COLUMNS = {
  ends: {
    titles: ["x1", "y1", "x2", "y2", "length", "angle"],
    cells: ([x1, y1, x2, y2]) => [
      x1,
      y1,
      x2,
      y2,
      Math.hypot(x2 - x1, y2 - y1),
      Math.atan2(y2 - y1, x2 - x1) * 180 / Math.PI
    ].map((value) => value.toFixed(1))
  },
  geometry: {
    titles: ["distance", "nx", "ny", "cx", "cy", "length"],
    // the distance of the line from the origin, along its normal
    cells: ([x1, y1, x2, y2, nx, ny]) => [
      (nx * x1 + ny * y1).toFixed(1),
      nx.toFixed(3),
      ny.toFixed(3),
      ((x1 + x2) / 2).toFixed(1),
      ((y1 + y2) / 2).toFixed(1),
      Math.hypot(x2 - x1, y2 - y1).toFixed(1)
    ]
  }
};
var Table = class {
  constructor(element, stickyHead) {
    this.element = element;
    this.stickyHead = stickyHead;
    this.space = document.createElement("div");
    this.space.className = "space";
    element.append(this.space);
    element.addEventListener("scroll", () => this.render());
    element.addEventListener("click", (event) => {
      const row = event.target.closest("[data-line]");
      if (row !== null) {
        this.clicked(Number(row.dataset.line));
      }
    });
    new ResizeObserver(() => this.render()).observe(element);
  }
  element;
  stickyHead;
  lines = new Float64Array();
  selected = -1;
  columns = "ends";
  rows = [];
  space;
  /** Called with the line of a clicked row. */
  clicked = () => {
  };
  /** Show other lines: rows of x1, y1, x2, y2 and a normal. */
  setLines(lines) {
    this.lines = lines;
    this.selected = -1;
    this.space.style.height = `${lines.length / 6 * ROW_HEIGHT}px`;
    this.render();
  }
  /** State other columns, under the titles of `head`. */
  setColumns(columns, head2) {
    this.columns = columns;
    COLUMNS[columns].titles.forEach((title, at) => {
      head2.children[at + 1].textContent = title;
    });
    this.render();
  }
  /** Mark a line's row, or none with -1. */
  select(line) {
    this.selected = line;
    this.render();
  }
  /** Scroll so that a line's row is in view. */
  reveal(line) {
    const top = line * ROW_HEIGHT;
    const { scrollTop } = this.element;
    const clientHeight = this.element.clientHeight - (this.stickyHead?.offsetHeight ?? 0);
    if (top < scrollTop || top + ROW_HEIGHT > scrollTop + clientHeight) {
      this.element.scrollTop = top - (clientHeight - ROW_HEIGHT) / 2;
    }
    this.render();
  }
  render() {
    const { scrollTop } = this.element;
    const clientHeight = this.element.clientHeight - (this.stickyHead?.offsetHeight ?? 0);
    const count = this.lines.length / 6;
    const first = Math.max(0, Math.floor(scrollTop / ROW_HEIGHT) - 2);
    const end = Math.min(count, Math.ceil((scrollTop + clientHeight) / ROW_HEIGHT) + 2);
    const needed = Math.max(0, end - first);
    while (this.rows.length > needed) {
      this.rows.pop().remove();
    }
    while (this.rows.length < needed) {
      const row = document.createElement("div");
      row.className = "row";
      row.dataset.testid = "row";
      for (let cell2 = 0; cell2 < 7; cell2++) {
        row.append(document.createElement("span"));
      }
      this.rows.push(row);
      this.space.append(row);
    }
    this.rows.forEach((row, place2) => {
      const line = first + place2;
      const values = COLUMNS[this.columns].cells(
        this.lines.subarray(6 * line, 6 * line + 6)
      );
      row.dataset.line = String(line);
      row.style.top = `${line * ROW_HEIGHT}px`;
      row.setAttribute("aria-selected", String(line === this.selected));
      row.children[0].textContent = String(line);
      values.forEach((value, index) => {
        row.children[index + 1].textContent = value;
      });
    });
  }
};
var Rows = class {
  /**
   * @param box - Gets the titles and the list.
   * @param name - The rows' test id.
   * @param titles - One per cell.
   * @param cells - The texts of a row.
   * @param clicked - Called with the row that is clicked.
   */
  constructor(box, name, titles, cells, clicked = () => {
  }) {
    this.name = name;
    this.titles = titles;
    this.cells = cells;
    this.head.className = "list-head";
    for (const title of titles) {
      const cell2 = document.createElement("span");
      cell2.textContent = title;
      this.head.append(cell2);
    }
    this.list.className = "list";
    this.list.tabIndex = 0;
    this.space.className = "space";
    this.list.append(this.head, this.space);
    box.style.setProperty("--columns", String(titles.length));
    box.append(this.list);
    this.list.addEventListener("scroll", () => this.render());
    this.list.addEventListener("click", (event) => {
      const row = event.target.closest("[data-row]");
      if (row !== null) {
        clicked(Number(row.dataset.row));
      }
    });
    new ResizeObserver(() => this.render()).observe(this.list);
  }
  name;
  titles;
  cells;
  count = 0;
  marked = -1;
  rows = [];
  list = document.createElement("div");
  head = document.createElement("div");
  space = document.createElement("div");
  /**
   * Show this many rows, one of them marked or none with -1. A marked row is
   * brought into view when it becomes the marked one.
   */
  show(count, marked = -1) {
    this.count = count;
    this.space.style.height = `${count * ROW_HEIGHT}px`;
    if (marked !== this.marked && marked >= 0) {
      const top = marked * ROW_HEIGHT;
      const { scrollTop } = this.list;
      const clientHeight = this.list.clientHeight - this.head.offsetHeight;
      if (top < scrollTop || top + ROW_HEIGHT > scrollTop + clientHeight) {
        this.list.scrollTop = top - (clientHeight - ROW_HEIGHT) / 2;
      }
    }
    this.marked = marked;
    this.render();
  }
  render() {
    const { scrollTop } = this.list;
    const clientHeight = this.list.clientHeight - this.head.offsetHeight;
    const first = Math.max(0, Math.floor(scrollTop / ROW_HEIGHT) - 2);
    const inView = Math.ceil((scrollTop + clientHeight) / ROW_HEIGHT) + 2;
    const needed = Math.max(0, Math.min(this.count, inView) - first);
    while (this.rows.length > needed) {
      this.rows.pop().remove();
    }
    while (this.rows.length < needed) {
      const row = document.createElement("div");
      row.className = "row";
      row.dataset.testid = this.name;
      row.append(...this.titles.map(() => document.createElement("span")));
      this.rows.push(row);
      this.space.append(row);
    }
    this.rows.forEach((row, place2) => {
      const at = first + place2;
      row.dataset.row = String(at);
      row.style.top = `${at * ROW_HEIGHT}px`;
      row.setAttribute("aria-selected", String(at === this.marked));
      this.cells(at).forEach((text, cell2) => {
        row.children[cell2].textContent = text;
      });
    });
  }
};
var TABLE_HEAD_HTML = `      <div class="head" data-testid="table-head">
        <span>#</span><span>x1</span><span>y1</span><span>x2</span><span>y2</span>
        <span>length</span><span>angle</span>
      </div>
`;
var TABLE_STYLE = `
  .space { position: relative; }
  .head, .row {
    display: grid;
    grid-template-columns: 6ch repeat(6, minmax(0, 1fr));
    column-gap: 6px;
    height: 20px;
    line-height: 20px;
    padding: 0 8px;
    text-align: right;
    white-space: nowrap;
    font-variant-numeric: tabular-nums;
  }
  .head {
    font-weight: 600;
    color: var(--_muted);
    background: var(--_panel);
    border-bottom: 1px solid var(--_line);
    overflow: hidden;
  }
  .head, .table { scrollbar-gutter: stable; }
  .row { position: absolute; left: 0; right: 0; cursor: pointer; }
  .row:hover { background: var(--_panel); }
  .row[aria-selected="true"] {
    background: var(--_selected);
    box-shadow: inset 3px 0 #ff00ff;
  }
`;

// python/lsfm_analyzer/web/access.ts
var LOOPBACK = /* @__PURE__ */ new Set(["localhost", "127.0.0.1", "[::1]"]);
var PERMISSIONS = ["loopback-network", "local-network-access"];
async function permission() {
  for (const name of PERMISSIONS) {
    try {
      const status = await navigator.permissions.query({
        name
      });
      return status.state;
    } catch {
    }
  }
  return null;
}
async function refusal(url) {
  const server = new URL(url, location.href);
  if (server.host === location.host) {
    return null;
  }
  if (LOOPBACK.has(server.hostname) && !LOOPBACK.has(location.hostname)) {
    const state = await permission();
    if (state !== null && !window.isSecureContext) {
      return "the browser lets a page from another address reach the server on this computer only over https";
    }
    if (state === "denied") {
      return "the browser blocks this page from reaching this computer; allow its access to this computer in the site's settings";
    }
    if (state === "prompt") {
      return "this page has not been allowed to reach this computer; allow it when the browser asks";
    }
  }
  return `the server at ${server.host} did not let this page in; see that it runs and allows the origin ${location.origin}`;
}

// python/lsfm_analyzer/web/transport.ts
function webSocketTransport(url) {
  const socket = new WebSocket(url);
  socket.binaryType = "arraybuffer";
  const waiting = /* @__PURE__ */ new Map();
  let lastId = 0;
  let arriving = null;
  let reason = "the connection to the server is closed";
  const closed = () => new Error(`${reason}; reload the page`);
  let connected = false;
  const opened = new Promise((resolve, reject) => {
    socket.onopen = () => {
      connected = true;
      resolve();
    };
    const fail = () => {
      reject(closed());
      for (const entry of waiting.values()) {
        entry.reject(closed());
      }
      waiting.clear();
    };
    socket.onclose = (event) => {
      if (event.code === 1009) {
        reason = "the image is too large for the server";
      }
      if (connected) {
        fail();
        return;
      }
      void refusal(url).then((found) => {
        reason = found ?? reason;
      }).finally(fail);
    };
  });
  opened.catch(() => {
  });
  const followers = [];
  socket.onmessage = (event) => {
    if (typeof event.data === "string") {
      const header = JSON.parse(event.data);
      if (header.changed !== void 0 && header.id === void 0) {
        followers.forEach((changed) => changed(header));
        return;
      }
      arriving = { header, buffers: [] };
    } else {
      arriving?.buffers.push(event.data);
    }
    if (arriving === null) {
      return;
    }
    if (arriving.buffers.length === arriving.header.arrays.length) {
      const id = arriving.header.id;
      waiting.get(id)?.resolve(arriving);
      waiting.delete(id);
      arriving = null;
    }
  };
  return {
    close: () => socket.close(),
    follow: (changed) => {
      followers.push(changed);
    },
    async request(header, buffers = []) {
      await opened;
      if (socket.readyState !== WebSocket.OPEN) {
        throw closed();
      }
      const id = ++lastId;
      const answered = new Promise((resolve, reject) => {
        waiting.set(id, { resolve, reject });
      });
      socket.send(JSON.stringify({ header: { ...header, id }, buffers: buffers.length }));
      for (const buffer of buffers) {
        socket.send(buffer);
      }
      return answered;
    }
  };
}
function ownNotice(notice) {
  return notice.pair !== true && notice.side !== "right";
}
function bytesOf(buffer) {
  if (!ArrayBuffer.isView(buffer)) {
    return buffer;
  }
  const view = new Uint8Array(buffer.buffer, buffer.byteOffset, buffer.byteLength);
  return view.slice().buffer;
}
var MAX_SENT = 10 * 1024 * 1024 - 64 * 1024;
var MAX_UPLOAD = 128 * 1024 * 1024;
function inParts(buffers, size, send) {
  const total = buffers.reduce((sum, buffer2) => sum + buffer2.byteLength, 0);
  const parts = Math.ceil(total / size);
  let buffer = 0;
  let at = 0;
  for (let part = 0; part < parts; part++) {
    const bytes = new Uint8Array(Math.min(size, total - part * size));
    for (let filled = 0; filled < bytes.length; ) {
      const share = Math.min(bytes.length - filled, buffers[buffer].byteLength - at);
      bytes.set(new Uint8Array(buffers[buffer], at, share), filled);
      filled += share;
      at += share;
      if (at === buffers[buffer].byteLength) {
        buffer += 1;
        at = 0;
      }
    }
    send(bytes.buffer, part, parts);
  }
}
function widgetTransport(model) {
  const own = Math.random().toString(36).slice(2);
  const waiting = /* @__PURE__ */ new Map();
  let last = 0;
  const receive = (content, buffers) => {
    const resolve = waiting.get(content.id);
    if (resolve !== void 0) {
      waiting.delete(content.id);
      resolve({ header: content, buffers: buffers.map(bytesOf) });
    }
  };
  model.on("msg:custom", receive);
  return {
    request(header, buffers = []) {
      const size = buffers.reduce((sum, buffer) => sum + buffer.byteLength, 0);
      if (size > MAX_UPLOAD) {
        const [what, method] = header.op === "load_ground_truth" ? ["file", "load_ground_truth"] : ["image", "load_image"];
        const instead = header.op === "latex" ? "write the tables in Python with widget.session.latex()" : `load a larger ${what} in Python with widget.session.${method}()`;
        return Promise.reject(
          new Error(`a notebook takes an upload up to 128 MiB; ${instead}`)
        );
      }
      const id = `${own}:${++last}`;
      return new Promise((resolve) => {
        waiting.set(id, resolve);
        if (size <= MAX_SENT) {
          model.send({ ...header, id }, void 0, [...buffers]);
          return;
        }
        const sizes = buffers.map((buffer) => buffer.byteLength);
        inParts(buffers, MAX_SENT, (bytes, part, parts) => {
          const upload = part === 0 ? { part, parts, sizes } : { part, parts };
          const content = part === 0 ? { ...header, id, upload } : { id, upload };
          model.send(content, void 0, [bytes]);
        });
      });
    },
    sent: (id) => String(id).startsWith(`${own}:`),
    close: () => model.off("msg:custom", receive)
  };
}
function textOf(reply) {
  return new TextDecoder().decode(reply.buffers[0]);
}

// python/lsfm_analyzer/web/evaluation.ts
var CHECKS = {
  distance: { label: "distance (px)", start: 1.5, unit: " px" },
  angle: { label: "angle (°)", start: 4, unit: "°" },
  error: { label: "error (px)", start: 1, unit: " px" }
};
var CHECK_NAMES = Object.keys(CHECKS);
var PAIR_VALUES = {
  error: "error",
  angle: "angle (°)",
  length: "length difference",
  start: "start distance",
  end: "end distance"
};
var SHARES = { precision: "precision", recall: "recall", f1: "F1", sap: "sAP" };
var COUNTS = {
  true_positives: "true positives",
  false_positives: "false positives",
  false_negatives: "false negatives",
  truth_count: "truth lines"
};
var MAX_TRUTH_BYTES = 32 * 1024 * 1024;
var NORMALIZED = {
  image_width: 16384,
  image_height: 16384,
  reduced_scale: 16,
  offset: 0.5
};
var Evaluation = class {
  constructor(bench) {
    this.bench = bench;
    this.held = this.followTruth();
    this.scored = this.followScores();
    this.matched = this.followMatches();
    this.compared = this.followPair();
    this.buildTruth();
    this.buildScores();
    this.buildInspector();
    this.buildComparison();
    this.showTruth();
    this.showResults();
    this.showChosen();
  }
  bench;
  shown = false;
  truth = { images: [], image: null, rows: null };
  /** Counts the times the session may have been changed by another host. */
  reads = 0;
  /** The count of `reads` at which the ground truth shown was stated. */
  readAt = 0;
  normalized = { ...NORMALIZED };
  held;
  /** Counts the times the lines or the ground truth have become others. */
  stamp = 0;
  threshold = 5;
  scores = null;
  /** The threshold a person has asked for scores with, while they are due. */
  scoresWanted = null;
  /**
   * Whether a person has asked for scores, or for matches, of these lines and
   * this ground truth, refused or not: another value then measures again.
   */
  scoresAsked = false;
  matchesAsked = false;
  scored;
  checked = {};
  matches = null;
  /** The matches of the lines as they were before, where those are kept. */
  before = null;
  /** The changes of the errors, and the two sets they were worked out from. */
  gained = null;
  /** The checks a person has asked for matches with, while they are due. */
  matchWanted = null;
  matched;
  /** What was measured last, whose pairs color the lines. */
  last = "scores";
  /** The chosen truth line, or -1. */
  chosen = -1;
  pair = null;
  compared;
  truthList;
  matchList;
  oldList;
  newList;
  /** The tab is opened or closed. */
  open(shown) {
    this.shown = shown;
    this.draw();
    this.update();
  }
  /** What is known of the ground truth may not be the session's any more. */
  outdate() {
    this.reads += 1;
  }
  /** Ask for what is shown here and is not known. */
  update() {
    void this.held.update();
    void this.scored.update();
    void this.matched.update();
    void this.compared.update();
  }
  selectionChanged() {
    this.showPair();
    void this.compared.update();
  }
  /** The lines a click in the image can hit: those that are drawn. */
  pickable(lines) {
    if (!this.alone()) {
      return lines;
    }
    const kept = [...this.partners(), this.bench.selected()];
    const drawn = new Float64Array(lines.length).fill(NaN);
    for (const line of kept) {
      if (line >= 0) {
        drawn.set(lines.subarray(6 * line, 6 * line + 6), 6 * line);
      }
    }
    return drawn;
  }
  /**
   * Choose the truth line that a click hits, no farther than `nearest`; a click
   * on nothing at all unchooses.
   *
   * @returns Whether a truth line was chosen.
   */
  pick(x, y, reach, nearest) {
    const { rows } = this.truth;
    if (!this.shown || rows === null) {
      return false;
    }
    let hit = -1;
    let squared = reach * reach;
    for (let from = 0; from < rows.length; from += 4) {
      const away = distanceSquared(rows, from, x, y);
      const drawn = !this.alone() || from === 4 * this.chosen;
      if (drawn && away <= squared) {
        hit = from / 4;
        squared = away;
      }
    }
    if (hit >= 0 && Math.sqrt(squared) <= nearest) {
      this.choose(hit);
      return true;
    }
    if (hit < 0 && nearest === Infinity) {
      this.choose(-1);
    }
    return false;
  }
  /**
   * The lines are shown anew.
   *
   * @param other - Whether they are other lines, so that what was measured of
   *   the ones before does not hold.
   */
  follow(other) {
    if (other) {
      this.forget();
    }
    this.draw();
  }
  /** Enable what can measure now. */
  holdControls() {
    for (const name of ["evaluate", "match"]) {
      this.bench.find(name).disabled = !this.measurable();
    }
  }
  measurable() {
    const known = this.readAt === this.reads && this.truth.rows !== null;
    return known && this.bench.settled();
  }
  /**
   * Drop what was measured. While comparing, the matches are kept as those
   * before, and matching is due again with their checks.
   */
  forget() {
    this.stamp += 1;
    this.scores = null;
    this.scoresWanted = null;
    if (this.comparing() && (this.matches ?? this.before) !== null) {
      this.before = this.matches ?? this.before;
      this.matchWanted = this.checks();
    } else {
      this.matchWanted = null;
    }
    this.scoresAsked = false;
    this.matchesAsked = this.matchWanted !== null;
    this.matches = null;
    this.pair = null;
    this.showResults();
    this.showChosen();
  }
  alone() {
    const only = this.bench.find("alone").checked;
    return this.shown && only && this.chosen >= 0;
  }
  /** Choose a truth line, or none with -1. */
  choose(truth) {
    this.chosen = truth;
    this.showChosen();
    this.draw();
    void this.compared.update();
  }
  /** The matches of the chosen truth line: from which to before which. */
  range(truth) {
    const pairs = this.matches?.pairs ?? new Int32Array();
    const first = (wanted) => {
      let [low, high] = [0, pairs.length / 2];
      while (low < high) {
        const middle = low + high >> 1;
        if (pairs[2 * middle] < wanted) {
          low = middle + 1;
        } else {
          high = middle;
        }
      }
      return low;
    };
    return [first(truth), first(truth + 1)];
  }
  /** The lines that are partners of the chosen truth line. */
  partners() {
    if (this.chosen < 0) {
      return [];
    }
    if (this.matches !== null && this.last === "matches") {
      const [from, to] = this.range(this.chosen);
      return Array.from(
        { length: to - from },
        (_, at) => this.matches.pairs[2 * (from + at) + 1]
      );
    }
    const line = this.scores?.truthLine[this.chosen] ?? -1;
    return line < 0 ? [] : [line];
  }
  followTruth() {
    return new Latest({
      want: () => {
        if (!this.shown || this.readAt === this.reads) {
          return null;
        }
        return { header: { op: "ground_truth" }, key: String(this.reads) };
      },
      ask: (header) => this.bench.ask(header),
      show: (reply) => {
        this.take(reply);
        this.update();
      },
      clear: () => {
      },
      fail: (error) => this.bench.report(error),
      busy: (change) => this.bench.busy(change)
    });
  }
  buildScores() {
    const { find } = this.bench;
    const box = find("threshold-value");
    const input = control(box, "threshold", "match threshold (px)", "number", (value) => {
      this.threshold = Number(value);
      show2(input, this.threshold);
      if (this.scoresAsked) {
        this.evaluate();
      }
    });
    input.step = "any";
    show2(input, this.threshold);
    find("evaluate").addEventListener("click", () => this.evaluate());
    find("scores").replaceChildren(
      ...Object.entries({ ...SHARES, ...COUNTS }).flatMap(([name, label]) => {
        const term = document.createElement("dt");
        term.textContent = label;
        const value = document.createElement("dd");
        value.dataset.testid = `score-${name}`;
        return [term, value];
      })
    );
  }
  buildInspector() {
    const { find } = this.bench;
    const box = find("checks");
    for (const name of CHECK_NAMES) {
      const { label, start } = CHECKS[name];
      const row = document.createElement("div");
      row.className = "check-value";
      const on = document.createElement("input");
      on.type = "checkbox";
      on.checked = true;
      on.dataset.testid = `check-${name}`;
      on.setAttribute("aria-label", `check the ${name}`);
      row.append(on);
      const value = control(row, `match-${name}`, label, "number", (entered) => {
        show2(value, entered);
        this.matchAgain();
      });
      value.step = "any";
      show2(value, start);
      on.addEventListener("change", () => {
        value.disabled = !on.checked;
        this.matchAgain();
      });
      box.append(row);
      this.checked[name] = { on, value };
    }
    find("match").addEventListener("click", () => this.match());
    find("alone").addEventListener("change", () => this.draw());
    const fixed2 = (values, digits) => Array.from(values, (value) => value.toFixed(digits));
    this.truthList = new Rows(
      find("truth-list"),
      "truth-row",
      ["#", "x1", "y1", "x2", "y2", "length", "angle", "matches"],
      (at) => {
        const [x1, y1, x2, y2] = this.truth.rows.subarray(4 * at, 4 * at + 4);
        const angle = Math.atan2(y2 - y1, x2 - x1) * 180 / Math.PI;
        const [from, to] = this.range(at);
        const count = this.matches === null ? "–" : String(to - from);
        const length = Math.hypot(x2 - x1, y2 - y1);
        return [String(at), ...fixed2([x1, y1, x2, y2, length, angle], 1), count];
      },
      (at) => {
        this.choose(at);
        const [x1, y1, x2, y2] = this.truth.rows.subarray(4 * at, 4 * at + 4);
        this.bench.canvas.reveal((x1 + x2) / 2, (y1 + y2) / 2);
      }
    );
    this.matchList = new Rows(
      find("match-list"),
      "match-row",
      ["line", "error", "angle", "length", "start", "end"],
      (at) => {
        const match = this.range(this.chosen)[0] + at;
        const { pairs, values } = this.matches;
        const line = String(pairs[2 * match + 1]);
        return [line, ...fixed2(values.subarray(5 * match, 5 * match + 5), 2)];
      },
      (at) => {
        const match = this.range(this.chosen)[0] + at;
        this.bench.select(this.matches.pairs[2 * match + 1]);
      }
    );
    find("pair").replaceChildren(
      ...Object.entries(PAIR_VALUES).flatMap(([name, label]) => {
        const term = document.createElement("dt");
        term.textContent = label;
        const value = document.createElement("dd");
        value.dataset.testid = `pair-${name}`;
        return [term, value];
      })
    );
  }
  comparing() {
    return this.bench.find("compare").checked;
  }
  buildComparison() {
    const { find } = this.bench;
    const compare = find("compare");
    compare.addEventListener("change", () => {
      if (!compare.checked) {
        this.before = null;
      }
      this.showComparison();
    });
    const titles = ["truth", "line", "error", "angle", "length", "start", "end"];
    const cells = (matches, at) => [
      String(matches.pairs[2 * at]),
      String(matches.pairs[2 * at + 1]),
      ...Array.from(
        matches.values.subarray(5 * at, 5 * at + 5),
        (value) => value.toFixed(2)
      )
    ];
    this.oldList = new Rows(
      find("old-list"),
      "old-row",
      titles,
      (at) => cells(this.before, at),
      // the line may have another number by now
      (at) => this.choose(this.before.pairs[2 * at])
    );
    this.newList = new Rows(
      find("new-list"),
      "new-row",
      [...titles, "gain %"],
      (at) => {
        const gain = this.gains()?.[at];
        const stated3 = gain === void 0 ? "" : Number.isFinite(gain) ? gain.toFixed(1) : "–";
        return [...cells(this.matches, at), stated3];
      },
      (at) => {
        const [truth, line] = this.matches.pairs.subarray(2 * at, 2 * at + 2);
        this.choose(truth);
        this.bench.select(line);
      }
    );
    find("save-latex").addEventListener("click", () => void this.saveLatex());
  }
  /** Save the two sets of matches as the session writes them. */
  async saveLatex() {
    const { before, matches } = this;
    if (before === null || matches === null) {
      return;
    }
    try {
      const buffers = [before, matches].flatMap((set) => [
        set.values.slice().buffer,
        set.matched.slice().buffer
      ]);
      const reply = await this.bench.ask({ op: "latex" }, buffers);
      save("analysis.txt", textOf(reply), "text/plain");
    } catch (error) {
      this.bench.report(error);
    }
  }
  /**
   * How much each match's error has fallen in percent, row by row, or null
   * where the two sets are not of one size.
   */
  gains() {
    const { before, matches } = this;
    if (before === null || matches?.pairs.length !== before.pairs.length) {
      return null;
    }
    if (this.gained?.before !== before || this.gained.matches !== matches) {
      const values = Array.from({ length: matches.pairs.length / 2 }, (_, at) => {
        const [old, now] = [before.values[5 * at], matches.values[5 * at]];
        return (old - now) / old * 100;
      });
      this.gained = { before, matches, values };
    }
    return this.gained.values;
  }
  showComparison() {
    const { find } = this.bench;
    const { before, matches } = this;
    find("comparison").hidden = !this.comparing();
    this.oldList.show((before?.pairs.length ?? 0) / 2);
    this.newList.show((matches?.pairs.length ?? 0) / 2);
    find("save-latex").disabled = before === null || matches === null;
    find("comparison-note").textContent = before === null ? "Match, then change the lines: what matched before is kept here." : matches !== null && this.gains() === null ? "The two sets differ in size, so no percentage is given." : "";
  }
  /** The checks as the controls state them. */
  checks() {
    return Object.fromEntries(
      CHECK_NAMES.map((name) => {
        const { on, value } = this.checked[name];
        return [name, on.checked ? Number(value.dataset.value) : null];
      })
    );
  }
  match() {
    this.bench.clearError();
    this.matches = null;
    this.matchWanted = this.checks();
    this.matchesAsked = true;
    this.last = "matches";
    this.matched.forget();
    this.showResults();
    this.showChosen();
    this.draw();
    this.update();
  }
  /** Match again with other checks, where matches have been asked for. */
  matchAgain() {
    if (this.matchesAsked) {
      this.match();
    }
  }
  followMatches() {
    return new Latest({
      want: () => {
        const checks = this.matchWanted;
        const due = checks !== null && this.matches === null;
        if (!this.shown || !due || !this.measurable()) {
          return null;
        }
        const header = { op: "match_ground_truth", ...checks };
        return { header, key: JSON.stringify([this.stamp, checks]) };
      },
      ask: (header) => this.bench.ask(header),
      show: ({ buffers }) => {
        this.matches = {
          checks: this.matchWanted,
          pairs: new Int32Array(buffers[0]),
          values: new Float64Array(buffers[1]),
          lines: this.bench.lines(),
          matched: new Float64Array(buffers[2])
        };
        this.last = "matches";
        this.showResults();
        this.showChosen();
        this.draw();
      },
      clear: () => {
      },
      fail: (error) => {
        this.matchWanted = null;
        this.bench.report(error);
      },
      busy: (change) => this.bench.busy(change)
    });
  }
  followPair() {
    return new Latest({
      want: () => {
        const truth = this.chosen;
        const line = this.bench.selected();
        if (!this.shown || truth < 0 || line < 0 || !this.measurable()) {
          return null;
        }
        const header = { op: "compare_to_truth", truth, line };
        return { header, truth, line, key: JSON.stringify([this.stamp, truth, line]) };
      },
      ask: (header) => this.bench.ask(header),
      show: ({ buffers }, { truth, line }) => {
        this.pair = { truth, line, values: new Float64Array(buffers[0]) };
        this.showPair();
      },
      clear: () => {
        this.pair = null;
        this.showPair();
      },
      fail: (error) => {
        this.pair = null;
        this.showPair();
        this.bench.report(error);
      },
      busy: (change) => this.bench.busy(change)
    });
  }
  /** State the matches, and which truth line is chosen. */
  showChosen() {
    const { find } = this.bench;
    const count = (this.truth.rows?.length ?? 0) / 4;
    this.truthList.show(count, this.chosen);
    const [from, to] = this.chosen < 0 ? [0, 0] : this.range(this.chosen);
    this.matchList.show(to - from);
    find("match-count").textContent = this.matches === null ? "" : `${this.matches.pairs.length / 2} matches`;
    find("matched-caption").textContent = this.chosen < 0 ? "Choose a truth line in the list or in the image." : `Matches of truth line ${this.chosen}`;
    this.showPair();
    this.showComparison();
  }
  showPair() {
    const { find } = this.bench;
    const line = this.bench.selected();
    const pair = this.pair;
    const current = pair !== null && pair.truth === this.chosen && pair.line === line;
    find("pair").hidden = !current;
    find("pair-caption").textContent = current ? `Truth line ${pair.truth} and line ${pair.line}` : "Choose a truth line and a line to compare them.";
    if (current) {
      Object.keys(PAIR_VALUES).forEach((name, at) => {
        find(`pair-${name}`).textContent = pair.values[at].toFixed(3);
      });
    }
  }
  evaluate() {
    this.bench.clearError();
    this.scores = null;
    this.scoresWanted = this.threshold;
    this.scoresAsked = true;
    this.last = "scores";
    this.scored.forget();
    this.showResults();
    this.draw();
    this.update();
  }
  followScores() {
    return new Latest({
      want: () => {
        const threshold = this.scoresWanted;
        const due = threshold !== null && this.scores === null;
        if (!this.shown || !due || !this.measurable()) {
          return null;
        }
        const header = { op: "evaluate", threshold };
        return { header, key: JSON.stringify([this.stamp, threshold]) };
      },
      ask: (header) => this.bench.ask(header),
      show: ({ header, buffers }, { header: asked }) => {
        this.scores = {
          header,
          threshold: Number(asked.threshold),
          lineTruth: new Int32Array(buffers[0]),
          truthLine: new Int32Array(buffers[1])
        };
        this.last = "scores";
        this.showResults();
        this.showChosen();
        this.draw();
      },
      clear: () => {
      },
      fail: (error) => {
        this.scoresWanted = null;
        this.bench.report(error);
      },
      busy: (change) => this.bench.busy(change)
    });
  }
  /** State the scores and what the colors in the image mean. */
  showResults() {
    const { find } = this.bench;
    const scores = this.scores;
    find("scores").hidden = scores === null;
    const colors = this.colors();
    find("legend").hidden = colors === null;
    find("legend-text").textContent = colors?.legend ?? "";
    if (scores === null) {
      return;
    }
    for (const name of Object.keys(SHARES)) {
      find(`score-${name}`).textContent = Number(scores.header[name]).toFixed(3);
    }
    for (const name of Object.keys(COUNTS)) {
      find(`score-${name}`).textContent = String(scores.header[name]);
    }
  }
  /** Which pairs color the lines, and what says so; null where none do. */
  colors() {
    const { last, scores, matches } = this;
    if (last === "scores" && scores !== null) {
      const truthLine = scores.truthLine;
      return {
        from: last,
        missed: Uint8Array.from(truthLine, (line) => line < 0 ? 1 : 0),
        unmatched: Uint8Array.from(scores.lineTruth, (truth) => truth < 0 ? 1 : 0),
        legend: `Colors: the pairs of the scores, one to one, within ${scores.threshold} px mean distance of the end points.`
      };
    }
    if (last === "matches" && matches !== null) {
      const missed = new Uint8Array((this.truth.rows?.length ?? 0) / 4).fill(1);
      const unmatched = new Uint8Array(matches.lines.length / 6).fill(1);
      for (let at = 0; at < matches.pairs.length; at += 2) {
        missed[matches.pairs[at]] = 0;
        unmatched[matches.pairs[at + 1]] = 0;
      }
      const set = CHECK_NAMES.filter((name) => matches.checks[name] !== null).map(
        (name) => `${name} ${matches.checks[name]}${CHECKS[name].unit}`
      );
      return {
        from: last,
        missed,
        unmatched,
        legend: `Colors: the inspector's matches, within ${set.join(", ")}.`
      };
    }
    return null;
  }
  buildTruth() {
    const { find } = this.bench;
    const normalized = find("truth-normalized");
    const values = find("truth-normalized-values");
    normalized.addEventListener("change", () => values.hidden = !normalized.checked);
    for (const name of Object.keys(NORMALIZED)) {
      const input = control(values, `truth-${name}`, name, "number", (value) => {
        this.normalized[name] = Number(value);
        show2(input, this.normalized[name]);
      });
      input.step = "any";
      show2(input, this.normalized[name]);
    }
    const file = find("truth-file");
    file.addEventListener("change", () => {
      const chosen = file.files?.[0];
      file.value = "";
      if (chosen !== void 0) {
        void this.load(chosen);
      }
    });
    const image = find("truth-image");
    image.addEventListener("change", () => {
      const name = this.truth.images[Number(image.value)];
      if (image.value !== "" && name !== void 0) {
        void this.change({ op: "select_ground_truth", name });
      }
    });
    find("truth-clear").addEventListener("click", () => {
      void this.change({ op: "clear_ground_truth" });
    });
  }
  async load(file) {
    if (file.size > MAX_TRUTH_BYTES) {
      this.bench.clearError();
      const most = `${MAX_TRUTH_BYTES / 1024 / 1024} MiB`;
      this.bench.report(
        new Error(`the ground truth file is larger than ${most}, the most that is read`)
      );
      return;
    }
    const header = { op: "load_ground_truth" };
    if (this.bench.find("truth-normalized").checked) {
      header.normalized = { ...this.normalized };
    }
    await this.change(header, file);
  }
  /** Change the session's ground truth and show what it is then. */
  async change(header, file) {
    this.bench.clearError();
    this.bench.busy(1);
    try {
      const buffers = file === void 0 ? [] : [await file.arrayBuffer()];
      this.take(await this.bench.ask(header, buffers));
    } catch (error) {
      this.bench.report(error);
      this.showTruth();
    } finally {
      this.bench.busy(-1);
      this.update();
    }
  }
  /** Show the ground truth that an answer about it states. */
  take({ header, buffers }) {
    this.readAt = this.reads;
    const truth = {
      images: header.images,
      image: header.image,
      rows: header.truth_count === null ? null : new Float64Array(buffers[0])
    };
    if (!sameTruth(truth, this.truth)) {
      this.truth = truth;
      this.chosen = -1;
      this.matches = this.before = null;
      this.matchWanted = null;
      this.forget();
    }
    this.truth = truth;
    this.showTruth();
    this.showChosen();
    this.holdControls();
    this.draw();
  }
  /** Let the controls state the ground truth that is known. */
  showTruth() {
    const { find } = this.bench;
    const { images, image, rows } = this.truth;
    const select = find("truth-image");
    const options = images.map(
      (name, at) => new Option(name === "" ? "(no name)" : name, String(at))
    );
    if (image === null) {
      options.unshift(new Option("choose an image", ""));
    }
    select.replaceChildren(...options);
    select.value = image === null ? "" : String(images.indexOf(image));
    find("truth-image-row").hidden = images.length === 0;
    find("truth-clear").disabled = images.length === 0;
    const count = rows === null ? 0 : rows.length / 4;
    find("truth-count").textContent = images.length === 0 ? "No ground truth is loaded." : rows === null ? "Choose the image of the ground truth." : `${count} truth ${count === 1 ? "line" : "lines"}`;
  }
  /** Give the canvas what it draws of the ground truth. */
  draw() {
    const { rows } = this.truth;
    const { canvas } = this.bench;
    if (!this.shown || rows === null) {
      canvas.setOverlay(null);
      canvas.coloredBy(null);
      return;
    }
    const colors = this.colors();
    canvas.setOverlay({
      truth: new Float32Array(rows),
      missed: colors?.missed ?? null,
      unmatched: colors?.unmatched ?? null,
      chosen: this.chosen < 0 ? null : { truth: this.chosen, partners: this.partners() },
      alone: this.alone()
    });
    canvas.coloredBy(colors?.from ?? null);
  }
};
function sameTruth(first, second) {
  return first.image === second.image && JSON.stringify(first.images) === JSON.stringify(second.images) && first.rows === null === (second.rows === null) && sameNumbers(first.rows ?? [], second.rows ?? []);
}
var EVALUATION_HTML = `      <fieldset>
        <legend>Ground truth</legend>
        <input type="file" accept=".csv,.txt,text/csv,text/plain"
          aria-label="Ground truth file" data-testid="truth-file">
        <label class="check">
          <input type="checkbox" data-testid="truth-normalized"> normalized coordinates
        </label>
        <div data-testid="truth-normalized-values" hidden></div>
        <label data-testid="truth-image-row" hidden>
          image <select data-testid="truth-image"></select>
        </label>
        <div class="buttons">
          <span data-testid="truth-count"></span>
          <button type="button" data-testid="truth-clear">Clear</button>
        </div>
      </fieldset>
      <div data-testid="legend" hidden>
        <div data-testid="legend-text"></div>
        <div class="legend">
          <span><i style="background: #2fdc5a"></i>line with a partner</span>
          <span><i style="background: #ff5252"></i>line without a partner</span>
          <span><i style="background: #4da3ff"></i>truth line with a partner</span>
          <span><i style="background: #fff03c"></i>truth line missed</span>
        </div>
      </div>
      <fieldset>
        <legend>Scores ${guideButton("scores")}</legend>
        <div data-testid="threshold-value"></div>
        <button type="button" class="primary" data-testid="evaluate">Evaluate</button>
        <dl class="properties" data-testid="scores" hidden></dl>
      </fieldset>
      <fieldset>
        <legend>Ground Truth Inspector ${guideButton("inspector")}</legend>
        <div data-testid="checks"></div>
        <div class="buttons">
          <button type="button" data-testid="match">Match</button>
          <span data-testid="match-count"></span>
        </div>
        <div data-testid="truth-list"></div>
        <div data-testid="matched-caption"></div>
        <div data-testid="match-list"></div>
        <label class="check">
          <input type="checkbox" data-testid="alone"> highlighted only
        </label>
      </fieldset>
      <fieldset>
        <legend>Truth line and line</legend>
        <div data-testid="pair-caption"></div>
        <dl class="properties" data-testid="pair" hidden></dl>
      </fieldset>
      <fieldset>
        <legend>Comparison</legend>
        <label class="check">
          <input type="checkbox" data-testid="compare"> compare with before a change
        </label>
        <div data-testid="comparison" hidden>
          <div>Before the change</div>
          <div data-testid="old-list"></div>
          <div>After it</div>
          <div data-testid="new-list"></div>
          <div data-testid="comparison-note"></div>
          <button type="button" data-testid="save-latex">Save LaTeX</button>
        </div>
      </fieldset>
`;
var EVALUATION_STYLE = `
  .legend { display: flex; flex-wrap: wrap; gap: 2px 12px; margin: 4px 0; }
  .legend i { display: inline-block; width: 14px; height: 3px; margin-right: 4px; }
  .legend i { vertical-align: middle; }
  .list { max-height: 119px; overflow: auto; scrollbar-gutter: stable; }
  .list .row, .list-head {
    grid-template-columns: repeat(var(--columns), minmax(0, 1fr));
    column-gap: 4px;
    padding: 0 2px;
    font-size: 11px;
  }
  .list-head { display: grid; height: 18px; text-align: right; font-weight: 600; }
  .list-head { position: sticky; top: 0; z-index: 1; background: var(--_bg); }
  .list-head { color: var(--_muted); border-bottom: 1px solid var(--_line); }
  .check-value { display: flex; align-items: center; gap: 6px; }
  .check-value label { flex: 1; }
  .check-value > input { margin: 0; }
`;

// python/lsfm_analyzer/web/link.ts
var SessionLink = class {
  /**
   * @param transport - Reaches the session, or null for a link that only holds
   *   what `give` hands to it.
   */
  constructor(transport) {
    this.transport = transport;
    transport?.follow?.((notice) => {
      if (ownNotice(notice) && (this.views.size > 0 || this.opened !== null)) {
        this.sync(notice.edited === true);
      }
    });
  }
  transport;
  /** The lines, six numbers each. */
  lines = new Float64Array();
  /** Whether the session holds lines. */
  detected = false;
  /** The prepared image, null while there is none. */
  image = null;
  /** Counts the images, to tell what belongs to which. */
  version = 0;
  /** Counts the detections and readings, after which layers are others. */
  generation = 0;
  /** The names of the layers of the chosen detector. */
  layers = [];
  /** The selected line, -1 for none. */
  selected = -1;
  /** The layer shown, "image" or one of `layers`. */
  layer = "image";
  /** Where the cross-section lies, as a share of the selected line's length. */
  position = 0.5;
  /** Where the cross-section lies in the image, as the profile's view has it. */
  mark = null;
  /** The names of the session's steps, the oldest first. */
  steps = [];
  /** What a view draws over the picture, such as ground truth; null for none. */
  overlay = null;
  /** What the colors of the lines come from, or null where they have none. */
  coloredBy = null;
  /** The point that a view has asked to be brought into view. */
  revealed = [0, 0];
  picker = null;
  /** What tools draw over the picture, by the view that was told of it. */
  marked = /* @__PURE__ */ new Map();
  /** The message of the request that has failed, or "". */
  error = "";
  listener = {};
  pending = 0;
  /** The changes that wait for one another, so that each reads the last one. */
  queue = Promise.resolve();
  views = /* @__PURE__ */ new Set();
  pictures = null;
  /** Whether a change that is told of is being read. */
  syncing = false;
  /** The read that is due: whether it keeps the selection, and detects. */
  due = null;
  /** The read a view asks for when it first binds. */
  opened = null;
  /** Whether the views can change the session. */
  get live() {
    return this.transport !== null;
  }
  /** Hand over an image and lines, without a session. */
  give(image, lines) {
    this.image = image;
    this.version += 1;
    this.take(lines, false);
    this.tell("image");
    this.tell("lines");
  }
  /**
   * Call `view` on each change.
   *
   * @returns What stops the calls.
   */
  subscribe(view) {
    this.views.add(view);
    return () => this.views.delete(view);
  }
  /** Send a request; a refused one throws the core's message. */
  async ask(header, buffers) {
    if (this.transport === null) {
      throw new Error("these views have no session");
    }
    const reply = await this.transport.request(header, buffers);
    if (reply.header.status === "error") {
      throw new Error(String(reply.header.error));
    }
    return reply;
  }
  /** Whether a request that changes what is shown is unanswered. */
  busy() {
    return this.pending > 0 || this.syncing;
  }
  /**
   * Read the session for the first view, and detect where it holds an image and
   * no lines; later views share what is there.
   */
  open() {
    this.opened ??= this.run(() => this.read(false, true));
    return this.opened;
  }
  /**
   * Read the session anew, which something else has changed.
   *
   * @param edited - Whether the selection stays while the number of lines does.
   * @param detects - Whether to detect where there is an image and no lines,
   *   which the kernel's refresh asks for.
   */
  sync(edited, detects = false) {
    this.due = {
      edited: edited && (this.due?.edited ?? true),
      detects: detects || (this.due?.detects ?? false)
    };
    if (!this.syncing) {
      void this.follow();
    }
  }
  /** Load an image file or the bytes of one, and detect. */
  load(data) {
    return this.run(async () => {
      await this.ask({ op: "load_image" }, [data]);
      await this.read(false, true);
    });
  }
  detect() {
    return this.queued(() => this.detectNow());
  }
  /**
   * Send the requests that change the session's settings, one after the other,
   * then read it and detect where the change has dropped the lines.
   */
  change(requests) {
    return this.queued(async () => {
      try {
        for (const header of requests) {
          await this.ask(header);
        }
      } finally {
        await this.read(false, true);
      }
    });
  }
  /** Send a request that changes lines, then read what has become of them. */
  apply(header) {
    return this.queued(async () => {
      try {
        await this.ask(header);
      } finally {
        await this.read(true, false);
      }
    });
  }
  /** Draw something over the picture in every view of the lines. */
  setOverlay(overlay) {
    if (overlay !== null || this.overlay !== null) {
      this.overlay = overlay;
      this.tell("overlay");
    }
  }
  /** The marks of all tools, which the views of the lines draw. */
  get marks() {
    return [...this.marked.values()].flat();
  }
  /** Draw these marks in every view of the lines, in place of `from`'s last. */
  setMarks(from, marks) {
    if (marks.length === 0 && !this.marked.has(from)) {
      return;
    }
    if (marks.length === 0) {
      this.marked.delete(from);
    } else {
      this.marked.set(from, marks);
    }
    this.tell("marks");
  }
  /** State what the lines' colors come from, or with null that they have none. */
  setColoredBy(from) {
    if (from !== this.coloredBy) {
      this.coloredBy = from;
      this.tell("overlay");
    }
  }
  /** Ask every view of the lines to bring a point into view. */
  reveal(x, y) {
    this.revealed = [x, y];
    this.tell("reveal");
  }
  /** Set the end points of a line, as a step of the session. */
  setLine(line, ends) {
    return this.run(async () => {
      const reply = await this.ask({ op: "set_line", line, endpoints: ends });
      this.take(new Float64Array(reply.buffers[0]), true);
      this.steps = reply.header.steps ?? [];
      this.tell("lines");
    });
  }
  /**
   * Select a line, or none with -1.
   *
   * @param person - Whether a person did, of which the host is told.
   */
  select(line, person) {
    const known = Number.isInteger(line) && line >= 0 && line < this.lines.length / 6;
    const chosen = known ? line : -1;
    if (chosen === this.selected) {
      return;
    }
    this.selected = chosen;
    this.tell("selected");
    if (person) {
      this.listener.selected?.(chosen, this.row(chosen));
    }
  }
  /** Show the prepared image, "image", or a layer of the last detection. */
  show(layer) {
    if (layer !== this.layer) {
      this.layer = layer;
      this.tell("layer");
    }
  }
  /** Move the cross-section along the selected line, from 0 to 1. */
  place(position) {
    const held = Math.min(1, Math.max(0, position));
    if (held !== this.position) {
      this.position = held;
      this.tell("position");
    }
  }
  /** Mark where the cross-section lies, x1, y1, x2, y2, or nothing with null. */
  setMark(mark) {
    if (mark?.join() !== this.mark?.join()) {
      this.mark = mark;
      this.tell("mark");
    }
  }
  /** The image or the layer that is shown, fetched once for all views. */
  async picture() {
    const name = this.detected ? this.layer : "image";
    if (name === "image") {
      return this.image;
    }
    const key = `${this.version}:${this.generation}:${name}`;
    if (this.pictures?.key !== key) {
      const image = this.ask({ op: "layer_image", layer: name }).then(
        (reply) => grayOf(reply, 0)
      );
      this.pictures = { key, image };
      image.catch(() => this.pictures = null);
    }
    return this.pictures.image;
  }
  row(line) {
    return line < 0 ? [] : Array.from(this.lines.subarray(6 * line, 6 * line + 6));
  }
  tell(what) {
    for (const view of this.views) {
      view(what);
    }
  }
  /** Do something that changes what is shown, and report its failure. */
  async run(work) {
    this.error = "";
    this.pending += 1;
    this.tell("status");
    try {
      await work();
    } catch (error) {
      this.error = error instanceof Error ? error.message : String(error);
    } finally {
      this.pending -= 1;
      this.tell("status");
    }
  }
  /** Run `work` once the changes before it are done; busy until then. */
  queued(work) {
    this.pending += 1;
    this.tell("status");
    const done = this.queue.then(() => this.run(work));
    this.queue = done.then(() => {
      this.pending -= 1;
      this.tell("status");
    });
    return this.queue;
  }
  async follow() {
    this.syncing = true;
    this.tell("status");
    while (this.due !== null) {
      const { edited, detects } = this.due;
      this.due = null;
      await this.run(() => this.read(edited, detects));
    }
    this.syncing = false;
    this.tell("status");
  }
  /**
   * Read what the session holds.
   *
   * @param edited - Whether the selection stays while the number of lines does.
   * @param detects - Whether to detect where there is an image and no lines.
   */
  async read(edited, detects) {
    const [layers, picture, found] = await Promise.all([
      this.ask({ op: "layers" }),
      // refused where no image is loaded, which is no error here
      this.transport.request({ op: "prepared_image" }),
      this.ask({ op: "lines" })
    ]);
    this.layers = layers.header.layers.map((one) => one.name);
    if (this.layer !== "image" && !this.layers.includes(this.layer)) {
      this.layer = "image";
    }
    if (picture.header.status === "ok") {
      const image = grayOf(picture, 0);
      if (!sameGray(this.image, image)) {
        this.image = image;
        this.version += 1;
      }
    }
    this.generation += 1;
    this.steps = found.header.steps ?? [];
    this.take(
      found.header.lines === null ? null : new Float64Array(found.buffers[0]),
      edited
    );
    this.tell("image");
    if (detects && this.image !== null && !this.detected) {
      await this.detectNow();
    } else {
      this.tell("lines");
    }
  }
  async detectNow() {
    const reply = await this.ask({ op: "detect", layers: [] });
    if (reply.header.status === "superseded") {
      return;
    }
    this.generation += 1;
    this.steps = [];
    this.take(new Float64Array(reply.buffers[0]), false);
    this.tell("lines");
    this.listener.detected?.(this.lines.length / 6);
  }
  /** Take other lines, and keep the selection where it still names its line. */
  take(lines, edited) {
    const next = lines ?? new Float64Array();
    const same = sameNumbers(next, this.lines);
    const kept = same || edited && next.length === this.lines.length;
    const moved = !same && kept && this.selected >= 0 && !sameRow(this.lines, next, this.selected);
    this.lines = next;
    this.detected = lines !== null;
    if (this.selected >= 0 && !kept) {
      this.selected = -1;
      this.tell("selected");
      this.listener.selected?.(-1, []);
    } else if (moved) {
      this.listener.selected?.(this.selected, this.row(this.selected));
    }
  }
};

// python/lsfm_analyzer/web/profile.ts
var PROFILE = { range: 5, per: 1, step: 1, interpolation: "bilinear" };
var PROFILE_BOUNDS = { range: [1, 50], per: [1, 40], step: [0.1, 1e3] };
var MAX_ALONG = 1e4;
function plotFrame(element, values, held = null) {
  const ratio = window.devicePixelRatio;
  const width = element.clientWidth;
  const height = element.clientHeight;
  element.width = Math.round(width * ratio);
  element.height = Math.round(height * ratio);
  const context = element.getContext("2d");
  context.scale(ratio, ratio);
  let lowest = Infinity;
  let highest = -Infinity;
  for (const value of values) {
    if (Number.isFinite(value)) {
      lowest = Math.min(lowest, value);
      highest = Math.max(highest, value);
    }
  }
  if (held !== null) {
    [lowest, highest] = held;
  }
  if (lowest > highest || width === 0) {
    return null;
  }
  const range = highest - lowest || 1;
  const left = 48;
  const right = width - 8;
  const bottom = height - 18;
  const y = (value) => bottom - (value - lowest) * (bottom - 8) / range;
  context.strokeStyle = PLOT.grid;
  context.strokeRect(left, 8, right - left, bottom - 8);
  context.fillStyle = PLOT.text;
  context.font = "11px system-ui, sans-serif";
  context.textAlign = "right";
  context.fillText(short(highest), left - 4, 16);
  context.fillText(short(lowest), left - 4, bottom);
  context.textAlign = "center";
  return { context, left, right, bottom, height, y, bounds: [lowest, highest] };
}
function curve(context, values, x, y, color) {
  context.strokeStyle = color;
  context.lineWidth = 2;
  context.beginPath();
  let drawing = false;
  values.forEach((value, index) => {
    if (Number.isFinite(value)) {
      context[drawing ? "lineTo" : "moveTo"](x(index), y(value));
    }
    drawing = Number.isFinite(value);
  });
  context.stroke();
}
function drawProfile(element, plot, cross, shown, held) {
  const { offsets, mean, deviation } = plot ?? {
    offsets: [],
    mean: new Float64Array(),
    deviation: new Float64Array()
  };
  const around = shown ? [-1, 1].flatMap(
    (side) => Array.from(mean, (value, index) => value + side * deviation[index])
  ) : Array.from(mean);
  const frame = plotFrame(element, [...around, ...cross ?? []], held);
  if (frame === null) {
    return null;
  }
  const { context, left, right, bottom, height, y } = frame;
  const first = offsets[0];
  const span = offsets[offsets.length - 1] - first || 1;
  const at = (offset) => left + (offset - first) * (right - left) / span;
  const x = (index) => at(offsets[index]);
  const ticks2 = /* @__PURE__ */ new Set([first, offsets[offsets.length - 1]]);
  if (first <= 0 && offsets[offsets.length - 1] >= 0) {
    ticks2.add(0);
    context.strokeStyle = PLOT.grid;
    context.beginPath();
    context.moveTo(at(0), 8);
    context.lineTo(at(0), bottom);
    context.stroke();
  }
  for (const offset of ticks2) {
    context.fillText(String(offset), at(offset), height - 4);
  }
  context.save();
  context.beginPath();
  context.rect(left, 8, right - left, bottom - 8);
  context.clip();
  context.fillStyle = PLOT.band;
  for (let index = 0; shown && index + 1 < mean.length; index++) {
    if (!Number.isFinite(mean[index]) || !Number.isFinite(mean[index + 1])) {
      continue;
    }
    context.beginPath();
    context.moveTo(x(index), y(mean[index] + deviation[index]));
    context.lineTo(x(index + 1), y(mean[index + 1] + deviation[index + 1]));
    context.lineTo(x(index + 1), y(mean[index + 1] - deviation[index + 1]));
    context.lineTo(x(index), y(mean[index] - deviation[index]));
    context.fill();
  }
  curve(context, mean, x, y, PLOT.curve);
  if (cross !== null) {
    curve(context, cross, x, y, PLOT.second);
  }
  context.restore();
  return [...frame.bounds];
}
function drawAlong(element, along, share) {
  const frame = plotFrame(element, along?.values ?? []);
  if (frame === null || along === null) {
    return;
  }
  const { context, left, right, bottom, height, y } = frame;
  const { values, step, length } = along;
  const at = (position) => left + position / length * (right - left);
  context.fillText("0", left, height - 4);
  context.textAlign = "right";
  context.fillText(`${short(length)} px`, right, height - 4);
  curve(context, values, (index) => at(index * step), y, PLOT.curve);
  context.strokeStyle = PLOT.second;
  context.lineWidth = 1;
  context.beginPath();
  context.moveTo(at(share * length), 8);
  context.lineTo(at(share * length), bottom);
  context.stroke();
}
var PROFILE_HTML = `        ${guideButton("line-profile", true)}
        <figcaption data-testid="caption">Select a line to see its profile.</figcaption>
        <div class="values" data-testid="profile-values" hidden></div>
        <canvas data-testid="profile"></canvas>
        <canvas data-testid="along" hidden></canvas>
        <div class="position" data-testid="position-row" hidden>
          <input type="range" min="0" max="1000" value="500" data-testid="position"
            aria-label="Position along the line">
          <output data-testid="value-at"></output>
        </div>
`;
var PROFILE_STYLE = `
  .position { padding: 2px 8px 4px; }
  .position input { flex: 1; min-width: 0; margin: 0; }
  .position output { min-width: 17ch; font-variant-numeric: tabular-nums; }
`;
var ProfileView = class {
  constructor(find, host) {
    this.find = find;
    this.host = host;
    this.canvas = find("profile");
    this.along = find("along");
    this.full = find("full");
    this.crossSection = this.followCross();
    this.build();
    this.observer = new ResizeObserver(() => this.draw());
    this.observer.observe(this.canvas);
    this.observer.observe(this.along);
  }
  find;
  host;
  canvas;
  along;
  full;
  values = { ...PROFILE };
  /** How the plot across a line is drawn. */
  look = { deviation: true, autofit: true };
  /** The values the axis across a line spans, kept while it does not fit. */
  bounds = null;
  /** The position of the cross-section, as a share of the line's length. */
  share = 0.5;
  plot = null;
  cross = null;
  crossSection;
  /** Counts the profiles asked for, so that a late answer is dropped. */
  asked = 0;
  /** A handed over profile, which is shown instead of a session's. */
  given = false;
  observer;
  /** Whether the full profile is asked for. */
  get inFull() {
    return this.full.checked;
  }
  /** Ask for the full profile, or stop, as the box does. */
  setFull(full) {
    this.full.checked = full;
    if (this.given) {
      return;
    }
    this.lay(full);
    void this.show();
  }
  /** Show the controls and the plot of the full profile, or hide them. */
  lay(full) {
    this.find("profile-values").hidden = !full;
    this.along.hidden = !full;
    this.find("position-row").hidden = !full;
  }
  /** Move the cross-section to a share of the line's length. */
  place(share) {
    if (share === this.share) {
      return;
    }
    this.share = share;
    const position = this.find("position");
    position.value = String(Math.round(share * Number(position.max)));
    this.moved();
  }
  /** Draw the profile of the selected line across what is shown. */
  async show() {
    if (this.given) {
      return;
    }
    const asked = ++this.asked;
    const line = this.host.selected();
    const layer = this.host.layer();
    this.showMark();
    if (this.host.covered()) {
      if (this.plot !== null && this.plot.line !== line) {
        this.clear();
      } else {
        void this.crossSection.update();
      }
      return;
    }
    if (line < 0 || layer === "") {
      this.clear();
      return;
    }
    const sampled = this.sampled();
    const offsets = this.offsets();
    const { step } = this.values;
    const full = this.full.checked;
    const length = this.length();
    const count = Math.floor(length / step + 1e-9) + 1;
    const spaced = count > MAX_ALONG ? length / (MAX_ALONG - 1) : step;
    this.host.countFetching(1);
    try {
      const [across, along] = await Promise.all([
        this.host.ask({ op: "profile", ...sampled, offsets, step }),
        full ? this.host.ask({
          op: "line_samples",
          ...sampled,
          positions: Array.from(
            { length: Math.min(count, MAX_ALONG) },
            (_, at) => at * spaced
          ),
          offsets: [0]
        }) : null
      ]);
      if (asked !== this.asked) {
        return;
      }
      const mean = new Float64Array(across.buffers[0]);
      const deviation = new Float64Array(across.buffers[1]);
      const values = along && new Float64Array(along.buffers[0]);
      this.plot = {
        line,
        offsets,
        mean,
        deviation,
        along: values && { values, step: spaced, length }
      };
      this.find("caption").textContent = `Line ${line} across ${layer}: mean and deviation`;
      Object.assign(this.canvas.dataset, {
        line,
        layer,
        offsets: offsets.join(),
        mean: mean.join()
      });
      if (values) {
        Object.assign(this.along.dataset, { line, layer, values: values.join() });
      } else {
        for (const name of ["line", "layer", "values"]) {
          delete this.along.dataset[name];
        }
      }
      this.draw();
    } catch (error) {
      if (asked !== this.asked) {
        return;
      }
      this.clear();
      if (!this.host.busy()) {
        this.host.report(error);
      }
    } finally {
      this.host.countFetching(-1);
      void this.crossSection.update();
    }
  }
  /** Draw a profile that is handed over, which no session samples. */
  give(data) {
    if (data === null) {
      if (this.given) {
        this.given = false;
        this.full.parentElement.hidden = false;
        this.lay(this.full.checked);
        this.clear();
        void this.show();
      }
      return;
    }
    this.given = true;
    this.asked += 1;
    const offsets = Array.from(data.offsets);
    const mean = Float64Array.from(data.mean);
    const deviation = Float64Array.from(data.deviation);
    if (mean.length !== offsets.length || deviation.length !== offsets.length) {
      throw new Error("offsets, mean and deviation have one entry per offset");
    }
    if (offsets.some((offset, at) => at > 0 && !(offset > offsets[at - 1]))) {
      throw new Error("offsets increase from one value to the next");
    }
    const along = data.along;
    this.plot = {
      line: -1,
      offsets,
      mean,
      deviation,
      along: along ? { ...along, values: Float64Array.from(along.values) } : null
    };
    this.find("caption").textContent = "Across the line: mean and deviation";
    Object.assign(this.canvas.dataset, { offsets: offsets.join(), mean: mean.join() });
    this.lay(false);
    this.full.parentElement.hidden = true;
    this.along.hidden = !along;
    if (along) {
      this.along.dataset.values = this.plot.along.values.join();
    }
    this.draw();
  }
  /** Take the drawn profile away. */
  clear() {
    this.plot = null;
    this.find("caption").textContent = "Select a line to see its profile.";
    for (const name of ["line", "layer", "offsets", "mean", "values"]) {
      delete this.canvas.dataset[name];
      delete this.along.dataset[name];
    }
    this.draw();
    void this.crossSection.update();
  }
  /** Draw the plots and state the value at the position, from what is known. */
  draw() {
    const plot = this.plot;
    const cross = plot !== null && this.cross?.line === plot.line && this.cross.values.length === plot.offsets.length ? this.cross : null;
    const { deviation, autofit } = this.look;
    const held = autofit ? null : this.bounds;
    const drawn = drawProfile(this.canvas, plot, cross?.values ?? null, deviation, held);
    this.bounds = drawn ?? this.bounds;
    this.canvas.dataset.deviation = String(deviation);
    if (drawn === null) {
      delete this.canvas.dataset.bounds;
    } else {
      this.canvas.dataset.bounds = drawn.join();
    }
    drawAlong(this.along, plot?.along ?? null, this.share);
    const stated3 = this.find("value-at");
    if (cross === null) {
      stated3.textContent = "";
      delete this.canvas.dataset.cross;
      delete stated3.dataset.value;
      return;
    }
    const value = cross.values[(cross.values.length - 1) / 2];
    stated3.textContent = `at ${cross.position.toFixed(1)} px: ${Number(value.toPrecision(5))}`;
    stated3.dataset.value = String(value);
    this.canvas.dataset.cross = cross.values.join();
  }
  /** Mark in the image where the cross-section of the selected line lies. */
  showMark() {
    const shown = this.full.checked && !this.host.covered();
    if (!shown || this.host.selected() < 0 || this.host.layer() === "") {
      this.host.mark(null);
      return;
    }
    const [x1, y1, x2, y2] = this.host.ends();
    const length = Math.hypot(x2 - x1, y2 - y1) || 1;
    const x = x1 + this.share * (x2 - x1);
    const y = y1 + this.share * (y2 - y1);
    const reach = this.values.range / length;
    const [acrossX, acrossY] = [(y1 - y2) * reach, (x2 - x1) * reach];
    this.host.mark([x - acrossX, y - acrossY, x + acrossX, y + acrossY]);
  }
  /** Stop watching the view's size. */
  dispose() {
    this.observer.disconnect();
    this.asked += 1;
  }
  /** The marks follow the pointer, the values as fast as they are answered. */
  moved() {
    this.showMark();
    this.draw();
    void this.crossSection.update();
  }
  /** The offsets of the profile, the same number to either side. */
  offsets() {
    const { range, per } = this.values;
    const side = Math.floor(range * per + 1e-9);
    return Array.from({ length: 2 * side + 1 }, (_, at) => (at - side) / per);
  }
  /** The fields of a request that samples the selected line as it is shown. */
  sampled() {
    const { interpolation } = this.values;
    const header = { line: this.host.selected(), interpolation };
    const move = this.host.move();
    if (move !== null) {
      header.move = { ...move };
    }
    if (this.host.layer() !== "image") {
      header.layer = this.host.layer();
    }
    return header;
  }
  /** The length of the selected line, with its pending move. */
  length() {
    const [x1, y1, x2, y2] = this.host.lines().subarray(6 * this.host.selected());
    const length = Math.hypot(x2 - x1, y2 - y1);
    const move = this.host.move();
    return move !== null ? length + move.end - move.start : length;
  }
  followCross() {
    return new Latest({
      want: () => {
        const line = this.host.selected();
        const shown = !this.given && this.full.checked && !this.host.covered();
        if (!shown || line < 0 || this.host.layer() === "") {
          return null;
        }
        const position = this.share * this.length();
        const header = {
          op: "line_samples",
          ...this.sampled(),
          positions: [position],
          offsets: this.offsets()
        };
        const row = Array.from(this.host.lines().subarray(6 * line, 6 * line + 6));
        const basis = [this.host.version(), this.host.generation(), row];
        const key = JSON.stringify([...basis, header]);
        const near = JSON.stringify([...basis, { ...header, positions: [] }]);
        return { header, key, near, line, position };
      },
      ask: (header) => this.host.ask(header),
      show: (reply, { line, position }) => {
        this.cross = { line, position, values: new Float64Array(reply.buffers[0]) };
        this.draw();
      },
      clear: () => {
        this.cross = null;
        this.draw();
      },
      fail: (error) => {
        this.cross = null;
        this.draw();
        if (!this.host.busy() && !this.host.moveRefused()) {
          this.host.report(error);
        }
      },
      busy: (change) => this.host.countFetching(change)
    });
  }
  /** Add the controls of the full profile. */
  build() {
    const box = this.find("profile-values");
    const labels = { range: "range (px)", per: "per px", step: "every (px)" };
    for (const name of ["range", "per", "step"]) {
      const [least, most] = PROFILE_BOUNDS[name];
      const input = control(box, `profile-${name}`, labels[name], "number", (value) => {
        const held = Math.min(most, Math.max(least, Number(value)));
        this.values[name] = name === "per" ? Math.round(held) : held;
        show2(input, this.values[name]);
        void this.show();
      });
      input.min = String(least);
      input.max = String(most);
      show2(input, this.values[name]);
    }
    const interpolation = choice(box, "profile-interpolation", "interpolation");
    interpolation.value = this.values.interpolation;
    interpolation.addEventListener("change", () => {
      this.values.interpolation = interpolation.value;
      void this.show();
    });
    const fit = document.createElement("button");
    fit.type = "button";
    fit.textContent = "Fit";
    fit.dataset.testid = "profile-fit";
    fit.disabled = true;
    fit.addEventListener("click", () => {
      this.bounds = null;
      this.draw();
    });
    for (const name of ["deviation", "autofit"]) {
      const label = name === "autofit" ? "auto fit" : name;
      const input = control(box, `profile-${name}`, label, "checkbox", (value) => {
        this.look = { ...this.look, [name]: value === true };
        fit.disabled = this.look.autofit;
        this.draw();
      });
      show2(input, this.look[name]);
    }
    box.append(fit);
    this.full.addEventListener("change", () => this.setFull(this.full.checked));
    const position = this.find("position");
    position.addEventListener("input", () => {
      this.share = Number(position.value) / Number(position.max);
      this.moved();
      this.host.placed?.(this.share);
    });
  }
};

// python/lsfm_analyzer/web/surface.ts
var SURFACE = {
  shift: 1,
  rotation: 1,
  samples: 41,
  interpolation: "bilinear",
  source: "sobel",
  step: 1,
  count: false,
  fast: false
};
var SOURCES = ["sobel", "mag"];
var STYLES = [
  "filled mesh",
  "filled",
  "wireframe",
  "hidden line",
  "points",
  "no plot"
];
var FRAMES = ["frame", "box", "none"];
var SIDES = {
  shift: { azimuth: 0, elevation: 0 },
  rotation: { azimuth: -90, elevation: 0 }
};
var FIRST_SIGHT = { azimuth: -35, elevation: 30 };
var TURN = 0.5;
var SURFACE_HEIGHT = 1.2;
function colorOf(share) {
  const [red, green, blue] = [3, 2, 1].map(
    (at) => Math.round(255 * Math.min(1, Math.max(0, 1.5 - Math.abs(4 * share - at))))
  );
  return `rgb(${red}, ${green}, ${blue})`;
}
function drawSurface(element, surface, azimuth, elevation, look) {
  const ratio = window.devicePixelRatio;
  const width = element.clientWidth;
  const height = element.clientHeight;
  element.width = Math.round(width * ratio);
  element.height = Math.round(height * ratio);
  const context = element.getContext("2d");
  context.scale(ratio, ratio);
  if (surface === null || width === 0 || height === 0) {
    return;
  }
  const { samples, values, shift, rotation } = surface;
  let least = Infinity;
  let largest = -Infinity;
  for (const value of values) {
    least = Math.min(least, value);
    largest = Math.max(largest, value);
  }
  const top = Number.isFinite(surface.bestValue) ? Math.max(largest, surface.bestValue) : largest;
  const range = top - least || 1;
  const upright = (value) => ((value - least) / range - 0.5) * SURFACE_HEIGHT;
  const turn = azimuth * Math.PI / 180;
  const tilt = elevation * Math.PI / 180;
  const [cos, sin] = [Math.cos(turn), Math.sin(turn)];
  const [flat, steep] = [Math.cos(tilt), Math.sin(tilt)];
  const reach = SURFACE_HEIGHT / 2 * flat + Math.SQRT2 * steep;
  const scale = Math.max(
    0,
    Math.min((width - 90) / (2 * Math.SQRT2), (height - 36) / (2 * reach))
  );
  const project = (x, y, z) => {
    const across = x * cos - y * sin;
    const away = x * sin + y * cos;
    return [
      width / 2 + scale * across,
      height / 2 - scale * (z * flat + away * steep),
      z * steep - away * flat
    ];
  };
  const floor = -SURFACE_HEIGHT / 2;
  const path = (places2, closed) => {
    context.beginPath();
    places2.forEach(([x, y], at) => context[at === 0 ? "moveTo" : "lineTo"](x, y));
    if (closed) {
      context.closePath();
    }
  };
  context.lineWidth = 1;
  context.strokeStyle = PLOT.grid;
  const corners = [
    [-1, -1],
    [1, -1],
    [1, 1],
    [-1, 1]
  ];
  const ring = (z) => {
    path(
      corners.map(([x, y]) => project(x, y, z)),
      true
    );
    context.stroke();
  };
  if (look.frame !== "none") {
    ring(floor);
  }
  if (look.frame === "box") {
    ring(-floor);
    for (const [x, y] of corners) {
      path([project(x, y, floor), project(x, y, -floor)], false);
      context.stroke();
    }
  }
  const places = [];
  const along = (index) => 2 * index / (samples - 1) - 1;
  values.forEach((value, index) => {
    const column = index % samples;
    const row = (index - column) / samples;
    places.push(project(along(column), along(row), upright(value)));
  });
  const cells = [];
  for (let row = 0; row + 1 < samples; row++) {
    for (let column = 0; column + 1 < samples; column++) {
      const first = row * samples + column;
      const around = [first, first + 1, first + samples + 1, first + samples];
      let near = 0;
      let height2 = 0;
      for (const at of around) {
        near += places[at][2] / 4;
        height2 += values[at] / 4;
      }
      cells.push({ first, near, share: (height2 - least) / range });
    }
  }
  cells.sort((one, other) => one.near - other.near);
  context.lineJoin = "round";
  context.lineWidth = samples > 61 ? 0.25 : 0.6;
  const mesh = "rgba(0, 0, 0, 0.45)";
  const { style } = look;
  for (const { first, share } of style === "no plot" ? [] : cells) {
    path(
      [
        places[first],
        places[first + 1],
        places[first + samples + 1],
        places[first + samples]
      ],
      true
    );
    if (style === "points") {
      continue;
    }
    if (style !== "wireframe") {
      const hidden = style === "hidden line";
      context.globalCompositeOperation = hidden ? "destination-out" : "source-over";
      context.fillStyle = hidden ? "#000" : colorOf(share);
      context.fill();
      context.globalCompositeOperation = "source-over";
    }
    context.strokeStyle = style === "filled mesh" ? mesh : style === "filled" || style === "wireframe" ? colorOf(share) : PLOT.text;
    context.stroke();
  }
  if (style === "points") {
    values.forEach((value, index) => {
      const [x, y] = places[index];
      context.fillStyle = colorOf((value - least) / range);
      context.fillRect(x - 1.5, y - 1.5, 3, 3);
    });
  }
  const front = cos >= 0 ? -1 : 1;
  const side = sin >= 0 ? -1 : 1;
  const [leftX, leftY] = corners.reduce(
    (one, other) => project(...other, floor)[0] < project(...one, floor)[0] ? other : one
  );
  if (look.frame === "none") {
    drawMarks();
    return;
  }
  context.lineWidth = 1;
  context.strokeStyle = PLOT.axis;
  context.fillStyle = PLOT.text;
  context.font = "11px system-ui, sans-serif";
  context.textAlign = "center";
  context.textBaseline = "middle";
  const [centerX, centerY] = project(0, 0, floor);
  const axis = (place2, most, name, room) => {
    const [x, y] = place2(0);
    const length = Math.hypot(x - centerX, y - centerY) || 1;
    const out = [(x - centerX) / length, (y - centerY) / length];
    path([place2(-1), place2(1)], false);
    context.stroke();
    const label = (text, [atX, atY], away) => context.fillText(text, atX + out[0] * away, atY + out[1] * away);
    label(short(-most), place2(-1), 12);
    label(short(most), place2(1), 12);
    label(name, place2(0), room);
  };
  axis((along2) => project(along2, front, floor), shift, "shift (px)", 24);
  axis((along2) => project(side, along2, floor), rotation, "rotation (°)", 36);
  const foot = project(leftX, leftY, floor);
  const head2 = project(leftX, leftY, upright(top));
  path([foot, head2], false);
  context.stroke();
  context.textAlign = "right";
  context.textBaseline = "bottom";
  context.fillText(short(least), foot[0] - 4, foot[1] - 1);
  context.textBaseline = "middle";
  context.fillText(short(top), head2[0] - 4, head2[1]);
  drawMarks();
  function mark(x, y, value, color) {
    if (![x, y, value].every(Number.isFinite)) {
      return;
    }
    const at = project(x, y, upright(value));
    context.setLineDash([3, 3]);
    context.strokeStyle = "#222";
    path([project(x, y, floor), at], false);
    context.stroke();
    context.setLineDash([]);
    context.beginPath();
    context.arc(at[0], at[1], 5, 0, 2 * Math.PI);
    context.fillStyle = color;
    context.fill();
    context.lineWidth = 1.5;
    context.stroke();
    context.lineWidth = 1;
  }
  function drawMarks() {
    mark(0, 0, surface.value, "#fff");
    mark(
      surface.bestShift / shift,
      surface.bestRotation / rotation,
      surface.bestValue,
      "#ff00ff"
    );
  }
}
var SURFACE_HTML = `
  ${guideButton("quality-surface", true)}
  <figcaption data-testid="surface-caption"></figcaption>
  <div class="values" data-testid="surface-values"></div>
  <canvas class="surface" data-testid="surface"></canvas>
  <div class="marks">
    <span><span class="dot"></span><span data-testid="surface-current"></span></span>
    <span><span class="dot best"></span><span data-testid="surface-best"></span></span>
    <span data-testid="surface-range"></span>
    <label>plot <select data-testid="surface-style"></select></label>
    <label>axes <select data-testid="surface-frame"></select></label>
    <button type="button" data-testid="surface-side-shift">Shift side</button>
    <button type="button" data-testid="surface-side-rotation">Rotation side</button>
    <button type="button" data-testid="surface-reset">Reset view</button>
  </div>
`;
var SURFACE_STYLE = `
  figure canvas.surface { cursor: grab; }
  .marks { display: flex; flex-wrap: wrap; align-items: center; gap: 2px 12px; }
  .marks { padding: 2px 8px 4px; font-variant-numeric: tabular-nums; }
  .marks label { display: flex; gap: 4px; align-items: center; }
  .marks select { margin: 0; font: inherit; }
  .dot { display: inline-block; width: 7px; height: 7px; margin-right: 4px; }
  .dot { border: 1.5px solid var(--_text); border-radius: 50%; background: #fff; }
  .dot.best { background: #ff00ff; }
`;
var SurfaceView = class {
  /**
   * @param find - Finds an element of the view's markup by its test id.
   * @param host - What the view is part of.
   */
  constructor(find, host) {
    this.find = find;
    this.host = host;
    this.canvas = this.find("surface");
    this.surfaces = this.follow();
    this.build();
  }
  find;
  host;
  values = { ...SURFACE };
  /** The surface that is drawn, and what it was asked with. */
  drawn = null;
  surfaces;
  sight = { ...FIRST_SIGHT };
  look = { style: "filled mesh", frame: "frame" };
  canvas;
  /** Whether the surface is to be drawn before the next frame. */
  turning = false;
  /** A surface handed over as numbers, which no request computes. */
  given = null;
  /** Bring the surface up to date, where it is shown. */
  show() {
    const selected = this.host.selected();
    if (this.drawn !== null && this.drawn.data.line !== selected) {
      this.forget();
    }
    this.find("surface-caption").textContent = selected < 0 ? "Select a line to see its quality surface." : `Line ${selected}: mean gradient over shift and rotation`;
    void this.surfaces.update();
  }
  /** Drop what is drawn, so that it is asked for again. */
  forget() {
    this.surfaces.forget();
    this.drop();
  }
  /**
   * Draw a surface that is handed over, without a session, or with null none.
   * Its values are not to be chosen then, so their controls are hidden.
   */
  give(data) {
    this.given = data;
    this.find("surface-values").hidden = data !== null;
    this.find("surface-caption").textContent = data === null ? "" : "Mean gradient over shift and rotation";
    this.describe(data);
    this.draw();
  }
  follow() {
    const host = this.host;
    return new Latest({
      want: () => {
        const line = host.selected();
        if (!host.open() || line < 0) {
          return null;
        }
        const values = this.values;
        const { source, step, count, ...rest } = values;
        const header = { op: "surface", line, ...rest };
        header[count ? "points" : "step"] = step;
        if (source !== "sobel") {
          header.layer = source;
        }
        const move = host.move();
        if (move !== null) {
          header.move = { ...move };
        }
        const row = Array.from(host.lines().subarray(6 * line, 6 * line + 6));
        const found = header.layer === void 0 ? 0 : host.generation();
        const key = JSON.stringify([host.version(), found, row, header]);
        const basis = JSON.stringify([host.version(), found, line, row, header.move]);
        return { header, key, basis, line, values };
      },
      ask: (header) => host.ask(header),
      show: ({ header, buffers }, wanted) => {
        const { line, values } = wanted;
        const data = {
          line,
          shift: values.shift,
          rotation: values.rotation,
          samples: values.samples,
          values: new Float64Array(buffers[0]),
          // a number that JSON cannot write arrives as its name
          value: Number(header.value),
          bestShift: Number(header.best_shift),
          bestRotation: Number(header.best_rotation),
          bestValue: Number(header.best_value)
        };
        this.drawn = { ...wanted, data };
        this.describe(data);
        this.draw();
      },
      clear: () => this.forget(),
      fail: (error, { basis }) => {
        if (!host.busy() && !host.moveRefused()) {
          host.report(error);
        }
        const shown = this.drawn;
        if (shown === null || shown.basis !== basis) {
          this.drop();
          return;
        }
        this.values = shown.values;
        this.showValues();
        return shown.key;
      },
      busy: (change) => host.countFetching(change)
    });
  }
  /** Take the drawn surface away. */
  drop() {
    this.drawn = null;
    this.describe(null);
    this.draw();
  }
  /** State the marked positions and the values the surface spans. */
  describe(data) {
    const canvas = this.canvas;
    const current = this.find("surface-current");
    const best = this.find("surface-best");
    const range = this.find("surface-range");
    if (data === null) {
      for (const name of ["line", "grid", "value", "best"]) {
        delete canvas.dataset[name];
      }
      current.textContent = best.textContent = range.textContent = "";
      return;
    }
    const least = data.values.reduce((one, other) => Math.min(one, other));
    const largest = data.values.reduce((one, other) => Math.max(one, other));
    const number = (value) => String(Number(value.toPrecision(4)));
    const at = (shift, rotation, value) => `shift ${number(shift)} px, rotation ${number(rotation)}°, value ${number(value)}`;
    current.textContent = Number.isFinite(data.value) ? `current: ${at(0, 0, data.value)}` : "";
    best.textContent = Number.isFinite(data.bestValue) ? `best: ${at(data.bestShift, data.bestRotation, data.bestValue)}` : "";
    range.textContent = `values ${number(least)} to ${number(largest)}`;
    Object.assign(canvas.dataset, {
      line: data.line,
      grid: [data.samples, least, largest].join(),
      value: String(data.value),
      best: [data.bestShift, data.bestRotation, data.bestValue].join()
    });
  }
  /** Draw the surface as it is seen now. */
  draw() {
    this.turning = false;
    const { azimuth, elevation } = this.sight;
    this.canvas.dataset.view = `${azimuth},${elevation}`;
    const data = this.given ?? this.drawn?.data ?? null;
    Object.assign(this.canvas.dataset, this.look);
    drawSurface(this.canvas, data, azimuth, elevation, this.look);
  }
  showValues() {
    for (const [name, value] of Object.entries(this.values)) {
      show2(this.find(`surface-${name}`), value);
    }
  }
  /** Add the controls of the values, and let the mouse turn the surface. */
  build() {
    const box = this.find("surface-values");
    const labels = {
      shift: "shift (px)",
      rotation: "rotation (°)",
      samples: "samples",
      step: "line step",
      count: "step is a count",
      fast: "fast"
    };
    const entered = (name, value) => {
      this.values = { ...this.values, [name]: value };
      this.showValues();
      this.host.clearError();
      this.show();
    };
    for (const name of ["shift", "rotation", "samples", "step"]) {
      control(box, `surface-${name}`, labels[name], "number", (value) => {
        entered(name, value);
      });
    }
    for (const name of ["count", "fast"]) {
      control(box, `surface-${name}`, labels[name], "checkbox", (value) => {
        entered(name, value);
      });
    }
    const select = (name, choices, chosen) => {
      const element = this.find(name);
      element.append(...choices.map((each) => new Option(each)));
      element.value = chosen;
      return element;
    };
    const source = document.createElement("select");
    source.dataset.testid = "surface-source";
    const sourceLabel = document.createElement("label");
    sourceLabel.append("source", source);
    box.append(sourceLabel);
    select("surface-source", SOURCES, this.values.source);
    source.addEventListener("change", () => entered("source", source.value));
    for (const [name, choices] of [
      ["style", STYLES],
      ["frame", FRAMES]
    ]) {
      const element = select(`surface-${name}`, choices, this.look[name]);
      element.addEventListener("change", () => {
        this.look = { ...this.look, [name]: element.value };
        this.draw();
      });
    }
    for (const side of ["shift", "rotation"]) {
      this.find(`surface-side-${side}`).addEventListener("click", () => {
        this.sight = { ...SIDES[side] };
        this.draw();
      });
    }
    const interpolation = choice(box, "surface-interpolation", "interpolation");
    interpolation.addEventListener("change", () => {
      entered("interpolation", interpolation.value);
    });
    this.showValues();
    const canvas = this.canvas;
    let last = null;
    canvas.addEventListener("pointerdown", (event) => {
      if (event.button === 0) {
        canvas.setPointerCapture(event.pointerId);
        last = [event.clientX, event.clientY];
      }
    });
    canvas.addEventListener("pointermove", (event) => {
      if (last === null) {
        return;
      }
      const { azimuth, elevation } = this.sight;
      const [x, y] = last;
      last = [event.clientX, event.clientY];
      this.sight = {
        azimuth: azimuth + (event.clientX - x) * TURN,
        elevation: Math.min(90, Math.max(0, elevation + (event.clientY - y) * TURN))
      };
      if (!this.turning) {
        this.turning = true;
        requestAnimationFrame(() => this.draw());
      }
    });
    for (const end of ["pointerup", "pointercancel"]) {
      canvas.addEventListener(end, () => last = null);
    }
    this.find("surface-reset").addEventListener("click", () => {
      this.sight = { ...FIRST_SIGHT };
      this.draw();
    });
    new ResizeObserver(() => this.draw()).observe(canvas);
  }
};

// python/lsfm_analyzer/web/results.ts
var MARK_COLOR = "#00e5ff";
var SERIES_COLORS = [
  PLOT.curve,
  "#e8710a",
  "#188038",
  "#d93025",
  "#9334e6",
  "#795548",
  "#e52592",
  "#607d8b"
];
var PATH_PARTS = 500;
var MARKS_PER_FRAME = 5e3;
var REST = 120;
var ROW = 18;
var ROWS_BUILT = 16;
var RESULTS_STYLE = `
  .stage { overflow: hidden; }
  .tool-marks { pointer-events: none; transform-origin: 0 0; }
  .tool-results > * { margin: 6px 0 0; }
  .tool-results figure { display: block; margin: 8px 0 0; }
  .tool-results figcaption { padding: 0; border: 0; font-weight: 600; }
  .tool-results canvas {
    position: static;
    display: block;
    cursor: default;
    touch-action: auto;
  }
  .tool-results canvas.plot { width: 100%; height: 180px; }
  .tool-results canvas.picture {
    width: auto;
    height: auto;
    max-width: 100%;
    max-height: 240px;
    image-rendering: pixelated;
  }
  .result-table {
    max-height: ${9 * ROW}px;
    overflow: auto;
    font-size: 11px;
    font-variant-numeric: tabular-nums;
    border: 1px solid var(--_line);
    border-radius: var(--_radius);
  }
  .result-table .result-row { display: grid; height: ${ROW}px; line-height: ${ROW}px; }
  .result-table .result-row > span {
    padding: 0 3px;
    overflow: hidden;
    text-overflow: ellipsis;
    white-space: nowrap;
    text-align: right;
  }
  .result-table .result-row > span.text { text-align: left; }
  .result-head { position: sticky; top: 0; z-index: 1; background: var(--_bg); }
  .result-head { font-weight: 600; box-shadow: 0 1px var(--_line); }
  .result-body { position: relative; }
  .result-body .result-row { position: absolute; left: 0; right: 0; }
  .result-legend { display: flex; flex-wrap: wrap; gap: 2px 12px; }
  .result-legend i, .result-swatch {
    display: inline-block;
    width: 12px;
    height: 4px;
    margin-right: 4px;
    vertical-align: middle;
  }
  .follows { display: flex; justify-content: space-between; align-items: center; }
`;
function parse(reply, listed) {
  const arrays = reply.header.arrays;
  const places = new Map(arrays.map((array, place2) => [array.name, place2]));
  const numbers = (name) => new Float64Array(reply.buffers[places.get(name)]);
  return listed.map((one) => {
    const title = one.title;
    if (one.type === "table") {
      const columns = one.columns.map((column) => ({
        name: column.name,
        values: column.texts ?? numbers(column.array)
      }));
      return { type: "table", title, columns };
    }
    if (one.type === "plot") {
      const series = one.series.map(({ name, style, x, y }) => ({
        name,
        style,
        x: numbers(x),
        y: numbers(y)
      }));
      const [xLabel, yLabel] = [one.x_label, one.y_label];
      return { type: "plot", title, xLabel, yLabel, series };
    }
    if (one.type === "picture") {
      const place2 = places.get(one.array);
      const [height, width, channels = 1] = arrays[place2].shape;
      const pixels = new Uint8Array(reply.buffers[place2]);
      return { type: "picture", title, pixels, width, height, channels };
    }
    return {
      type: "marks",
      title,
      color: one.color ?? MARK_COLOR,
      points: numbers(one.points),
      segments: numbers(one.segments),
      labels: one.labels
    };
  });
}
function stated2(value) {
  return Number.isInteger(value) ? String(value) : String(Number(value.toPrecision(6)));
}
function make(tag, name = "", text = "") {
  const element = document.createElement(tag);
  if (name !== "") {
    element.className = name;
  }
  element.textContent = text;
  return element;
}
function tableOf({ columns }) {
  const box = make("div", "result-table");
  box.dataset.testid = "result-table";
  const count = columns[0]?.values.length ?? 0;
  box.dataset.rows = String(count);
  const template = `repeat(${columns.length}, minmax(7ch, 1fr))`;
  const width = `max(100%, ${8 * columns.length}ch)`;
  const row = (texts, name) => {
    const line = make("div", name);
    line.style.gridTemplateColumns = template;
    texts.forEach((text, place2) => {
      const column = columns[place2];
      const cell2 = make("span", Array.isArray(column.values) ? "text" : "", text);
      cell2.title = text;
      line.append(cell2);
    });
    return line;
  };
  const head2 = row(
    columns.map(({ name }) => name),
    "result-row result-head"
  );
  head2.style.width = width;
  const body = make("div", "result-body");
  body.style.height = `${count * ROW}px`;
  body.style.width = width;
  let first = -1;
  const fill = () => {
    const from = Math.max(0, Math.floor(box.scrollTop / ROW) - 2);
    if (from === first) {
      return;
    }
    first = from;
    const rows = [];
    for (let at = from; at < Math.min(count, from + ROWS_BUILT); at++) {
      const texts = columns.map(
        ({ values }) => Array.isArray(values) ? values[at] : stated2(values[at])
      );
      const line = row(texts, "result-row");
      line.style.top = `${at * ROW}px`;
      rows.push(line);
    }
    body.replaceChildren(...rows);
  };
  box.addEventListener("scroll", fill);
  fill();
  box.append(head2, body);
  return box;
}
function extent(arrays, start) {
  let [least, most] = start;
  for (const array of arrays) {
    for (const value of array) {
      if (Number.isFinite(value)) {
        least = Math.min(least, value);
        most = Math.max(most, value);
      }
    }
  }
  if (least > most) {
    return [0, 1];
  }
  return least === most ? [least - 0.5, most + 0.5] : [least, most];
}
function ticks(least, most, count) {
  const rough = (most - least) / count;
  const power = 10 ** Math.floor(Math.log10(rough));
  const step = power * ([1, 2, 5].find((one) => one * power >= rough) ?? 10);
  const first = Math.ceil(least / step);
  return Array.from({ length: 2 * count + 1 }, (_, at) => (first + at) * step).filter((place2) => place2 <= most).map((place2) => Number(place2.toPrecision(12)));
}
function drawPlot(canvas, plot) {
  const { clientWidth: width, clientHeight: height } = canvas;
  if (width === 0 || height === 0) {
    return;
  }
  const ratio = window.devicePixelRatio;
  canvas.width = Math.round(width * ratio);
  canvas.height = Math.round(height * ratio);
  const context = canvas.getContext("2d");
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.font = "10px system-ui, sans-serif";
  const bars = plot.series.filter(({ style }) => style === "bars");
  let [low, high] = extent(
    plot.series.map(({ x }) => x),
    [Infinity, -Infinity]
  );
  const room = bars.length === 0 ? 0 : (high - low) / Math.max(1, ...bars.map(({ x }) => x.length - 1));
  [low, high] = [low - room / 2, high + room / 2];
  const [bottom, top] = extent(
    plot.series.map(({ y }) => y),
    bars.length === 0 ? [Infinity, -Infinity] : [0, 0]
  );
  const left = plot.yLabel === "" ? 36 : 48;
  const under = plot.xLabel === "" ? 16 : 28;
  const [across, upward] = [width - left - 6, height - under - 6];
  const px = (value) => left + (value - low) / (high - low) * across;
  const py = (value) => 6 + (top - value) / (top - bottom) * upward;
  context.strokeStyle = PLOT.grid;
  context.fillStyle = PLOT.text;
  context.textAlign = "right";
  context.textBaseline = "middle";
  for (const value of ticks(bottom, top, 4)) {
    context.beginPath();
    context.moveTo(left, py(value));
    context.lineTo(width - 6, py(value));
    context.stroke();
    context.fillText(stated2(value), left - 4, py(value));
  }
  context.textAlign = "center";
  context.textBaseline = "top";
  for (const value of ticks(low, high, 5)) {
    context.fillText(stated2(value), px(value), 6 + upward + 3);
  }
  context.fillText(plot.xLabel, left + across / 2, height - 11);
  if (plot.yLabel !== "") {
    context.save();
    context.translate(8, 6 + upward / 2);
    context.rotate(-Math.PI / 2);
    context.textBaseline = "middle";
    context.fillText(plot.yLabel, 0, 0);
    context.restore();
  }
  const slot = room / (high - low) * across * 0.8;
  plot.series.forEach((series, place2) => {
    const { x, y, style } = series;
    const color = SERIES_COLORS[place2 % SERIES_COLORS.length];
    context.strokeStyle = color;
    context.fillStyle = color;
    context.lineWidth = 1.5;
    const nth = bars.indexOf(series);
    context.beginPath();
    let drawing = false;
    let parts = 0;
    for (let at = 0; at < x.length; at++) {
      if (!Number.isFinite(x[at]) || !Number.isFinite(y[at])) {
        drawing = false;
        continue;
      }
      const [atX, atY] = [px(x[at]), py(y[at])];
      if (style === "bars") {
        const wide = slot / bars.length;
        const zero = py(0);
        context.rect(
          atX - slot / 2 + nth * wide,
          Math.min(atY, zero),
          Math.max(1, wide),
          Math.abs(zero - atY)
        );
      } else if (style === "points") {
        context.moveTo(atX + 2, atY);
        context.arc(atX, atY, 2, 0, 2 * Math.PI);
      } else if (drawing) {
        context.lineTo(atX, atY);
        if (++parts === PATH_PARTS) {
          context.stroke();
          context.beginPath();
          context.moveTo(atX, atY);
          parts = 0;
        }
      } else {
        context.moveTo(atX, atY);
        drawing = true;
      }
    }
    if (style === "line") {
      context.stroke();
    } else {
      context.fill();
    }
  });
}
function plotOf(plot) {
  const canvas = make("canvas", "plot");
  canvas.dataset.testid = "result-plot";
  canvas.dataset.series = plot.series.map(({ x }) => x.length).join();
  new ResizeObserver(() => drawPlot(canvas, plot)).observe(canvas);
  const legend = make("div", "result-legend");
  plot.series.forEach(({ name }, place2) => {
    if (name !== "") {
      const entry = make("span");
      const mark = make("i");
      mark.style.background = SERIES_COLORS[place2 % SERIES_COLORS.length];
      entry.append(mark, name);
      legend.append(entry);
    }
  });
  return [canvas, legend];
}
function pictureOf({ pixels, width, height, channels }) {
  const canvas = make("canvas", "picture");
  canvas.dataset.testid = "result-picture";
  canvas.width = width;
  canvas.height = height;
  try {
    const context = canvas.getContext("2d");
    const image = context.createImageData(width, height);
    for (let at = 0, to = 0; to < image.data.length; at += channels, to += 4) {
      image.data[to] = pixels[at];
      image.data[to + 1] = pixels[at + (channels === 3 ? 1 : 0)];
      image.data[to + 2] = pixels[at + (channels === 3 ? 2 : 0)];
      image.data[to + 3] = 255;
    }
    context.putImageData(image, 0, 0);
  } catch {
    return make("p", "error", `A picture of ${width} by ${height} cannot be drawn.`);
  }
  return canvas;
}
function counted(count, what) {
  return `${count} ${what}${count === 1 ? "" : "s"}`;
}
function marksNote({ color, points, segments, labels }) {
  const note = make("div");
  note.dataset.testid = "result-marks";
  const swatch = make("i", "result-swatch");
  swatch.style.background = color;
  const held = [
    [points.length / 2, "point"],
    [segments.length / 4, "segment"],
    [labels.length, "label"]
  ];
  const listed = held.filter(([count]) => count > 0).map(([count, what]) => counted(count, what));
  note.append(swatch, `${listed.join(", ") || "Nothing"} on the image`);
  return note;
}
function figureOf(result) {
  const figure = make("figure");
  figure.dataset.testid = "result";
  figure.dataset.type = result.type;
  if (result.title !== "") {
    figure.append(make("figcaption", "", result.title));
  }
  if (result.type === "table") {
    figure.append(tableOf(result));
  } else if (result.type === "plot") {
    figure.append(...plotOf(result));
  } else if (result.type === "picture") {
    figure.append(pictureOf(result));
  } else {
    figure.append(marksNote(result));
  }
  return figure;
}
var MarksLayer = class {
  canvas = make("canvas", "tool-marks");
  marks = [];
  view = { scale: 1, left: 0, top: 0, width: 0, height: 0 };
  /** The view that is drawn, or null while nothing is. */
  drawn = null;
  count = 0;
  due = 0;
  constructor(stage) {
    this.canvas.dataset.testid = "tool-marks";
    stage.append(this.canvas);
  }
  show(marks) {
    this.marks = marks;
    const count = (of) => marks.reduce((sum, one) => sum + of(one), 0);
    const held = [
      count(({ points }) => points.length / 2),
      count(({ segments }) => segments.length / 4),
      count(({ labels }) => labels.length)
    ];
    this.canvas.dataset.marks = held.join();
    this.count = held[0] + held[1] + held[2];
    this.draw();
  }
  /** Follow the image's view, all in the canvas's own pixels. */
  place(scale, left, top, width, height) {
    this.view = { scale, left, top, width, height };
    const drawn = this.drawn;
    if (this.count <= MARKS_PER_FRAME || drawn === null || drawn.width !== width || drawn.height !== height) {
      this.draw();
      return;
    }
    const grown = scale / drawn.scale;
    const ratio = window.devicePixelRatio;
    const across = (left - drawn.left * grown) / ratio;
    const down = (top - drawn.top * grown) / ratio;
    this.canvas.style.transform = `translate(${across}px, ${down}px) scale(${grown})`;
    window.clearTimeout(this.due);
    this.due = window.setTimeout(() => this.draw(), REST);
  }
  draw() {
    window.clearTimeout(this.due);
    this.canvas.style.transform = "";
    if (this.marks.length === 0 && this.drawn === null) {
      return;
    }
    const { scale, left, top, width, height } = this.view;
    const canvas = this.canvas;
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    const context = canvas.getContext("2d");
    context.clearRect(0, 0, width, height);
    this.drawn = this.marks.length > 0 ? this.view : null;
    const ratio = window.devicePixelRatio;
    const px = (x) => left + (x + 0.5) * scale;
    const py = (y) => top + (y + 0.5) * scale;
    for (const { color, points, segments, labels } of this.marks) {
      context.strokeStyle = color;
      context.fillStyle = color;
      context.lineWidth = 2 * ratio;
      for (let from = 0; from < segments.length; from += 4 * PATH_PARTS) {
        const to = Math.min(segments.length, from + 4 * PATH_PARTS);
        context.beginPath();
        for (let at = from; at < to; at += 4) {
          context.moveTo(px(segments[at]), py(segments[at + 1]));
          context.lineTo(px(segments[at + 2]), py(segments[at + 3]));
        }
        context.stroke();
      }
      context.beginPath();
      const radius = 3 * ratio;
      for (let at = 0; at < points.length; at += 2) {
        const [x, y] = [px(points[at]), py(points[at + 1])];
        if (x > -radius && y > -radius && x < width + radius && y < height + radius) {
          context.moveTo(x + radius, y);
          context.arc(x, y, radius, 0, 2 * Math.PI);
        }
      }
      context.fill();
      context.font = `${12 * ratio}px system-ui, sans-serif`;
      context.textBaseline = "bottom";
      context.lineWidth = 3 * ratio;
      context.strokeStyle = "#000";
      for (const { x, y, text } of labels) {
        context.strokeText(text, px(x) + radius, py(y) - radius);
        context.fillText(text, px(x) + radius, py(y) - radius);
      }
    }
  }
};
var ToolResults = class {
  /**
   * @param host - The view that shows them.
   * @param marks - Draws the marks of all tools over the image.
   */
  constructor(host, marks) {
    this.host = host;
    this.marks = marks;
  }
  host;
  marks;
  /** What the session keeps of the lines, by tool. */
  kept = /* @__PURE__ */ new Map();
  followed = /* @__PURE__ */ new Map();
  /** Where each tool's results go, beside its controls. */
  areas = /* @__PURE__ */ new Map();
  /** Counts the changes of the lines, which outdate what follows them. */
  version = 0;
  /** A new area for a tool's results, to go with its controls. */
  area(name) {
    const area = make("div", "tool-results");
    area.dataset.testid = "tool-results";
    this.areas.set(name, area);
    this.render(name);
    return area;
  }
  /** Forget the tools that are not offered any more. */
  offer(names) {
    for (const map of [this.areas, this.followed, this.kept]) {
      for (const name of [...map.keys()]) {
        if (!names.includes(name)) {
          map.delete(name);
        }
      }
    }
    this.showMarks();
  }
  /** Show what a run of a tool has answered, in place of what it showed. */
  answered(name, reply) {
    const results = parse(reply, reply.header.results);
    this.kept.set(name, results);
    this.render(name);
  }
  /** Show what the session keeps, of an answer to `tool_results`. */
  read(reply) {
    const listed = reply.header.tool_results;
    this.replace(
      new Map(listed.map(({ tool, results }) => [tool, parse(reply, results)]))
    );
  }
  /**
   * The lines are others: what the session kept of them is gone, and what
   * follows them is to be run again.
   *
   * @param detected - Whether there are lines; without, nothing stays shown.
   */
  dropLines(detected) {
    this.version += 1;
    if (!detected) {
      for (const [name, followed] of this.followed) {
        followed.results = [];
        followed.error = "";
        this.render(name);
      }
    }
    this.replace(/* @__PURE__ */ new Map());
  }
  /** Run a tool now, and again whenever the selection or the lines change. */
  follow(name, values) {
    const results = this.followed.get(name)?.results ?? [];
    this.followed.set(name, {
      values,
      results,
      error: "",
      done: "",
      asking: false
    });
    this.render(name);
    this.update();
  }
  /** Bring the tools that follow up to date. */
  update() {
    for (const name of this.followed.keys()) {
      void this.run(name);
    }
  }
  /** Run a following tool until its answer is that of what is shown. */
  async run(name) {
    const followed = this.followed.get(name);
    const key = () => `${this.version}:${this.host.selected()}`;
    const due = () => this.followed.get(name) === followed && this.host.settled() && key() !== followed.done;
    if (followed.asking || !due()) {
      return;
    }
    followed.asking = true;
    this.host.busy(1);
    while (due()) {
      const asked = key();
      const current = () => this.followed.get(name) === followed && key() === asked;
      try {
        const reply = await this.host.ask({
          op: "run_tool",
          name,
          values: followed.values,
          selected: this.host.selected()
        });
        if (current()) {
          followed.results = parse(reply, reply.header.results);
          followed.error = "";
          followed.done = asked;
          this.render(name);
        }
      } catch (error) {
        if (current()) {
          followed.results = [];
          followed.error = error instanceof Error ? error.message : String(error);
          followed.done = asked;
          this.render(name);
        }
      }
    }
    followed.asking = false;
    this.host.busy(-1);
  }
  /** Show other kept results; those that are as before are left as they are. */
  replace(kept) {
    const names = /* @__PURE__ */ new Set([...this.kept.keys(), ...kept.keys()]);
    this.kept = kept;
    for (const name of names) {
      this.render(name);
    }
  }
  /** Fill a tool's area, and draw the marks of all. */
  render(name) {
    const area = this.areas.get(name);
    const followed = this.followed.get(name);
    const results = followed?.results ?? this.kept.get(name) ?? [];
    const parts = [];
    if (followed !== void 0) {
      const note = make("div", "follows");
      const stop = make("button", "", "Stop");
      stop.type = "button";
      stop.dataset.testid = "stop";
      stop.addEventListener("click", () => {
        this.followed.delete(name);
        this.render(name);
      });
      note.append(make("span", "hint", "Follows the selection and the lines."), stop);
      parts.push(note);
      if (followed.error !== "") {
        parts.push(make("p", "error", followed.error));
      }
    }
    area?.replaceChildren(...parts, ...results.map(figureOf));
    this.showMarks();
  }
  showMarks() {
    const shown = new Map(this.kept);
    for (const [name, { results }] of this.followed) {
      shown.set(name, results);
    }
    this.marks.show(
      [...shown.values()].flat().filter((one) => one.type === "marks")
    );
  }
};

// python/lsfm_analyzer/web/parts.ts
var PART_STYLE = `
${THEME_STYLE}  :host { display: flex; flex-direction: column; min-width: 0; min-height: 0; }
  .part {
    display: flex;
    flex: 1;
    flex-direction: column;
    min-height: 0;
    font: var(--_font);
    color: var(--_text);
    background: var(--_bg);
  }
  [hidden] { display: none !important; }
  .error { color: var(--_danger); padding: 0 8px; overflow-wrap: anywhere; }
  .error:empty { display: none; }
  figure { display: flex; flex: 1; flex-direction: column; margin: 0; min-height: 0; }
  figcaption {
    padding: 0 8px;
    line-height: 20px;
    color: var(--_muted);
    border-bottom: 1px solid var(--_line);
  }
  figure canvas { flex: 1; min-height: 0; }
`;
var LINES_STYLE = `
  :host { height: 480px; }
  .stage { position: relative; flex: 1; min-height: 0; background: ${STAGE}; }
  .stage canvas {
    position: absolute;
    inset: 0;
    width: 100%;
    height: 100%;
    touch-action: none;
    cursor: crosshair;
  }
  .stage .tool-marks { pointer-events: none; transform-origin: 0 0; }
  .choose {
    position: absolute;
    inset: 0;
    display: flex;
    flex-direction: column;
    gap: 8px;
    align-items: center;
    justify-content: center;
    color: #eee;
  }
`;
var SURFACE_PART_STYLE = `
  :host { height: 320px; }
`;
var PROFILE_PART_STYLE = `
  :host { height: 240px; }
  :host([full]) { height: 420px; }
  figure canvas { width: 100%; flex: 1 1 0; }
  .full { display: flex; gap: 4px; align-items: center; padding: 0 8px; }
  .full input { margin: 0; }
  .position input { flex: 1; min-width: 0; margin: 0; }
`;
var Part = class {
  root;
  link = null;
  stop = () => {
  };
  constructor(element, style, html) {
    this.root = element.shadowRoot ?? element.attachShadow({ mode: "open" });
    installGuides(this.root);
    this.root.innerHTML = `<style>${PART_STYLE}${GUIDE_STYLE}${style}</style>
      <div class="part">${html}<div class="error" role="alert" data-testid="error"></div></div>`;
  }
  /** Show what a link holds, or nothing with null. */
  bind(link) {
    if (link === this.link) {
      return;
    }
    this.stop();
    this.link = link;
    this.stop = link?.subscribe((what) => this.changed(what)) ?? (() => {
    });
    for (const what of [
      "image",
      "lines",
      "layer",
      "selected",
      "position",
      "mark",
      "overlay",
      "marks",
      "status"
    ]) {
      this.changed(what);
    }
    if (link?.live) {
      void link.open();
    }
  }
  /** Whether the view shows numbers that were handed to it. */
  get local() {
    return this.link !== null && !this.link.live;
  }
  /** Stop showing and give back what the browser holds for the view. */
  dispose() {
    closeGuide(this.root);
    this.bind(null);
  }
  find(name) {
    return this.root.querySelector(`[data-testid="${name}"]`);
  }
  report(error) {
    this.find("error").textContent = error instanceof Error ? error.message : String(error);
  }
  showStatus() {
    const link = this.link;
    this.find("error").textContent = link?.error ?? "";
    this.root.host.setAttribute("data-busy", String(link?.busy() ?? false));
  }
};
var LinesPart = class extends Part {
  canvas;
  marks;
  /** What the canvas shows, "" while it is to be drawn anew. */
  drawn = "";
  version = -1;
  /** Whether arrows are drawn, and what they were fetched for. */
  arrows = false;
  arrowsOf = "";
  constructor(element) {
    super(
      element,
      LINES_STYLE,
      `<div class="stage">
        <canvas data-testid="canvas"></canvas>
        <label class="choose" data-testid="choose">
          Choose an image or drop one here.
          <input type="file" accept="image/*" aria-label="Image" data-testid="file">
        </label>
      </div>`
    );
    this.canvas = new Canvas(this.find("canvas"));
    const marks = new MarksLayer(this.root.querySelector(".stage"));
    this.marks = marks;
    this.canvas.drawn = (...view) => marks.place(...view);
    this.canvas.clicked = (x, y, reach, grabbed) => this.pick(x, y, reach, grabbed);
    this.canvas.grabbable = () => this.grabbable();
    this.canvas.dragged = (line, ends) => this.drag(line, ends);
    const file = this.find("file");
    file.addEventListener("change", () => {
      const chosen = file.files?.[0];
      file.value = "";
      void this.load(chosen);
    });
    const stage = this.root.querySelector(".stage");
    stage.addEventListener("dragover", (event) => event.preventDefault());
    stage.addEventListener("drop", (event) => {
      event.preventDefault();
      void this.load(event.dataTransfer?.files[0]);
    });
  }
  /** Show the prepared image, "image", or a layer, in every view of the link. */
  show(layer) {
    this.link?.show(layer);
  }
  /** Draw gradient arrows over the image, or stop. */
  drawArrows(wanted) {
    this.arrows = wanted;
    void this.showArrows();
  }
  bind(link) {
    if (link !== this.link) {
      this.drawn = "";
      this.version = -1;
      this.arrowsOf = "";
    }
    super.bind(link);
  }
  dispose() {
    super.dispose();
    this.canvas.dispose();
  }
  changed(what) {
    const link = this.link;
    if (what === "status") {
      this.showStatus();
    } else if (what === "lines") {
      this.canvas.setLines(link?.lines ?? new Float64Array());
      this.canvas.select(link?.selected ?? -1);
      this.find("canvas").dataset.count = String((link?.lines.length ?? 0) / 6);
      this.draw();
      void this.showPicture();
    } else if (what === "selected") {
      this.reveal();
    } else if (what === "mark") {
      this.canvas.setMark(link?.mark ?? null);
    } else if (what === "overlay") {
      this.draw();
    } else if (what === "marks") {
      this.marks.show(link?.marks ?? []);
    } else if (what === "reveal") {
      this.canvas.reveal(...link.revealed);
    } else if (what === "image" || what === "layer") {
      void this.showPicture();
      void this.showArrows();
    }
    const empty = (link?.image ?? null) === null;
    this.find("choose").hidden = !empty || !(link?.live ?? false);
  }
  /** Draw over the picture what another view of the link asks for. */
  draw() {
    this.canvas.setOverlay(this.link?.overlay ?? null);
    this.canvas.coloredBy(this.link?.coloredBy ?? null);
  }
  async load(file) {
    if (file !== void 0 && this.link?.live) {
      this.canvas.loaded();
      await this.link.load(await file.arrayBuffer());
    }
  }
  /** Bring the canvas to the picture that is shown. */
  async showPicture() {
    const link = this.link;
    if (link === null) {
      return;
    }
    const wanted = () => `${link.version}:${link.generation}:${link.detected ? link.layer : "image"}`;
    const key = wanted();
    if (this.drawn === key) {
      return;
    }
    const name = link.detected ? link.layer : "image";
    try {
      const picture = await link.picture();
      if (picture === null || this.link !== link || wanted() !== key) {
        return;
      }
      if (link.version !== this.version) {
        this.version = link.version;
        this.canvas.loaded();
      }
      this.canvas.setImage(picture, name);
      this.drawn = key;
      this.canvas.redraw();
    } catch (error) {
      this.report(error);
    }
  }
  async showArrows() {
    const link = this.link;
    if (!this.arrows || !link?.live || link.image === null) {
      this.arrowsOf = "";
      this.canvas.setArrows(null);
      return;
    }
    const key = String(link.version);
    if (this.arrowsOf === key) {
      return;
    }
    this.arrowsOf = key;
    try {
      const reply = await link.ask({ op: "arrows", ...ARROWS });
      if (this.link === link && this.arrowsOf === key) {
        this.canvas.setArrows(new Float32Array(reply.buffers[0]));
      }
    } catch (error) {
      this.arrowsOf = "";
      this.report(error);
    }
  }
  /** Mark the link's selected line, and bring it into view. */
  reveal() {
    const line = this.link?.selected ?? -1;
    this.canvas.select(line);
    if (line >= 0) {
      const [x1, y1, x2, y2] = this.link.lines.subarray(6 * line, 6 * line + 4);
      this.canvas.reveal((x1 + x2) / 2, (y1 + y2) / 2);
    }
  }
  pick(x, y, reach, grabbed) {
    const link = this.link;
    if (link === null) {
      return;
    }
    const lines = link.picker?.pickable(link.lines) ?? link.lines;
    const line = nearestLine(lines, x, y, reach);
    const away = (index) => Math.sqrt(distanceSquared(lines, 6 * index, x, y));
    const nearest = line < 0 ? Infinity : away(line) + reach / 2;
    if (link.picker?.pick(x, y, reach, nearest) && line < 0) {
      return;
    }
    if (grabbed) {
      if (line < 0 || away(link.selected) <= away(line) + reach / PICK_DISTANCE) {
        return;
      }
    }
    link.select(line, true);
  }
  grabbable() {
    const link = this.link;
    if (!link?.live || link.busy() || link.selected < 0) {
      return null;
    }
    const own = 6 * link.selected;
    return Array.from(link.lines.subarray(own, own + 4));
  }
  drag(line, ends) {
    if (this.grabbable() === null || line !== this.link.selected) {
      this.canvas.place(null);
      return;
    }
    this.canvas.place(ends);
    void this.link.setLine(line, ends).then(() => this.canvas.place(null));
  }
};
var SurfacePart = class extends Part {
  surface;
  fetching = 0;
  given = null;
  constructor(element) {
    super(
      element,
      SURFACE_PART_STYLE + VALUES_STYLE + SURFACE_STYLE,
      `<figure>${SURFACE_HTML}</figure>`
    );
    this.surface = new SurfaceView((name) => this.find(name), {
      ask: (header) => this.link.ask(header),
      selected: () => this.link?.selected ?? -1,
      lines: () => this.link?.lines ?? new Float64Array(),
      move: () => null,
      version: () => this.link?.version ?? 0,
      generation: () => this.link?.generation ?? 0,
      open: () => this.link?.live ?? false,
      busy: () => this.link?.busy() ?? false,
      moveRefused: () => false,
      report: (error) => this.report(error),
      clearError: () => this.find("error").textContent = "",
      countFetching: (change) => {
        this.fetching += change;
        this.showStatus();
      }
    });
    this.surface.show();
  }
  /** Draw a surface that is handed over, which no session computes. */
  give(data) {
    if (data === null && this.given === null) {
      return;
    }
    this.given = data;
    this.surface.give(data === null ? null : asSurface(data));
    if (data === null) {
      this.surface.show();
    }
  }
  showStatus() {
    super.showStatus();
    if (this.fetching > 0) {
      this.root.host.setAttribute("data-busy", "true");
    }
  }
  changed(what) {
    if (what === "status") {
      this.showStatus();
    } else if (this.given === null) {
      if (what === "image") {
        this.surface.forget();
      }
      this.surface.show();
    }
  }
};
function asSurface(data) {
  const values = Float64Array.from(data.values);
  const samples = Math.round(Math.sqrt(values.length));
  if (samples < 2 || samples * samples !== values.length) {
    throw new Error("values is a square grid of at least 2 by 2");
  }
  return {
    line: -1,
    shift: data.shift,
    rotation: data.rotation,
    samples,
    values,
    value: data.value ?? NaN,
    bestShift: data.bestShift ?? NaN,
    bestRotation: data.bestRotation ?? NaN,
    bestValue: data.bestValue ?? NaN
  };
}
var ProfilePart = class extends Part {
  profile;
  fetching = 0;
  given = null;
  /** Whether the profile is to be sampled anew once the changes are told. */
  due = false;
  constructor(element) {
    super(
      element,
      PROFILE_PART_STYLE + VALUES_STYLE + PROFILE_STYLE,
      `<figure>
        <label class="full">
          <input type="checkbox" data-testid="full"> full profile
        </label>
        ${PROFILE_HTML}</figure>`
    );
    this.profile = new ProfileView((name) => this.find(name), {
      ask: (header) => this.link.ask(header),
      selected: () => this.link?.selected ?? -1,
      lines: () => this.link?.lines ?? new Float64Array(),
      ends: () => {
        const own = 6 * this.link.selected;
        return Array.from(this.link.lines.subarray(own, own + 4));
      },
      layer: () => this.layer(),
      move: () => null,
      version: () => this.link?.version ?? 0,
      generation: () => this.link?.generation ?? 0,
      covered: () => false,
      busy: () => this.link?.busy() ?? false,
      moveRefused: () => false,
      report: (error) => this.report(error),
      countFetching: (change) => {
        this.fetching += change;
        this.showStatus();
      },
      mark: (ends) => this.link?.setMark(ends),
      placed: (share) => this.link?.place(share)
    });
  }
  bind(link) {
    if (link !== this.link) {
      this.link?.setMark(null);
    }
    super.bind(link);
  }
  dispose() {
    super.dispose();
    this.profile.dispose();
  }
  /** Show the values along the line and the cross-section too, or stop. */
  drawFull(wanted) {
    if (wanted !== this.profile.inFull) {
      this.profile.setFull(wanted);
    }
  }
  /** Draw a profile that is handed over, which no session samples. */
  give(data) {
    this.given = data;
    this.profile.give(data);
  }
  showStatus() {
    super.showStatus();
    if (this.fetching > 0 || this.due) {
      this.root.host.setAttribute("data-busy", "true");
    }
  }
  changed(what) {
    if (what === "status") {
      this.showStatus();
    } else if (what === "position") {
      this.profile.place(this.link?.position ?? 0.5);
    } else if (what !== "mark" && this.given === null && !this.due) {
      this.due = true;
      queueMicrotask(() => {
        this.due = false;
        void this.profile.show();
        this.showStatus();
      });
    }
  }
  layer() {
    const link = this.link;
    if (link === null || link.image === null) {
      return "";
    }
    return link.detected ? link.layer : "image";
  }
};

// python/lsfm_analyzer/web/tools.ts
function place(list2, boxes) {
  if (boxes.length !== list2.children.length || boxes.some((box, at) => box !== list2.children[at])) {
    list2.replaceChildren(...boxes);
  }
}
function valueControl(value) {
  let control2;
  if (value.choices !== null) {
    control2 = document.createElement("select");
    control2.append(...value.choices.map((choice2) => new Option(choice2)));
    control2.value = String(value.default);
  } else {
    control2 = document.createElement("input");
    if (value.type === "bool") {
      control2.type = "checkbox";
      control2.checked = value.default === true;
    } else {
      if (value.type !== "str") {
        control2.type = "number";
        control2.step = value.type === "int" ? "1" : "any";
        control2.min = String(value.minimum ?? "");
        control2.max = String(value.maximum ?? "");
      }
      control2.value = String(value.default);
    }
  }
  control2.title = value.description;
  control2.dataset.testid = `value-${value.name}`;
  control2.dataset.type = value.type;
  control2.addEventListener("input", () => control2.dataset.entered = "true");
  return control2;
}
function takeOver(from, to) {
  for (const old of from.querySelectorAll("[data-entered]")) {
    const next = to.querySelector(`[data-testid="${old.dataset.testid}"]`);
    if (next === null || next.dataset.type !== old.dataset.type) {
      continue;
    }
    if (next instanceof HTMLSelectElement) {
      if (![...next.options].some((option) => option.value === old.value)) {
        continue;
      }
    } else if (next.type === "checkbox") {
      next.checked = old.checked;
    }
    next.value = old.value;
    next.dataset.entered = "true";
  }
}
function fillTool(box, tool, heading, run) {
  const title = document.createElement(heading);
  title.textContent = tool.name;
  const description = document.createElement("p");
  description.className = "description";
  description.textContent = tool.description;
  box.append(title, description);
  const guide = TOOL_GUIDES.get(tool.name);
  if (guide !== void 0) {
    description.insertAdjacentHTML("beforeend", ` ${guideButton(guide)}`);
  }
  const inputs = tool.parameters.map((value) => {
    const input = valueControl(value);
    const label = document.createElement("label");
    label.title = value.description;
    label.append(value.name, input);
    box.append(label);
    return [value, input];
  });
  const button = document.createElement("button");
  button.type = "button";
  button.textContent = "Run";
  button.dataset.testid = "run";
  button.addEventListener("click", () => {
    const values = {};
    for (const [{ name, type }, input] of inputs) {
      if (type === "bool") {
        values[name] = input.checked;
      } else if (type === "str") {
        values[name] = input.value;
      } else if (input.value !== "") {
        values[name] = Number(input.value);
      }
    }
    run(values);
  });
  box.append(button);
}

// python/lsfm_analyzer/web/panels.ts
var FORM_STYLE = `
  .part { overflow: auto; }
  .body { padding: 8px 12px; }
  .body > * { margin: 0 0 8px; }
  fieldset.plain { border: 0; padding: 0; margin: 0; }
  label {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    margin: 3px 0;
    overflow-wrap: anywhere;
  }
  label.check { justify-content: flex-start; gap: 6px; }
  label input[type="checkbox"] { margin: 0; }
  input[type="number"], input[type="text"] { width: 90px; }
  select { width: 160px; }
  input[type="file"] { display: block; max-width: 100%; }
  .buttons { display: flex; flex-wrap: wrap; gap: 6px; margin: 6px 0 2px; }
  .description { margin: 2px 0 6px; white-space: pre-line; color: var(--_muted); }
  .hint { color: var(--_muted); }
  .properties { display: grid; grid-template-columns: auto 1fr; }
  .properties { gap: 0 8px; margin: 4px 0; font-variant-numeric: tabular-nums; }
  .properties dt { color: var(--_muted); }
  .properties dd { margin: 0; }
  .slider {
    display: grid;
    grid-template-columns: 13ch minmax(0, 1fr) 5ch;
    align-items: center;
    gap: 6px;
    margin: 3px 0;
  }
  .slider input { width: 100%; min-width: 0; margin: 0; }
  .slider output { text-align: right; font-variant-numeric: tabular-nums; }
`;
var TABLE_PART_STYLE = `
  :host { height: 300px; }
  .table { flex: 1; overflow: auto; min-height: 0; }
`;
var TablePart = class extends Part {
  table;
  constructor(element) {
    super(
      element,
      TABLE_PART_STYLE + TABLE_STYLE,
      `${TABLE_HEAD_HTML}<div class="table" data-testid="table"></div>`
    );
    this.table = new Table(this.find("table"));
    this.table.clicked = (line) => this.link?.select(line, true);
  }
  changed(what) {
    const link = this.link;
    if (what === "status") {
      this.showStatus();
    } else if (what === "lines") {
      this.table.setLines(link?.lines ?? new Float64Array());
      this.table.select(link?.selected ?? -1);
    } else if (what === "selected") {
      const line = link?.selected ?? -1;
      this.table.select(line);
      if (line >= 0) {
        this.table.reveal(line);
      }
    }
  }
};
var Panel = class extends Part {
  /** Whether a read of the session's state is due. */
  due = false;
  /** Counts the reads, so that a late answer is dropped. */
  asked = 0;
  /** Whether the panel can change the session. */
  get live() {
    return this.link?.live ?? false;
  }
  /** Read what the panel shows of the session, once for changes told together. */
  readSoon() {
    if (this.due || !this.live) {
      return;
    }
    this.due = true;
    queueMicrotask(() => {
      this.due = false;
      void this.readNow();
    });
  }
  /** Read the answers to `headers` and show them, unless a newer read is under way. */
  async readNow() {
    const link = this.link;
    if (link === null) {
      return;
    }
    const at = ++this.asked;
    try {
      const replies = await Promise.all(this.questions().map((header) => link.ask(header)));
      if (at === this.asked && this.link === link) {
        this.answered(replies);
      }
    } catch (error) {
      if (this.link === link) {
        this.report(error);
      }
    }
  }
};
var DETECTOR_STYLE = `
  :host { height: 560px; }
`;
var DETECTOR_HTML = `<div class="body">
  <button type="button" class="primary" data-testid="detect">Detect</button>
  <fieldset data-testid="preprocessing"><legend>Preprocessing</legend></fieldset>
  <fieldset>
    <legend>Detector ${guideButton("detector")}</legend>
    <label>detector <select data-testid="detector"></select></label>
    <label>preset <select data-testid="preset"></select></label>
    <details data-testid="tune">
      <summary data-testid="tune-summary">Profile</summary>
      <div class="guide-row">How the sliders work ${guideButton("profile-sliders")}</div>
      <fieldset class="plain" data-testid="tune-controls">
        <div data-testid="tune-sliders"></div>
        <div class="buttons">
          <button type="button" data-testid="tune-auto" disabled>Auto from image</button>
          <button type="button" data-testid="tune-apply">Apply</button>
          <button type="button" data-testid="tune-reset">Reset</button>
        </div>
      </fieldset>
      <dl class="properties" data-testid="tune-properties"></dl>
    </details>
    <fieldset class="plain" data-testid="parameters"></fieldset>
  </fieldset>
</div>`;
var DetectorPart = class extends Panel {
  built = "";
  presets = "";
  sliders = { ...FIRST_SLIDERS };
  suggested = null;
  /** The image whose properties are stated, -1 for none. */
  analyzed = -1;
  constructor(element) {
    super(element, DETECTOR_STYLE + FORM_STYLE, DETECTOR_HTML);
    const preprocessing = this.find("preprocessing");
    for (const [name, step] of Object.entries(PREPROCESSING)) {
      const input = control(preprocessing, name, name, "number", (value) => {
        this.change({ op: "set_preprocessing", [name]: value });
      });
      input.step = String(step);
    }
    const detector = this.find("detector");
    detector.addEventListener("change", () => {
      this.find("preset").value = "";
      this.change({ op: "set_detector", detector: detector.value });
    });
    const preset = this.find("preset");
    preset.addEventListener("change", () => {
      if (preset.value !== "") {
        this.change({ op: "apply_preset", preset: preset.value }, true);
      }
    });
    this.find("detect").addEventListener("click", () => void this.link?.detect());
    buildSliderRows(this.find("tune-sliders"), (name, value) => {
      this.sliders[name] = value;
      this.showSliders();
    });
    this.showSliders();
    this.showAnalysis(null);
    this.find("tune-auto").addEventListener("click", () => {
      this.sliders = { ...this.suggested ?? this.sliders };
      this.showSliders();
    });
    this.find("tune-reset").addEventListener("click", () => {
      this.sliders = { ...FIRST_SLIDERS };
      this.showSliders();
    });
    this.find("tune-apply").addEventListener("click", () => {
      this.change({ op: "apply_profile", ...this.sliders });
    });
    this.find("tune").addEventListener("toggle", () => void this.analyze());
  }
  changed(what) {
    if (what === "status") {
      this.showStatus();
      this.holdControls();
    } else if (what === "image") {
      this.readSoon();
      void this.analyze();
    }
  }
  questions() {
    return [{ op: "detector" }, { op: "preprocessing" }, { op: "parameters" }];
  }
  answered([detector, preprocessing, parameters]) {
    const names = detector.header.detectors;
    const select = this.find("detector");
    select.replaceChildren(...names.map((name) => new Option(name)));
    select.value = String(detector.header.detector);
    const presets = detector.header.presets;
    const preset = this.find("preset");
    const offered = JSON.stringify([detector.header.detector, presets]);
    if (offered !== this.presets) {
      this.presets = offered;
      preset.replaceChildren(
        new Option("choose a preset", ""),
        ...presets.map((name) => new Option(name))
      );
    }
    preset.dataset.offered = String(presets.length > 0);
    this.find("tune").dataset.offered = String(detector.header.profile === true);
    const values = preprocessing.header.preprocessing;
    for (const name of Object.keys(PREPROCESSING)) {
      show2(this.find(name), values[name]);
    }
    this.built = showParameters(
      this.find("parameters"),
      parameters.header.parameters,
      this.built,
      (name, value) => this.change({ op: "set_parameters", values: { [name]: value } })
    );
    this.holdControls();
  }
  /**
   * Change the session's settings; the preset shown stays only where the change
   * is the preset.
   */
  change(header, preset = false) {
    if (!this.live) {
      return;
    }
    if (!preset) {
      this.find("preset").value = "";
    }
    this.find("error").textContent = "";
    void this.link.change([header]);
  }
  holdControls() {
    const live = this.live;
    const preset = this.find("preset");
    preset.disabled = !live || preset.dataset.offered !== "true";
    this.find("tune-controls").disabled = !live || this.find("tune").dataset.offered !== "true";
    this.find("detect").disabled = !live || this.link?.image === null;
    this.find("detect").textContent = this.link?.busy() ? "Detecting..." : "Detect";
  }
  showSliders() {
    showSliderValues((name) => this.find(name), this.sliders);
  }
  /** State the image's properties where the profile is open. */
  async analyze() {
    const link = this.link;
    const open2 = this.find("tune").open;
    if (!open2 || !link?.live || link.image === null || link.version === this.analyzed) {
      return;
    }
    const version = link.version;
    this.analyzed = version;
    try {
      const found = await link.ask({ op: "suggest_profile" });
      if (this.link === link && this.analyzed === version) {
        this.showAnalysis(found.header);
      }
    } catch (error) {
      if (this.link === link) {
        this.analyzed = -1;
        this.showAnalysis(null);
        this.report(error);
      }
    }
  }
  showAnalysis(found) {
    this.suggested = found && suggestedSliders(found);
    this.find("tune-auto").disabled = found === null;
    this.find("tune-properties").replaceChildren(...propertyItems(found));
  }
  bind(link) {
    if (link !== this.link) {
      this.analyzed = -1;
    }
    super.bind(link);
  }
};
var TOOLS_STYLE = `
  :host { height: 360px; }
  .tools fieldset { margin: 0 0 8px; }
`;
var TOOLS_HTML = `<div class="body">
  <div class="buttons">
    <button type="button" data-testid="undo">Undo</button>
    <span data-testid="steps"></span>
  </div>
  <div class="tools" data-testid="tools"></div>
</div>`;
var ToolsPart = class extends Panel {
  /** The names of the tools to show, null for all. */
  names = null;
  tools = [];
  boxes = /* @__PURE__ */ new Map();
  /** What the tools show besides lines; its marks go to the views of the link. */
  results;
  /** The lines last seen, to tell others from the same ones read again. */
  lines = new Float64Array();
  running = 0;
  constructor(element) {
    super(element, TOOLS_STYLE + FORM_STYLE + RESULTS_STYLE, TOOLS_HTML);
    this.results = new ToolResults(
      {
        ask: (header) => this.link.ask(header),
        busy: (change) => {
          this.running += change;
          this.showStatus();
        },
        settled: () => this.live && this.link.detected && !this.link.busy(),
        selected: () => this.link?.selected ?? -1
      },
      { show: (marks) => this.link?.setMarks(this, marks) }
    );
    this.find("undo").addEventListener("click", () => {
      void this.link?.apply({ op: "undo" });
    });
    this.holdControls();
  }
  bind(link) {
    if (link !== this.link) {
      this.forget();
    }
    super.bind(link);
  }
  /** Drop what was built and shown for the session before. */
  forget() {
    this.results.offer([]);
    this.tools = [];
    this.boxes.clear();
    this.lines = new Float64Array();
    this.find("tools").replaceChildren();
  }
  /** Show only these tools, or with null all of them. */
  choose(names) {
    this.names = names;
    this.showTools();
  }
  changed(what) {
    const link = this.link;
    if (what === "status") {
      this.showStatus();
      this.holdControls();
      this.results.update();
    } else if (what === "image") {
      this.readSoon();
    } else if (what === "lines" && link !== null) {
      if (!link.detected || !sameNumbers(link.lines, this.lines)) {
        this.lines = link.lines;
        this.results.dropLines(link.detected);
      }
      this.holdControls();
      this.results.update();
    } else if (what === "selected") {
      this.results.update();
    }
  }
  showStatus() {
    super.showStatus();
    if (this.running > 0) {
      this.root.host.setAttribute("data-busy", "true");
    }
  }
  questions() {
    return [{ op: "tools" }, { op: "tool_results" }];
  }
  answered([tools, kept]) {
    this.tools = tools.header.tools;
    this.showTools();
    this.results.read(kept);
  }
  showTools() {
    const offered = this.names === null ? this.tools : this.named(this.names);
    const before = this.boxes;
    this.boxes = new Map(
      offered.map((tool) => {
        const built = JSON.stringify(tool);
        const old = before.get(tool.name);
        if (old?.built === built) {
          return [tool.name, old];
        }
        const box = this.build(tool);
        if (old !== void 0) {
          takeOver(old.box, box);
        }
        return [tool.name, { built, box }];
      })
    );
    this.results.offer(offered.map((tool) => tool.name));
    place(
      this.find("tools"),
      [...this.boxes.values()].map(({ box }) => box)
    );
    this.holdControls();
  }
  /** The tools of these names, in their order; unknown names are reported. */
  named(names) {
    const known = new Map(this.tools.map((tool) => [tool.name, tool]));
    const unknown = names.filter((name) => !known.has(name));
    if (this.tools.length > 0 && unknown.length > 0) {
      this.report(new Error(`there is no tool ${unknown.join(", ")}`));
    }
    return names.flatMap((name) => known.get(name) ?? []);
  }
  build(tool) {
    const box = document.createElement("fieldset");
    box.dataset.testid = "tool";
    box.dataset.tool = tool.name;
    fillTool(box, tool, "legend", (values) => {
      const link = this.link;
      if (!link?.live) {
        return;
      }
      this.find("error").textContent = "";
      if (tool.follows) {
        this.results.follow(tool.name, values);
        return;
      }
      const selected = link.selected;
      void link.apply({ op: "run_tool", name: tool.name, values, selected });
    });
    box.append(this.results.area(tool.name));
    return box;
  }
  holdControls() {
    const link = this.link;
    const ready = this.live && link.detected && !link.busy();
    for (const run of this.root.querySelectorAll('[data-testid="run"]')) {
      run.disabled = !ready;
    }
    const steps = link?.steps.length ?? 0;
    this.find("undo").disabled = !ready || steps === 0;
    this.find("steps").textContent = steps === 0 ? "" : `${steps} step(s)`;
  }
};
var EVALUATION_PART_STYLE = `
  :host { height: 560px; }
`;
var EvaluationPart = class extends Part {
  evaluation = null;
  /** The link the evaluation was made for, and the lines it has seen. */
  of = null;
  lines = new Float64Array();
  busyCount = 0;
  constructor(element) {
    super(
      element,
      EVALUATION_PART_STYLE + FORM_STYLE + VALUES_STYLE + TABLE_STYLE + EVALUATION_STYLE,
      `<div class="body" data-testid="body"></div>`
    );
  }
  bind(link) {
    if (link !== this.link) {
      this.drop();
    }
    super.bind(link);
  }
  dispose() {
    this.drop();
    super.dispose();
  }
  showStatus() {
    super.showStatus();
    if (this.busyCount > 0) {
      this.root.host.setAttribute("data-busy", "true");
    }
  }
  changed(what) {
    const link = this.link;
    if (link?.live && this.of !== link) {
      this.make(link);
    }
    const evaluation = this.evaluation;
    if (what === "status") {
      this.showStatus();
    }
    if (evaluation === null || link === null) {
      return;
    }
    if (what === "image") {
      evaluation.outdate();
    } else if (what === "lines") {
      const other = !link.detected || !sameNumbers(link.lines, this.lines);
      this.lines = link.lines;
      evaluation.follow(other);
    } else if (what === "selected") {
      evaluation.selectionChanged();
    }
    if (what === "status" || what === "lines" || what === "image") {
      evaluation.holdControls();
      evaluation.update();
    }
  }
  /** Make the evaluation of a session, and let its views draw and pick for it. */
  make(link) {
    this.of = link;
    const box = this.renew();
    box.innerHTML = EVALUATION_HTML;
    this.lines = link.lines;
    const current = () => box.parentNode !== null;
    const evaluation = new Evaluation({
      find: (name) => box.querySelector(`[data-testid="${name}"]`),
      ask: (header, buffers) => link.ask(header, buffers),
      report: (error) => current() && this.report(error),
      clearError: () => current() && (this.find("error").textContent = ""),
      busy: (change) => {
        this.busyCount += change;
        this.showStatus();
      },
      canvas: {
        setOverlay: (overlay) => current() && link.setOverlay(overlay),
        coloredBy: (from) => current() && link.setColoredBy(from),
        reveal: (x, y) => current() && link.reveal(x, y)
      },
      lines: () => link.lines,
      settled: () => link.detected && !link.busy(),
      selected: () => link.selected,
      select: (line) => current() && link.select(line, true)
    });
    this.evaluation = evaluation;
    link.picker = {
      pickable: (lines) => evaluation.pickable(lines),
      pick: (x, y, reach, nearest) => evaluation.pick(x, y, reach, nearest)
    };
    evaluation.open(true);
  }
  drop() {
    if (this.of !== null) {
      this.of.picker = null;
      this.of.setOverlay(null);
      this.of.setColoredBy(null);
    }
    this.of = null;
    this.evaluation = null;
    this.renew();
  }
  /**
   * Put an empty box in place of the evaluation's, so that a reply that comes
   * late writes into one that is shown no more.
   */
  renew() {
    const box = document.createElement("div");
    box.className = "body";
    box.dataset.testid = "body";
    this.find("body").replaceWith(box);
    return box;
  }
};

// python/lsfm_analyzer/web/pairlink.ts
var SIDES2 = ["left", "right"];
function otherSide(side) {
  return side === "left" ? "right" : "left";
}
function sideTransport(base, side) {
  return {
    request: (header, buffers) => base.request({ ...header, side }, buffers),
    follow: (changed) => base.follow?.((notice) => {
      if (notice.side === side) {
        changed({ ...notice, side: void 0 });
      }
    })
  };
}
var PairLink = class {
  /** @param transport - Reaches the pair, or null for views without one. */
  constructor(transport) {
    this.transport = transport;
    this.left = new SessionLink(transport && sideTransport(transport, "left"));
    this.right = new SessionLink(transport && sideTransport(transport, "right"));
    for (const side of SIDES2) {
      this.side(side).subscribe((what) => this.sideChanged(what));
    }
    transport?.follow?.((notice) => {
      if (notice.pair === true) {
        this.readSoon();
      }
    });
  }
  transport;
  left;
  right;
  /** The matches, a left and a right line each. */
  pairs = new Int32Array();
  /** The descriptor distance of each match, NaN for one set by hand. */
  distances = new Float64Array();
  /** The matcher that made the matches, or null where there are none. */
  matcher = null;
  /** The 3D lines, six numbers each. */
  segments = new Float64Array();
  /** The match each 3D line was made of. */
  segmentMatches = new Int32Array();
  /** Whether there are 3D lines, even none. */
  reconstructed = false;
  /** Why a match has no 3D line, by the match. */
  skipped = /* @__PURE__ */ new Map();
  calibration = null;
  /** Width and height of the left picture as loaded, before any scaling. */
  size = null;
  matchers = [];
  error = "";
  partners = {
    left: /* @__PURE__ */ new Map(),
    right: /* @__PURE__ */ new Map()
  };
  views = /* @__PURE__ */ new Set();
  pending = 0;
  queue = Promise.resolve();
  opened = null;
  readDue = false;
  get live() {
    return this.transport !== null;
  }
  side(side) {
    return side === "left" ? this.left : this.right;
  }
  subscribe(view) {
    this.views.add(view);
    return () => this.views.delete(view);
  }
  busy() {
    return this.pending > 0 || this.readDue || this.left.busy() || this.right.busy();
  }
  /** What went wrong last, of the pair or of a picture. */
  problem() {
    if (this.error !== "") {
      return this.error;
    }
    for (const side of SIDES2) {
      const error = this.side(side).error;
      if (error !== "") {
        return `${side} picture: ${error}`;
      }
    }
    return "";
  }
  /** Read both pictures for the first view, and detect where one lacks lines. */
  open() {
    this.opened ??= (async () => {
      await Promise.all([this.left.open(), this.right.open()]);
      await this.queued(() => this.read());
    })();
    return this.opened;
  }
  /** Read the two pictures and what lies between them anew. */
  sync() {
    this.left.sync(true, true);
    this.right.sync(true, true);
    this.readSoon();
  }
  load(side, data) {
    return this.side(side).load(data);
  }
  match(matcher, values) {
    return this.act({ op: "match", matcher, values });
  }
  join(left, right) {
    return this.act({ op: "set_matches", add: [left, right] });
  }
  unjoin(left) {
    return this.act({ op: "set_matches", remove: left });
  }
  calibrate(header) {
    return this.act({ op: "set_calibration", ...header });
  }
  reconstruct() {
    return this.act({ op: "reconstruct" });
  }
  /** The content of a file the session writes, or null where it refuses. */
  async export(what) {
    let text = null;
    await this.queued(async () => {
      text = textOf(await this.ask({ op: "export", what }));
    });
    return text;
  }
  /** The line of the other picture that `line` is matched with, or -1. */
  partner(side, line) {
    return this.partners[side].get(line) ?? -1;
  }
  /** The row of the match of a left line, or -1. */
  matchRow(left) {
    for (let row = 0; 2 * row < this.pairs.length; row++) {
      if (this.pairs[2 * row] === left) {
        return row;
      }
    }
    return -1;
  }
  /**
   * Take what a person has clicked in one picture: the line with its partner,
   * or with `alone` the line only, which keeps the other picture's selection so
   * that the two can be joined.
   */
  choose(side, line, alone = false) {
    const link = this.side(side);
    const other = this.side(otherSide(side));
    link.select(line, true);
    if (alone) {
      return;
    }
    const partner = this.partner(side, line);
    if (partner >= 0) {
      other.select(partner, true);
      return;
    }
    const kept = line >= 0 && other.selected >= 0 && this.partner(otherSide(side), other.selected) < 0;
    if (!kept) {
      other.select(-1, true);
    }
  }
  async ask(header) {
    if (this.transport === null) {
      throw new Error("these views have no session");
    }
    const reply = await this.transport.request(header);
    if (reply.header.status === "error") {
      throw new Error(String(reply.header.error));
    }
    return reply;
  }
  act(header) {
    return this.queued(async () => this.take(await this.ask(header)));
  }
  async read() {
    this.take(await this.ask({ op: "matches" }));
  }
  take(reply) {
    const { header, buffers } = reply;
    const arrays = header.arrays;
    const at = (name) => arrays.findIndex((one) => one.name === name);
    const found = (name) => at(name) < 0 ? null : buffers[at(name)];
    this.pairs = new Int32Array(found("pairs") ?? new ArrayBuffer(0));
    this.distances = new Float64Array(found("distances") ?? new ArrayBuffer(0));
    this.matcher = header.matcher;
    this.reconstructed = found("segments") !== null;
    this.segments = new Float64Array(found("segments") ?? new ArrayBuffer(0));
    this.segmentMatches = new Int32Array(found("segment_matches") ?? new ArrayBuffer(0));
    this.skipped = new Map(header.skipped);
    this.calibration = header.calibration;
    this.size = header.size;
    this.matchers = header.matchers;
    this.partners.left.clear();
    this.partners.right.clear();
    for (let at2 = 0; at2 < this.pairs.length; at2 += 2) {
      this.partners.left.set(this.pairs[at2], this.pairs[at2 + 1]);
      this.partners.right.set(this.pairs[at2 + 1], this.pairs[at2]);
    }
    this.tell("state");
  }
  sideChanged(what) {
    if (what === "lines") {
      this.tell("lines");
      this.readSoon();
    } else if (what === "image" || what === "selected" || what === "status") {
      this.tell(what);
    }
  }
  /** Read what lies between the pictures anew, once a view has read it. */
  readSoon() {
    if (this.readDue || this.opened === null || !this.live) {
      return;
    }
    this.readDue = true;
    void this.queued(() => {
      this.readDue = false;
      return this.read();
    });
  }
  tell(what) {
    for (const view of this.views) {
      view(what);
    }
  }
  /** Run `work` after the work before it, busy until then, and report. */
  queued(work) {
    this.pending += 1;
    this.tell("status");
    const done = this.queue.then(async () => {
      this.error = "";
      try {
        await work();
      } catch (error) {
        this.error = error instanceof Error ? error.message : String(error);
      }
    });
    this.queue = done.then(() => {
      this.pending -= 1;
      this.tell("status");
    });
    return this.queue;
  }
};

// python/lsfm_analyzer/web/pairparts.ts
var REACH = 6;
var CLICK = 4;
var PAIR_STYLE = `
  .toolbar {
    display: flex;
    flex-wrap: wrap;
    gap: 4px 12px;
    align-items: center;
    padding: 6px 8px;
    background: var(--_panel);
    border-bottom: 1px solid var(--_line);
  }
  .toolbar details { margin: 0; padding: 0 8px; }
  .toolbar summary { padding: 3px 0; font-weight: normal; }
  .toolbar label { display: flex; gap: 4px; align-items: center; }
  .toolbar input[type="number"] { width: 72px; }
  .toolbar input[type="checkbox"] { margin: 0; }
  .toolbar input[type="file"] { max-width: 190px; font-size: 11px; }
  details { position: relative; }
  .values {
    position: absolute;
    z-index: 2;
    top: 100%;
    left: 0;
    display: grid;
    gap: 3px;
    min-width: 230px;
    padding: 8px;
    background: var(--_bg);
    border: 1px solid var(--_line);
    border-radius: calc(var(--_radius) + 2px);
    box-shadow: 0 8px 24px rgba(16, 24, 40, 0.16);
  }
  .values label { justify-content: space-between; }
  .stage { position: relative; flex: 1; min-height: 0; background: ${STAGE}; }
  .stage canvas {
    position: absolute;
    inset: 0;
    width: 100%;
    height: 100%;
    touch-action: none;
    cursor: crosshair;
  }
  .status { padding: 2px 8px; font-variant-numeric: tabular-nums; }
  .hint { padding: 0 8px 4px; color: var(--_muted); font-size: 12px; }
`;
var PairPart = class {
  root;
  link = null;
  stop = () => {
  };
  frame = 0;
  constructor(element, style, html) {
    this.root = element.shadowRoot ?? element.attachShadow({ mode: "open" });
    this.root.innerHTML = `<style>${PART_STYLE}${GUIDE_STYLE}${PAIR_STYLE}${style}</style>
      <div class="part">${html}<div class="error" role="alert" data-testid="error"></div></div>`;
    installGuides(this.root);
  }
  bind(link) {
    if (link === this.link) {
      return;
    }
    this.stop();
    this.link = link;
    this.stop = link?.subscribe((what) => this.changed(what)) ?? (() => {
    });
    this.changed("state");
    this.changed("status");
    if (link?.live) {
      void link.open();
    }
  }
  dispose() {
    closeGuide(this.root);
    this.bind(null);
    cancelAnimationFrame(this.frame);
    this.frame = 0;
  }
  find(name) {
    return this.root.querySelector(`[data-testid="${name}"]`);
  }
  showStatus() {
    this.find("error").textContent = this.link?.problem() ?? "";
    this.root.host.setAttribute("data-busy", String(this.link?.busy() ?? false));
  }
  /** Draw once, however many changes are told one after the other. */
  redraw() {
    if (this.frame === 0) {
      this.frame = requestAnimationFrame(() => {
        this.frame = 0;
        this.draw();
      });
    }
  }
};
function prepare(canvas) {
  const ratio = window.devicePixelRatio;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
  }
  const context = canvas.getContext("2d");
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.clearRect(0, 0, width, height);
  return { context, width, height };
}
function follow(canvas, handlers) {
  let press = null;
  const at = (event) => {
    const box = canvas.getBoundingClientRect();
    return [event.clientX - box.left, event.clientY - box.top];
  };
  canvas.addEventListener("pointerdown", (event) => {
    if (event.button !== 0) {
      return;
    }
    const [x, y] = at(event);
    press = { x, y, lastX: x, lastY: y, moved: false };
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener("pointermove", (event) => {
    const [x, y] = at(event);
    if (press === null) {
      handlers.move(x, y);
      return;
    }
    press.moved ||= Math.hypot(x - press.x, y - press.y) > CLICK;
    if (press.moved) {
      handlers.drag(press.x, press.y, x - press.lastX, y - press.lastY, event);
    }
    press.lastX = x;
    press.lastY = y;
  });
  canvas.addEventListener("pointerup", (event) => {
    if (press !== null && !press.moved) {
      handlers.click(...at(event), event);
    }
    press = null;
  });
  canvas.addEventListener("pointercancel", () => press = null);
  canvas.addEventListener("pointerleave", () => handlers.leave());
  canvas.addEventListener(
    "wheel",
    (event) => {
      event.preventDefault();
      handlers.wheel(...at(event), Math.exp(-event.deltaY * 15e-4));
    },
    { passive: false }
  );
}
function joined(link, left, right) {
  return right >= 0 && link.partner("left", left) === right;
}
function written(value) {
  return Math.abs(value) >= 100 ? value.toFixed(0) : value.toPrecision(3);
}
function matchColor(line, alpha = 1) {
  return `hsla(${Math.round(line * 137.508 % 360)}, 90%, 60%, ${alpha})`;
}
var bitmaps = /* @__PURE__ */ new WeakMap();
function bitmapOf(image) {
  let bitmap = bitmaps.get(image);
  if (bitmap === void 0) {
    bitmap = document.createElement("canvas");
    bitmap.width = image.width;
    bitmap.height = image.height;
    const context = bitmap.getContext("2d");
    const data = context.createImageData(image.width, image.height);
    const rgba = new Uint32Array(data.data.buffer);
    for (let at = 0; at < rgba.length; at++) {
      rgba[at] = 4278190080 | image.pixels[at] * 65793;
    }
    context.putImageData(data, 0, 0);
    bitmaps.set(image, bitmap);
  }
  return bitmap;
}
var GAP = 12;
var MATCHES_STYLE = `
  :host { height: 520px; }
  .choose {
    position: absolute;
    top: 0;
    bottom: 0;
    width: calc(50% - ${GAP / 2}px);
    display: flex;
    flex-direction: column;
    gap: 8px;
    align-items: center;
    justify-content: center;
    color: #eee;
    text-align: center;
  }
  .choose.right { right: 0; }
`;
var MATCHES_HTML = `
  <div class="toolbar">
    <label>matcher <select data-testid="matcher"></select></label>
    <details data-testid="matcher-values">
      <summary>Values</summary>
      <div class="values" data-testid="values"></div>
    </details>
    <button type="button" class="primary" data-testid="match">Match</button>
    <button type="button" data-testid="join">Join the two lines</button>
    <button type="button" data-testid="remove">Remove match</button>
    <label><input type="checkbox" data-testid="links" checked> all links</label>
    <button type="button" data-testid="matches-csv">Save CSV</button>
    <button type="button" data-testid="fit">Fit</button>
    <label>left <input type="file" accept="image/*" data-testid="file-left"></label>
    <label>right <input type="file" accept="image/*" data-testid="file-right"></label>
    ${guideButton("matching")}
  </div>
  <div class="stage" data-testid="stage">
    <canvas data-testid="pictures"></canvas>
    <label class="choose left" data-testid="choose-left">
      Choose the left picture or drop it here.
      <input type="file" accept="image/*" aria-label="Left picture"
        data-testid="drop-left">
    </label>
    <label class="choose right" data-testid="choose-right">
      Choose the right picture or drop it here.
      <input type="file" accept="image/*" aria-label="Right picture"
        data-testid="drop-right">
    </label>
  </div>
  <div class="status" data-testid="count"></div>
  <div class="hint">
    Click a line to select it and its partner. To join two lines, click one in each
    picture, with Shift if the second has a match. Wheel zooms, drag pans.
  </div>
`;
var MatchesPart = class extends PairPart {
  canvas;
  view = { zoom: 1, dx: 0, dy: 0 };
  /** The sizes of the pictures the view was fitted to. */
  sizes = "";
  hover = null;
  built = "";
  /** The values a person has chosen for each matcher. */
  chosen = /* @__PURE__ */ new Map();
  constructor(element) {
    super(element, MATCHES_STYLE, MATCHES_HTML);
    this.canvas = this.find("pictures");
    new ResizeObserver(() => this.redraw()).observe(this.canvas);
    follow(this.canvas, {
      drag: (_x, _y, dx, dy) => this.pan(dx, dy),
      click: (x, y, event) => this.click(x, y, event.shiftKey),
      move: (x, y) => this.point(this.hit(x, y)),
      leave: () => this.point(null),
      wheel: (x, y, factor) => this.zoom(x, y, factor)
    });
    this.find("matcher").addEventListener("change", () => this.showValues());
    this.find("match").addEventListener("click", () => {
      const matcher = this.find("matcher").value;
      void this.link?.match(matcher, this.chosen.get(matcher) ?? {});
    });
    this.find("join").addEventListener("click", () => {
      const link = this.link;
      if (link !== null) {
        void link.join(link.left.selected, link.right.selected);
      }
    });
    this.find("remove").addEventListener("click", () => {
      void this.link?.unjoin(this.link.left.selected);
    });
    this.find("links").addEventListener("change", () => this.redraw());
    this.find("fit").addEventListener("click", () => {
      this.view = { zoom: 1, dx: 0, dy: 0 };
      this.redraw();
    });
    this.find("matches-csv").addEventListener("click", async () => {
      const text = await this.link?.export("matches_csv");
      if (typeof text === "string") {
        save("matches.csv", text, "text/csv");
      }
    });
    for (const side of SIDES2) {
      for (const name of [`file-${side}`, `drop-${side}`]) {
        const input = this.find(name);
        input.addEventListener("change", () => {
          const file = input.files?.[0];
          input.value = "";
          void this.load(side, file);
        });
      }
    }
    const stage = this.find("stage");
    stage.addEventListener("dragover", (event) => event.preventDefault());
    stage.addEventListener("drop", (event) => {
      event.preventDefault();
      const box = stage.getBoundingClientRect();
      const side = event.clientX - box.left < box.width / 2 ? "left" : "right";
      void this.load(side, event.dataTransfer?.files[0]);
    });
  }
  bind(link) {
    if (link !== this.link) {
      this.built = "";
      this.sizes = "";
      this.hover = null;
    }
    super.bind(link);
  }
  changed(what) {
    if (what === "status") {
      this.showStatus();
    } else if (what === "state") {
      this.showMatchers();
    } else if (what === "lines") {
      this.hover = null;
    }
    this.showControls();
    this.redraw();
  }
  async load(side, file) {
    if (file !== void 0 && this.link?.live) {
      await this.link.load(side, await file.arrayBuffer());
    }
  }
  /** Offer the matchers, once their names are known. */
  showMatchers() {
    const matchers = this.link?.matchers ?? [];
    const key = matchers.map((one) => one.name).join();
    if (key === this.built) {
      return;
    }
    this.built = key;
    const select = this.find("matcher");
    const before = select.value;
    select.replaceChildren(...matchers.map((one) => new Option(one.name)));
    if (matchers.some((one) => one.name === before)) {
      select.value = before;
    }
    this.showValues();
  }
  showValues() {
    const select = this.find("matcher");
    const matcher = this.link?.matchers.find((one) => one.name === select.value);
    const list2 = this.find("values");
    if (matcher === void 0) {
      list2.replaceChildren();
      return;
    }
    select.title = matcher.description;
    const chosen = this.chosen.get(matcher.name) ?? {};
    this.chosen.set(matcher.name, chosen);
    list2.replaceChildren(
      ...matcher.parameters.map((value) => {
        const input = valueControl({
          ...value,
          default: chosen[value.name] ?? value.default
        });
        input.addEventListener("change", () => {
          if (input instanceof HTMLInputElement && input.type === "checkbox") {
            chosen[value.name] = input.checked;
          } else if (input.value === "") {
            delete chosen[value.name];
          } else {
            chosen[value.name] = Number(input.value);
          }
        });
        const label = document.createElement("label");
        label.title = value.description;
        label.append(value.name.replaceAll("_", " "), input);
        return label;
      })
    );
  }
  showControls() {
    const link = this.link;
    const busy = link?.busy() ?? true;
    const lines = (side) => (link?.side(side).lines.length ?? 0) / 6;
    const left = link?.left.selected ?? -1;
    const right = link?.right.selected ?? -1;
    const matched = link !== null && joined(link, left, right);
    this.find("match").disabled = busy || !link?.live || lines("left") === 0 || lines("right") === 0;
    this.find("join").disabled = busy || left < 0 || right < 0 || matched;
    this.find("remove").disabled = busy || !matched;
    this.find("matches-csv").disabled = busy || link?.matcher === null || link === null;
    for (const side of SIDES2) {
      this.find(`choose-${side}`).hidden = (link?.side(side).image ?? null) !== null || !(link?.live ?? false);
    }
    this.find("count").textContent = this.describe();
  }
  describe() {
    const link = this.link;
    if (link === null) {
      return "";
    }
    const lines = SIDES2.map((side) => `${side} ${link.side(side).lines.length / 6} lines`);
    const matches = link.matcher === null ? "not matched" : `${link.pairs.length / 2} matches`;
    const left = link.left.selected;
    const right = link.right.selected;
    let chosen = "";
    if (left >= 0 || right >= 0) {
      const name = (line) => line < 0 ? "none" : String(line);
      chosen = ` · selected left ${name(left)}, right ${name(right)}`;
      const row = left < 0 ? -1 : link.matchRow(left);
      if (row >= 0 && joined(link, left, right)) {
        const distance = link.distances[row];
        chosen += Number.isNaN(distance) ? ", matched by hand" : `, distance ${distance.toFixed(3)}`;
      }
    }
    return `${matches} · ${lines.join(", ")}${chosen}`;
  }
  panes(width, height) {
    const half = (width - GAP) / 2;
    const pane = (side) => {
      const image = this.link?.side(side).image ?? null;
      if (image === null || half <= 0 || height <= 0) {
        return null;
      }
      const s = Math.min(half / image.width, height / image.height) * this.view.zoom;
      const left = side === "left" ? 0 : half + GAP;
      return {
        left,
        width: half,
        height,
        s,
        ox: left + half / 2 - (image.width / 2 + this.view.dx * image.width - 0.5) * s,
        oy: height / 2 - (image.height / 2 + this.view.dy * image.height - 0.5) * s
      };
    };
    return { left: pane("left"), right: pane("right") };
  }
  /** The pane at a place of the canvas, and its side. */
  paneAt(x, y) {
    const panes = this.panes(this.canvas.clientWidth, this.canvas.clientHeight);
    for (const side of SIDES2) {
      const pane = panes[side];
      if (pane !== null && x >= pane.left && x <= pane.left + pane.width && y >= 0) {
        return { side, pane };
      }
    }
    return null;
  }
  hit(x, y) {
    const found = this.paneAt(x, y);
    if (found === null || this.link === null) {
      return null;
    }
    const { side, pane } = found;
    const line = nearestLine(
      this.link.side(side).lines,
      (x - pane.ox) / pane.s,
      (y - pane.oy) / pane.s,
      REACH / pane.s
    );
    return { side, line };
  }
  point(hit) {
    const next = hit !== null && hit.line >= 0 ? hit : null;
    if (next?.side !== this.hover?.side || next?.line !== this.hover?.line) {
      this.hover = next;
      this.redraw();
    }
  }
  click(x, y, shift) {
    const hit = this.hit(x, y);
    if (hit !== null && (hit.line >= 0 || !shift)) {
      this.link.choose(hit.side, hit.line, shift);
    }
  }
  pan(dx, dy) {
    const panes = this.panes(this.canvas.clientWidth, this.canvas.clientHeight);
    for (const side of SIDES2) {
      const pane = panes[side];
      const image = this.link?.side(side).image;
      if (pane !== null && image) {
        this.view.dx -= dx / (pane.s * image.width);
        this.view.dy -= dy / (pane.s * image.height);
        break;
      }
    }
    this.redraw();
  }
  /** Zoom about the point under the pointer, in both pictures alike. */
  zoom(x, y, factor) {
    const found = this.paneAt(x, y);
    const image = found && this.link?.side(found.side).image;
    if (!found || !image) {
      return;
    }
    const { pane } = found;
    const zoom = Math.min(40, Math.max(0.5, this.view.zoom * factor));
    const s = pane.s / this.view.zoom * zoom;
    const across = x - pane.left - pane.width / 2;
    const down = y - pane.height / 2;
    this.view.dx += (across / pane.s - across / s) / image.width;
    this.view.dy += (down / pane.s - down / s) / image.height;
    this.view.zoom = zoom;
    this.redraw();
  }
  /** The lines that are drawn over the others: the selected and hovered ones. */
  highlighted() {
    const found = { left: /* @__PURE__ */ new Set(), right: /* @__PURE__ */ new Set() };
    const link = this.link;
    if (link === null) {
      return found;
    }
    const add = (side, line) => {
      if (line < 0 || 6 * line >= link.side(side).lines.length) {
        return;
      }
      found[side].add(line);
      const partner = link.partner(side, line);
      if (partner >= 0) {
        found[side === "left" ? "right" : "left"].add(partner);
      }
    };
    for (const side of SIDES2) {
      add(side, link.side(side).selected);
    }
    if (this.hover !== null) {
      add(this.hover.side, this.hover.line);
    }
    return found;
  }
  draw() {
    const { context, width, height } = prepare(this.canvas);
    const link = this.link;
    if (link === null) {
      return;
    }
    const sizes = SIDES2.map((side) => {
      const image = link.side(side).image;
      return image === null ? "" : `${image.width}x${image.height}`;
    }).join();
    if (sizes !== this.sizes) {
      this.sizes = sizes;
      this.view = { zoom: 1, dx: 0, dy: 0 };
    }
    const panes = this.panes(width, height);
    const marked = this.highlighted();
    let drawn = 0;
    for (const side of SIDES2) {
      const pane = panes[side];
      const image = link.side(side).image;
      if (pane === null || image === null) {
        continue;
      }
      context.save();
      context.beginPath();
      context.rect(pane.left, 0, pane.width, pane.height);
      context.clip();
      context.imageSmoothingEnabled = pane.s < 4;
      context.drawImage(
        bitmapOf(image),
        pane.ox - pane.s / 2,
        pane.oy - pane.s / 2,
        image.width * pane.s,
        image.height * pane.s
      );
      drawn += this.drawLines(context, pane, side, marked[side]);
      context.restore();
    }
    const links = this.drawLinks(context, panes, marked);
    this.canvas.dataset.lines = String(drawn);
    this.canvas.dataset.links = String(links);
    this.canvas.dataset.selected = `${link.left.selected}:${link.right.selected}`;
  }
  drawLines(context, pane, side, marked) {
    const link = this.link;
    const lines = link.side(side).lines;
    const stroke = (line, color, width) => {
      const at = 6 * line;
      context.strokeStyle = color;
      context.lineWidth = width;
      context.beginPath();
      context.moveTo(pane.ox + pane.s * lines[at], pane.oy + pane.s * lines[at + 1]);
      context.lineTo(pane.ox + pane.s * lines[at + 2], pane.oy + pane.s * lines[at + 3]);
      context.stroke();
    };
    const colorFor = (line) => {
      const left = side === "left" ? line : link.partner("right", line);
      return link.partner(side, line) < 0 ? null : matchColor(left);
    };
    context.lineCap = "round";
    const count = lines.length / 6;
    for (let line = 0; line < count; line++) {
      if (!marked.has(line)) {
        const color = colorFor(line);
        stroke(line, color ?? "rgba(190, 190, 190, 0.45)", color === null ? 0.8 : 1.8);
      }
    }
    for (const line of marked) {
      stroke(line, "#fff", 5);
      stroke(line, colorFor(line) ?? "#ffb000", 2.5);
    }
    return count;
  }
  /** Join the middles of matched lines across the two pictures. */
  drawLinks(context, panes, marked) {
    const link = this.link;
    const { left, right } = panes;
    if (left === null || right === null) {
      return 0;
    }
    const all = this.find("links").checked;
    const middle = (pane, lines, line) => {
      const at = 6 * line;
      const x = pane.ox + pane.s * (lines[at] + lines[at + 2]) / 2;
      const y = pane.oy + pane.s * (lines[at + 1] + lines[at + 3]) / 2;
      const inside = x >= pane.left && x <= pane.left + pane.width && y >= 0 && y <= pane.height;
      return inside ? [x, y] : null;
    };
    let drawn = 0;
    const join = (one, other, width, alpha) => {
      if (6 * one >= link.left.lines.length || 6 * other >= link.right.lines.length) {
        return;
      }
      const from = middle(left, link.left.lines, one);
      const to = middle(right, link.right.lines, other);
      if (from !== null && to !== null) {
        context.strokeStyle = matchColor(one, alpha);
        context.lineWidth = width;
        context.beginPath();
        context.moveTo(...from);
        context.lineTo(...to);
        context.stroke();
        drawn += 1;
      }
    };
    const faint = Math.min(0.5, Math.max(0.16, 60 / (link.pairs.length / 2 || 1)));
    const highlighted = [];
    for (let at = 0; at < link.pairs.length; at += 2) {
      const [one, other] = [link.pairs[at], link.pairs[at + 1]];
      if (marked.left.has(one)) {
        highlighted.push([one, other]);
      } else if (all) {
        join(one, other, 0.8, faint);
      }
    }
    for (const [one, other] of highlighted) {
      join(one, other, 2.5, 1);
    }
    return drawn;
  }
};
var LINES3D_STYLE = `
  :host { height: 480px; }
  .stage canvas { cursor: grab; }
`;
var LINES3D_HTML = `
  <div class="toolbar">
    <details data-testid="calibration">
      <summary>Calibration</summary>
      <div class="values">
        <label>focal length (px) <input type="number" data-testid="focal"></label>
        <label>center x <input type="number" data-testid="cx"></label>
        <label>center y <input type="number" data-testid="cy"></label>
        <label>center x right <input type="number" data-testid="cx-right"></label>
        <label>baseline <input type="number" data-testid="baseline"></label>
        <button type="button" data-testid="calibrate">Use for a rectified pair</button>
        <label>or a calib.txt <input type="file" accept=".txt" data-testid="calib"></label>
        <button type="button" data-testid="forget">Remove calibration</button>
      </div>
    </details>
    <button type="button" class="primary" data-testid="reconstruct">Reconstruct</button>
    <label>color
      <select data-testid="color">
        <option value="depth">depth</option>
        <option value="distance">match distance</option>
      </select>
    </label>
    <button type="button" data-testid="front">Front view</button>
    <button type="button" data-testid="obj">Save OBJ</button>
    <button type="button" data-testid="csv3d">Save CSV</button>
    ${guideButton("lines-3d")}
  </div>
  <div class="stage"><canvas data-testid="space"></canvas></div>
  <div class="status" data-testid="count"></div>
  <div class="hint">Drag turns, Shift-drag moves, wheel zooms; a click selects a line.</div>
`;
var FIRST_SIGHT2 = { azimuth: -25, elevation: 15, zoom: 1, x: 0, y: 0 };
var Lines3DPart = class extends PairPart {
  canvas;
  sight = { ...FIRST_SIGHT2 };
  /** The calibration the fields were last filled from. */
  filled = "";
  /** Each line's two ends on the canvas as last drawn. */
  shown = [];
  constructor(element) {
    super(element, LINES3D_STYLE, LINES3D_HTML);
    this.canvas = this.find("space");
    new ResizeObserver(() => this.redraw()).observe(this.canvas);
    follow(this.canvas, {
      drag: (_x, _y, dx, dy, event) => {
        if (event.shiftKey) {
          this.sight.x += dx;
          this.sight.y += dy;
        } else {
          this.sight.azimuth += dx * 0.4;
          this.sight.elevation = Math.min(
            89,
            Math.max(-89, this.sight.elevation + dy * 0.4)
          );
        }
        this.redraw();
      },
      click: (x, y) => this.click(x, y),
      move: () => {
      },
      leave: () => {
      },
      wheel: (x, y, factor) => {
        const zoom = Math.min(60, Math.max(0.2, this.sight.zoom * factor));
        const grown = zoom / this.sight.zoom;
        const across = x - this.canvas.clientWidth / 2 - this.sight.x;
        const down = y - this.canvas.clientHeight / 2 - this.sight.y;
        this.sight.x -= across * (grown - 1);
        this.sight.y -= down * (grown - 1);
        this.sight.zoom = zoom;
        this.redraw();
      }
    });
    this.find("front").addEventListener("click", () => {
      this.sight = { ...FIRST_SIGHT2, azimuth: 0, elevation: 0 };
      this.redraw();
    });
    this.find("color").addEventListener("change", () => this.redraw());
    this.find("reconstruct").addEventListener("click", () => {
      void this.link?.reconstruct();
    });
    this.find("calibrate").addEventListener("click", () => this.calibrate());
    this.find("forget").addEventListener("click", () => {
      void this.link?.calibrate({ clear: true });
    });
    const calib = this.find("calib");
    calib.addEventListener("change", async () => {
      const file = calib.files?.[0];
      calib.value = "";
      if (file !== void 0) {
        await this.link?.calibrate({ middlebury: await file.text() });
      }
    });
    for (const [name, what, file] of [
      ["obj", "lines3d_obj", "lines3d.obj"],
      ["csv3d", "lines3d_csv", "lines3d.csv"]
    ]) {
      this.find(name).addEventListener("click", async () => {
        const text = await this.link?.export(what);
        if (typeof text === "string") {
          save(file, text, "text/plain");
        }
      });
    }
  }
  bind(link) {
    if (link !== this.link) {
      this.filled = "";
    }
    super.bind(link);
  }
  changed(what) {
    if (what === "status") {
      this.showStatus();
    } else if (what === "state") {
      this.fill();
    }
    this.showControls();
    this.redraw();
  }
  field(name) {
    return this.find(name);
  }
  /**
   * Show the calibration in use, or else the middle of the left picture, both
   * in the pixels of the loaded picture, whatever its preprocessing scale.
   */
  fill() {
    const link = this.link;
    const calibration = link?.calibration ?? null;
    const size = link?.size ?? null;
    const key = JSON.stringify([calibration, size]);
    if (key === this.filled) {
      return;
    }
    this.filled = key;
    const set = (name, value) => {
      this.field(name).value = value === void 0 ? "" : String(value);
    };
    if (calibration !== null) {
      set("focal", calibration.focal[0]);
      set("cx", calibration.center[0]);
      set("cy", calibration.center[1]);
      set("cx-right", calibration.center_right[0]);
      set("baseline", calibration.baseline);
      this.sight = { ...FIRST_SIGHT2 };
    } else if (size !== null && this.field("focal").value === "") {
      set("cx", (size[0] - 1) / 2);
      set("cy", (size[1] - 1) / 2);
    }
  }
  calibrate() {
    const value = (name) => this.field(name).value === "" ? null : Number(this.field(name).value);
    const [focal, cx, cy, baseline, right] = [
      "focal",
      "cx",
      "cy",
      "baseline",
      "cx-right"
    ].map(value);
    if (focal === null || cx === null || cy === null || baseline === null) {
      this.find("error").textContent = "the calibration needs a focal length, a center and a baseline";
      return;
    }
    const size = this.link?.size;
    void this.link?.calibrate({
      rectified: {
        focal,
        cx,
        cy,
        baseline,
        ...right === null ? {} : { cx_right: right },
        ...size ? { width: size[0], height: size[1] } : {}
      }
    });
  }
  showControls() {
    const link = this.link;
    const busy = link?.busy() ?? true;
    const off = busy || !link?.live;
    this.find("reconstruct").disabled = off || link?.matcher === null || link?.calibration === null;
    for (const name of ["calibrate", "forget"]) {
      this.find(name).disabled = off;
    }
    for (const name of ["obj", "csv3d"]) {
      this.find(name).disabled = busy || !link?.reconstructed;
    }
    this.find("count").textContent = this.describe();
  }
  describe() {
    const link = this.link;
    if (link === null) {
      return "";
    }
    if (link.calibration === null) {
      return "No calibration: give one to compute 3D lines.";
    }
    if (!link.reconstructed) {
      return link.matcher === null ? "No matches yet: match the lines first." : "Ready to reconstruct.";
    }
    const reasons = [...link.skipped.values()];
    const count = (reason) => reasons.filter((one) => one === reason).length;
    const without = reasons.length === 0 ? "" : `, ${reasons.length} without (${count("epipolar")} along the epipolar line, ${count("behind")} behind a camera)`;
    const row = link.left.selected < 0 ? -1 : link.matchRow(link.left.selected);
    const chosen = link.segmentMatches.indexOf(row);
    let selected = "";
    if (row >= 0 && chosen >= 0) {
      const z = (end) => written(link.segments[6 * chosen + end]);
      selected = ` · selected: depth ${z(2)} to ${z(5)}`;
    } else if (row >= 0) {
      const why = link.skipped.get(row);
      selected = why === void 0 ? "" : ` · selected has no 3D line: ${why}`;
    }
    return `${link.segments.length / 6} 3D lines${without}${selected}`;
  }
  click(x, y) {
    const link = this.link;
    if (link === null) {
      return;
    }
    let best = -1;
    let nearest = REACH;
    this.shown.forEach(([from, to], at) => {
      const alongX = to[0] - from[0];
      const alongY = to[1] - from[1];
      const size = alongX * alongX + alongY * alongY;
      const share = size > 0 ? Math.min(1, Math.max(0, ((x - from[0]) * alongX + (y - from[1]) * alongY) / size)) : 0;
      const away = Math.hypot(from[0] + share * alongX - x, from[1] + share * alongY - y);
      if (away <= nearest) {
        best = at;
        nearest = away;
      }
    });
    if (best < 0) {
      link.choose("left", -1);
      return;
    }
    const row = link.segmentMatches[best];
    link.choose("left", link.pairs[2 * row]);
  }
  draw() {
    const { context, width, height } = prepare(this.canvas);
    const link = this.link;
    this.shown = [];
    this.canvas.dataset.lines = String(link ? link.segments.length / 6 : 0);
    if (link === null || link.segments.length === 0 || width === 0 || height === 0) {
      return;
    }
    const segments = link.segments;
    const count = segments.length / 6;
    const middles = [0, 1, 2].map(
      (axis) => Array.from(
        { length: count },
        (_, at) => (segments[6 * at + axis] + segments[6 * at + 3 + axis]) / 2
      )
    );
    const sorted = (values) => [...values].sort((one, other) => one - other);
    const quantile = (values, share) => values[Math.min(values.length - 1, Math.floor(share * values.length))];
    const center = middles.map((values) => quantile(sorted(values), 0.5));
    const away = sorted(
      middles[0].map(
        (_, at) => Math.hypot(...middles.map((values, axis) => values[at] - center[axis]))
      )
    );
    const radius = quantile(away, 0.9) || away[away.length - 1] || 1;
    const depths = sorted(middles[2]);
    const [near, far] = [quantile(depths, 0.02), quantile(depths, 0.98)];
    const turn = this.sight.azimuth * Math.PI / 180;
    const tilt = this.sight.elevation * Math.PI / 180;
    const [cos, sin] = [Math.cos(turn), Math.sin(turn)];
    const [flat, steep] = [Math.cos(tilt), Math.sin(tilt)];
    const scale = Math.min(width, height) / 1.6 / radius * this.sight.zoom;
    const project = (x, y, z) => {
      const [dx, dy, dz] = [x - center[0], y - center[1], z - center[2]];
      const across = dx * cos + dz * sin;
      const deep = -dx * sin + dz * cos;
      const down = dy * flat + deep * steep;
      const forward = -dy * steep + deep * flat;
      return [
        width / 2 + this.sight.x + scale * across,
        height / 2 + this.sight.y + scale * down,
        forward
      ];
    };
    const byDistance = this.find("color").value === "distance";
    let worst = 0;
    for (const distance of link.distances) {
      worst = Math.max(worst, Number.isNaN(distance) ? 0 : distance);
    }
    const color = (at) => {
      const row = link.segmentMatches[at];
      if (byDistance) {
        const distance = link.distances[row];
        return Number.isNaN(distance) ? "#ddd" : colorOf(distance / (worst || 1));
      }
      const share = (middles[2][at] - near) / (far - near || 1);
      return colorOf(1 - Math.min(1, Math.max(0, share)));
    };
    this.drawCameras(context, link, project);
    const ends = [];
    for (let at = 0; at < count; at++) {
      const point = (end) => project(segments[end], segments[end + 1], segments[end + 2]);
      ends.push([point(6 * at), point(6 * at + 3)]);
    }
    this.shown = ends;
    const chosen = link.left.selected < 0 ? -1 : link.matchRow(link.left.selected);
    const order = ends.map((_, at) => at).sort(
      (one, other) => (
        // the far ones first, the chosen one last
        Number(link.segmentMatches[one] === chosen) - Number(link.segmentMatches[other] === chosen) || ends[other][0][2] + ends[other][1][2] - ends[one][0][2] - ends[one][1][2]
      )
    );
    context.lineCap = "round";
    const stroke = (at, ink, thick) => {
      context.strokeStyle = ink;
      context.lineWidth = thick;
      context.beginPath();
      context.moveTo(ends[at][0][0], ends[at][0][1]);
      context.lineTo(ends[at][1][0], ends[at][1][1]);
      context.stroke();
    };
    let selected = -1;
    for (const at of order) {
      if (link.segmentMatches[at] === chosen) {
        stroke(at, "#fff", 6);
        selected = at;
      }
      stroke(at, color(at), 2);
    }
    this.canvas.dataset.selected = String(selected);
    context.fillStyle = "#ddd";
    context.font = "11px system-ui, sans-serif";
    const scaleText = byDistance ? `distance 0 (blue) to ${worst.toPrecision(2)} (red)` : `depth ${written(near)} (red) to ${written(far)} (blue)`;
    context.fillText(scaleText, 8, height - 8);
  }
  /** Mark where the two cameras stand and the way they look. */
  drawCameras(context, link, project) {
    link.calibration?.origins.forEach(([x, y, z], index) => {
      const at = project(x, y, z);
      context.fillStyle = "#ddd";
      context.strokeStyle = "#ddd";
      context.lineWidth = 1;
      context.beginPath();
      context.arc(at[0], at[1], 4, 0, 2 * Math.PI);
      context.fill();
      context.font = "11px system-ui, sans-serif";
      context.fillText(index === 0 ? "L" : "R", at[0] + 6, at[1] - 6);
    });
  }
};

// python/lsfm_analyzer/web/elements.ts
function emit(from, name, detail) {
  from.dispatchEvent(new CustomEvent(name, { detail, bubbles: true, composed: true }));
}
function told(element, side) {
  const named = side === void 0 ? {} : { side };
  return {
    detected: (count) => emit(element, "lsfm-detect", { count, ...named }),
    selected: (index, line) => emit(element, "lsfm-select", index < 0 ? { index, ...named } : { index, line, ...named })
  };
}
function sideOf(element) {
  const named = element.getAttribute("side");
  return SIDES2.find((side) => side === named);
}
function upgrade(element, name) {
  if (Object.prototype.hasOwnProperty.call(element, name)) {
    const early = element[name];
    delete element[name];
    element[name] = early;
  }
}
function registerElements() {
  if (typeof customElements === "undefined" || customElements.get("lsfm-session")) {
    return;
  }
  class SessionElement extends HTMLElement {
    static observedAttributes = ["url"];
    #url = null;
    link = null;
    transport = null;
    both = null;
    watchers = /* @__PURE__ */ new Map();
    pairWatchers = /* @__PURE__ */ new Set();
    constructor() {
      super();
      this.attachShadow({ mode: "open" }).innerHTML = "<style>:host { display: contents; }</style><slot></slot>";
    }
    get url() {
      return this.getAttribute("url");
    }
    set url(value) {
      if (value === null) {
        this.removeAttribute("url");
      } else {
        this.setAttribute("url", value);
      }
    }
    /** The selected line, -1 for none. */
    get selected() {
      return this.link?.selected ?? -1;
    }
    /** The lines, six numbers each: x1, y1, x2, y2 and the normal. */
    get lines() {
      return this.link?.lines.slice() ?? new Float64Array();
    }
    /**
     * The link of the session's pair of pictures, null without a url. It is
     * made at the first call.
     */
    get pair() {
      if (this.both === null && this.transport !== null) {
        this.both = new PairLink(this.transport);
        for (const side of SIDES2) {
          this.both.side(side).listener = told(this, side);
        }
      }
      return this.both;
    }
    /** Load an image file or its bytes, of a `side` of the pair, and detect. */
    async load(data, side) {
      const bytes = data instanceof Blob ? await data.arrayBuffer() : data;
      if (side === void 0) {
        await this.bound().load(bytes);
      } else {
        this.bound();
        await this.pair.load(side, bytes);
      }
    }
    detect() {
      return this.bound().detect();
    }
    /**
     * Send a request to the session and read what it has changed. A change that
     * drops the lines is followed by `detect()`.
     */
    async request(header, buffers) {
      const link = this.bound();
      try {
        return await link.ask(header, buffers);
      } finally {
        if (header.side === void 0 && this.both === null) {
          link.sync(false);
        } else {
          this.pair.sync();
        }
      }
    }
    /** Select a line, or none with -1. */
    select(line) {
      this.link?.select(line, false);
    }
    /**
     * Call `watcher` with the link, of a `side` of the pair, now and whenever
     * it is another one.
     */
    watch(watcher, side) {
      this.watchers.set(watcher, side);
      watcher(this.linkOf(side));
      return () => this.watchers.delete(watcher);
    }
    /** The same for the link of the pair. */
    watchPair(watcher) {
      this.pairWatchers.add(watcher);
      watcher(this.pair);
      return () => this.pairWatchers.delete(watcher);
    }
    linkOf(side) {
      return side === void 0 ? this.link : this.pair?.side(side) ?? null;
    }
    connectedCallback() {
      upgrade(this, "url");
      this.update();
    }
    disconnectedCallback() {
      this.update();
    }
    attributeChangedCallback() {
      this.update();
    }
    bound() {
      if (this.link === null) {
        throw new Error("the lsfm-session element has no url");
      }
      return this.link;
    }
    /** Connect to the server at the element's address, if it is in a page. */
    update() {
      const url = this.isConnected ? this.getAttribute("url") : null;
      if (url === this.#url) {
        return;
      }
      this.#url = url;
      this.transport?.close();
      this.transport = null;
      this.link = null;
      this.both = null;
      if (url !== null) {
        try {
          this.transport = webSocketTransport(url);
        } catch (error) {
          this.transport = {
            request: () => Promise.reject(error),
            close: () => {
            }
          };
        }
        this.link = new SessionLink(this.transport);
        this.link.listener = told(this);
      }
      for (const [watcher, side] of this.watchers) {
        watcher(this.linkOf(side));
      }
      for (const watcher of this.pairWatchers) {
        watcher(this.pair);
      }
    }
  }
  class ViewElement extends HTMLElement {
    view = null;
    #data = null;
    stop = () => {
    };
    get data() {
      return this.#data;
    }
    set data(value) {
      this.#data = value;
      if (this.view !== null) {
        this.connect();
      }
    }
    connectedCallback() {
      upgrade(this, "data");
      this.view ??= this.make();
      this.connect();
    }
    disconnectedCallback() {
      if (!this.isConnected) {
        this.stop();
        this.stop = () => {
        };
        this.view?.dispose();
        this.view = null;
      }
    }
    /** Bind the view to the data, or to the session around the element. */
    connect() {
      const part = this.view;
      this.stop();
      this.stop = () => {
      };
      if (this.#data !== null) {
        this.give(part, this.#data);
        return;
      }
      this.give(part, null);
      const session = this.closest("lsfm-session");
      if (session !== null) {
        this.stop = session.watch((link) => this.bound(part, link), sideOf(this));
      }
    }
    bound(part, link) {
      part.bind(link);
    }
  }
  class PairElement extends HTMLElement {
    view = null;
    stop = () => {
    };
    connectedCallback() {
      this.view ??= this.make();
      this.stop();
      const part = this.view;
      const session = this.closest("lsfm-session");
      this.stop = session?.watchPair((link) => part.bind(link)) ?? (() => {
      });
    }
    disconnectedCallback() {
      if (!this.isConnected) {
        this.stop();
        this.stop = () => {
        };
        this.view?.dispose();
        this.view = null;
      }
    }
  }
  class MatchesElement extends PairElement {
    make() {
      return new MatchesPart(this);
    }
  }
  class Lines3DElement extends PairElement {
    make() {
      return new Lines3DPart(this);
    }
  }
  class LinesElement extends ViewElement {
    static observedAttributes = ["layer", "arrows"];
    make() {
      return new LinesPart(this);
    }
    give(part, data) {
      if (data !== null) {
        const local = new SessionLink(null);
        local.listener = told(this);
        local.give(data.image, Float64Array.from(data.lines));
        part.bind(local);
      } else if (part.local) {
        part.bind(null);
      }
      part.drawArrows(this.hasAttribute("arrows"));
    }
    bound(part, link) {
      part.bind(link);
      this.apply();
    }
    attributeChangedCallback() {
      this.apply();
    }
    apply() {
      this.view?.drawArrows(this.hasAttribute("arrows"));
      this.view?.show(this.getAttribute("layer") ?? "image");
    }
  }
  class SurfaceElement extends ViewElement {
    make() {
      return new SurfacePart(this);
    }
    give(part, data) {
      part.give(data);
      if (data !== null) {
        part.bind(null);
      }
    }
  }
  class ProfileElement extends ViewElement {
    static observedAttributes = ["full"];
    make() {
      return new ProfilePart(this);
    }
    give(part, data) {
      if (data !== null) {
        part.bind(null);
      }
      part.drawFull(this.hasAttribute("full"));
      part.give(data);
    }
    attributeChangedCallback() {
      this.view?.drawFull(this.hasAttribute("full"));
    }
  }
  class TableElement extends ViewElement {
    make() {
      return new TablePart(this);
    }
    give(part, data) {
      if (data !== null) {
        const local = new SessionLink(null);
        local.listener = told(this);
        local.give(null, Float64Array.from(data.lines));
        part.bind(local);
      } else if (part.local) {
        part.bind(null);
      }
    }
  }
  class PanelElement extends ViewElement {
    give() {
    }
  }
  class DetectorElement extends PanelElement {
    make() {
      return new DetectorPart(this);
    }
  }
  class ToolsElement extends PanelElement {
    static observedAttributes = ["tools"];
    make() {
      return new ToolsPart(this);
    }
    bound(part, link) {
      this.apply();
      part.bind(link);
    }
    attributeChangedCallback() {
      this.apply();
    }
    apply() {
      const named = this.getAttribute("tools");
      this.view?.choose(named === null ? null : toolNames(named));
    }
  }
  class EvaluationElement extends PanelElement {
    make() {
      return new EvaluationPart(this);
    }
  }
  customElements.define("lsfm-session", SessionElement);
  customElements.define("lsfm-lines", LinesElement);
  customElements.define("lsfm-surface", SurfaceElement);
  customElements.define("lsfm-profile", ProfileElement);
  customElements.define("lsfm-table", TableElement);
  customElements.define("lsfm-detector", DetectorElement);
  customElements.define("lsfm-tools", ToolsElement);
  customElements.define("lsfm-evaluation", EvaluationElement);
  customElements.define("lsfm-matches", MatchesElement);
  customElements.define("lsfm-lines3d", Lines3DElement);
}
function toolNames(text) {
  return text.split(",").map((name) => name.trim()).filter((name) => name !== "");
}
function asOverlay(held) {
  if (held.truth === void 0) {
    return null;
  }
  const bytes = (value) => value === null ? null : new Uint8Array(bytesOf(value));
  return {
    truth: new Float32Array(bytesOf(held.truth)),
    missed: bytes(held.missed),
    unmatched: bytes(held.unmatched),
    chosen: held.chosen,
    alone: held.alone === true
  };
}
function shareOverlay(model, link) {
  const overlay = link.overlay;
  model.set(
    "overlay",
    overlay === null ? {} : { ...overlay, coloredBy: link.coloredBy }
  );
  model.save_changes();
}
function shareMarks(model, link) {
  const items = link.marks.map(({ color, points, segments, labels }) => ({
    color,
    points,
    segments,
    labels
  }));
  model.set("marks", items.length === 0 ? {} : { items });
  model.save_changes();
}
function asMarks(held) {
  const items = held.items ?? [];
  return items.map((one) => ({
    type: "marks",
    title: "",
    color: String(one.color),
    points: floats(one.points),
    segments: floats(one.segments),
    labels: one.labels
  }));
}
function floats(buffer) {
  return new Float64Array(bytesOf(buffer));
}
function asProfile(data) {
  const along = data.along;
  return {
    offsets: floats(data.offsets),
    mean: floats(data.mean),
    deviation: floats(data.deviation),
    along: along && { ...along, values: floats(along.values) }
  };
}
function linkFull(model, part) {
  const full = () => part.drawFull(model.get("full") === true);
  model.on("change:full", full);
  full();
  return () => model.off("change:full", full);
}
function renderPair(model, box, name) {
  const part = name === "matches" ? new MatchesPart(box) : new Lines3DPart(box);
  const transport = widgetTransport(model);
  const link = new PairLink(transport);
  const traits = { left: "selected", right: "selected_right" };
  const remove = [() => box.remove(), () => part.dispose()];
  for (const side of SIDES2) {
    const trait = traits[side];
    link.side(side).listener = {
      selected: (line) => {
        model.set(trait, line);
        model.save_changes();
      }
    };
    const follow2 = () => link.side(side).select(Number(model.get(trait)), false);
    model.on(`change:${trait}`, follow2);
    remove.push(() => model.off(`change:${trait}`, follow2));
    link.side(side).subscribe((what) => {
      if (what === "lines") {
        follow2();
      }
    });
  }
  const reload = (content) => {
    if (content.refresh === true) {
      link.sync();
    } else if ("changed" in content && !transport.sent(content.changed)) {
      if (content.pair === true) {
        link.readSoon();
      } else {
        link.side(content.side).sync(content.edited === true);
      }
    }
  };
  model.on("msg:custom", reload);
  remove.push(
    () => model.off("msg:custom", reload),
    () => transport.close()
  );
  part.bind(link);
  return () => remove.reverse().forEach((step) => step());
}
function renderPart({ model, el }) {
  const box = document.createElement("div");
  box.style.height = `${Number(model.get("height"))}px`;
  el.append(box);
  const name = model.get("_part");
  if (name === "matches" || name === "lines3d") {
    return renderPair(model, box, name);
  }
  const kinds = {
    lines: LinesPart,
    surface: SurfacePart,
    profile: ProfilePart,
    table: TablePart,
    detector: DetectorPart,
    tools: ToolsPart,
    evaluation: EvaluationPart
  };
  const part = new kinds[model.get("_part")](box);
  const given = () => model.get("data") ?? {};
  const remove = [() => box.remove(), () => part.dispose()];
  if (Object.keys(given()).length > 0) {
    const give = () => {
      const data = given();
      if (part instanceof SurfacePart) {
        part.give({ ...data, values: floats(data.values) });
        return;
      }
      if (part instanceof ProfilePart) {
        part.give(asProfile(data));
        return;
      }
      const link = new SessionLink(null);
      link.listener = { selected: (line) => select(line) };
      const image = data.image;
      const gray = image === void 0 ? null : {
        pixels: new Uint8Array(bytesOf(image.pixels)),
        width: image.width,
        height: image.height
      };
      link.give(gray, floats(data.lines));
      link.select(Number(model.get("selected")), false);
      part.bind(link);
      current = link;
    };
    let current = null;
    const select = (line) => {
      model.set("selected", line);
      model.save_changes();
    };
    const follow2 = () => current?.select(Number(model.get("selected")), false);
    give();
    if (part instanceof ProfilePart) {
      remove.push(linkFull(model, part));
    }
    model.on("change:data", give);
    model.on("change:selected", follow2);
    remove.push(
      () => model.off("change:data", give),
      () => model.off("change:selected", follow2)
    );
  } else {
    const transport = widgetTransport(model);
    const link = new SessionLink(transport);
    link.listener = {
      selected: (line) => {
        model.set("selected", line);
        model.save_changes();
      }
    };
    link.subscribe((what) => {
      if (what === "lines") {
        link.select(Number(model.get("selected")), false);
      } else if (what === "mark" && part instanceof ProfilePart) {
        model.set("mark", link.mark ?? []);
        model.save_changes();
      } else if (what === "overlay" && part instanceof EvaluationPart) {
        shareOverlay(model, link);
      } else if (what === "marks" && part instanceof ToolsPart) {
        shareMarks(model, link);
      }
    });
    link.show(String(model.get("layer")));
    const follow2 = () => link.select(Number(model.get("selected")), false);
    const layer = () => link.show(String(model.get("layer")));
    const reload = (content) => {
      if (content.refresh === true) {
        link.sync(false, true);
      } else if ("changed" in content && !transport.sent(content.changed)) {
        link.sync(content.edited === true);
      }
    };
    model.on("change:selected", follow2);
    model.on("change:layer", layer);
    model.on("msg:custom", reload);
    if (part instanceof ToolsPart) {
      const chosen = () => {
        const names = model.get("tools") ?? [];
        part.choose(names.length === 0 ? null : names);
      };
      model.on("change:tools", chosen);
      chosen();
      remove.push(() => model.off("change:tools", chosen));
    }
    part.bind(link);
    if (part instanceof ProfilePart) {
      remove.push(linkFull(model, part));
    }
    if (part instanceof LinesPart) {
      const overlay = () => {
        const held = model.get("overlay") ?? {};
        link.setOverlay(asOverlay(held));
        link.setColoredBy(held.coloredBy ?? null);
      };
      model.on("change:overlay", overlay);
      overlay();
      remove.push(() => model.off("change:overlay", overlay));
      const marks = () => {
        const held = model.get("marks") ?? {};
        link.setMarks(model, asMarks(held));
      };
      model.on("change:marks", marks);
      marks();
      remove.push(() => model.off("change:marks", marks));
      const mark = () => {
        const ends = model.get("mark") ?? [];
        link.setMark(ends.length === 4 ? ends : null);
      };
      model.on("change:mark", mark);
      mark();
      remove.push(() => model.off("change:mark", mark));
      const arrows = () => part.drawArrows(model.get("arrows") === true);
      model.on("change:arrows", arrows);
      arrows();
      remove.push(() => model.off("change:arrows", arrows));
    }
    remove.push(
      () => model.off("change:selected", follow2),
      () => model.off("change:layer", layer),
      () => model.off("msg:custom", reload),
      () => transport.close()
    );
  }
  return () => remove.reverse().forEach((step) => step());
}

// python/lsfm_analyzer/web/viewer.ts
var FLIPS = { "flip-normals": "Flip normals", "flip-direction": "Flip direction" };
var REPLACING = ["run_tool", "undo", "repeat_steps"];
var NORMAL_BOUNDS = [1, 99];
var SWITCHES = [
  "image",
  "colors",
  "smooth",
  "lines",
  "normals",
  "marks",
  "grid",
  "behind"
];
var MOVES = {
  shift: { label: "shift (px)", reach: 2 },
  rotate: { label: "rotate (°)", reach: 5 },
  start: { label: "start (px)", reach: 10 },
  end: { label: "end (px)", reach: 10 }
};
var MOVE_NAMES = Object.keys(MOVES);
var ARROW_SOURCES = [
  ["gradient", "gradient"],
  ["phase", "phase"],
  ["phase_direction", "phase + direction"]
];
var SPLIT = 8;
var CANVAS_WIDTH = 176;
var CANVAS_HEIGHT = 200;
var CONTROLS_WIDTH = 224;
var RESULTS_HEIGHT = 200;
function splitter(app, handle, axis, minimum, canvasMinimum) {
  const horizontal = axis === "width";
  const pane = app.querySelector(
    horizontal ? "#workspace-controls" : "#workspace-results"
  );
  const property = horizontal ? "--controls-size" : "--results-size";
  const size = () => horizontal ? pane.offsetWidth : pane.offsetHeight;
  const maximum = () => (horizontal ? app.clientWidth : app.clientHeight) - canvasMinimum - SPLIT;
  const update = () => {
    handle.setAttribute("aria-valuemin", String(minimum));
    handle.setAttribute("aria-valuemax", String(maximum()));
    handle.setAttribute("aria-valuenow", String(size()));
  };
  const set = (pixels) => {
    const next = Math.max(minimum, Math.min(maximum(), Math.round(pixels)));
    app.style.setProperty(property, `${next}px`);
    update();
  };
  const position = (event) => horizontal ? event.clientX : event.clientY;
  let drag = null;
  handle.addEventListener("pointerdown", (event) => {
    if (event.button !== 0 || drag !== null) {
      return;
    }
    event.preventDefault();
    handle.focus({ preventScroll: true });
    handle.setPointerCapture(event.pointerId);
    drag = { id: event.pointerId, position: position(event), size: size() };
  });
  handle.addEventListener("pointermove", (event) => {
    if (drag?.id === event.pointerId) {
      set(drag.size + drag.position - position(event));
    }
  });
  handle.addEventListener("lostpointercapture", (event) => {
    if (drag?.id === event.pointerId) {
      drag = null;
    }
  });
  handle.addEventListener("keydown", (event) => {
    const increase = horizontal ? "ArrowLeft" : "ArrowUp";
    const decrease = horizontal ? "ArrowRight" : "ArrowDown";
    const keys = {
      [increase]: size() + 16,
      [decrease]: size() - 16,
      Home: minimum,
      End: maximum()
    };
    if (Object.hasOwn(keys, event.key)) {
      event.preventDefault();
      set(keys[event.key]);
    }
  });
  update();
  return update;
}
var PAGE = `
<style>
${THEME_STYLE}  :host { display: block; height: 100%; }
  .app {
    display: grid;
    grid-template-columns: minmax(0, 1fr) ${SPLIT}px
      clamp(${CONTROLS_WIDTH}px, var(--controls-size, min(30%, 340px)), calc(100% - ${CANVAS_WIDTH + SPLIT}px));
    grid-template-rows: minmax(0, 1fr) ${SPLIT}px
      clamp(${RESULTS_HEIGHT}px, var(--results-size, 270px), calc(100% - ${CANVAS_HEIGHT + SPLIT}px));
    height: 100%;
    min-width: ${CANVAS_WIDTH + SPLIT + CONTROLS_WIDTH}px;
    min-height: 480px;
    font: var(--_font);
    color: var(--_text);
    background: var(--_bg);
  }
  .stage { grid-area: 1 / 1; position: relative; background: ${STAGE}; }
  .stage canvas {
    position: absolute;
    inset: 0;
    width: 100%;
    height: 100%;
    touch-action: none;
    cursor: crosshair;
  }
  .splitter {
    display: grid;
    place-items: center;
    background: var(--_sunken);
    touch-action: none;
    user-select: none;
  }
  .splitter[aria-orientation="vertical"] { grid-area: 1 / 2 / span 3; cursor: ew-resize; }
  .splitter[aria-orientation="horizontal"] { grid-area: 2 / 1; cursor: ns-resize; }
  .splitter::after { content: ""; width: 36px; height: 2px; background: var(--_muted); }
  .splitter[aria-orientation="vertical"]::after { width: 2px; height: 36px; }
  .splitter:is(:hover, :active, :focus-visible) { background: var(--_edge); }
  .splitter:focus-visible { outline: 2px solid var(--_accent); outline-offset: -2px; }
  .controls {
    grid-area: 1 / 3 / span 3;
    display: grid;
    grid-template-rows: auto clamp(156px, 30%, 204px) minmax(0, 1fr);
    min-width: 0;
    background: var(--_panel);
  }
  .controls > .tabs { margin: 6px 8px; flex-wrap: wrap; }
  .controls > .tabs button { flex: 1 0 59px; min-width: 0; font-size: 12px; }
  .controls-shared, .panel, .shown-view, .table {
    overflow: auto;
    scrollbar-gutter: stable;
    overscroll-behavior: contain;
    min-width: 0;
    overflow-wrap: anywhere;
  }
  :is(.controls-shared, .panel, .shown-view, .table):focus-visible {
    outline: 2px solid var(--_accent);
    outline-offset: -2px;
  }
  .controls-shared, .panel { padding: 6px 12px; }
  .controls-shared { border-bottom: 1px solid var(--_line); }
  .results { grid-area: 3 / 1; container-type: inline-size; min-width: 0; }
  .result-content {
    display: grid;
    grid-template-columns: minmax(380px, 5fr) minmax(0, 6fr);
    grid-template-rows: minmax(0, 1fr);
    height: 100%;
  }
  @container (width < 620px) {
    .result-content {
      grid-template-columns: minmax(0, 1fr);
      grid-template-rows: min(30%, 100px) minmax(0, 1fr);
    }
  }
  .table { min-height: 0; }
${TABLE_STYLE}
  .table :is(.head, .space) { box-sizing: border-box; min-width: 380px; }
  .table .head { position: sticky; top: 0; z-index: 1; scrollbar-gutter: auto; }
  figure { display: flex; flex-direction: column; margin: 0; min-height: 0; min-width: 0; }
  figcaption {
    padding: 0 8px;
    line-height: 20px;
    color: var(--_muted);
    border-bottom: 1px solid var(--_line);
  }
${VALUES_STYLE}${PROFILE_STYLE}
  .figure-head {
    display: grid;
    grid-template-columns: minmax(0, 1fr) 48px;
    align-items: center;
    gap: 4px;
    padding: 4px 8px 2px;
  }
  .figure-head .tabs button { min-width: 0; padding: 1px 2px; }
  .figure-head label { display: flex; align-items: center; gap: 4px; }
  .figure-head input { margin: 0; }
  .shown-view { display: flex; flex: 1; flex-direction: column; min-height: 0; }
  .shown-view > :not(canvas) { flex-shrink: 0; }
  .shown-view .position { display: flex; flex-wrap: wrap; gap: 4px 8px; }
  .shown-view .position input { min-width: 8ch; }
${SURFACE_STYLE}${EVALUATION_STYLE}
  .controls .list > * { min-width: calc(44px * var(--columns)); }
  /* without a set minimum, a canvas is no lower than its drawn shape */
  .shown-view canvas { width: 100%; flex: 1 0 100px; min-height: 100px; }
  .shown-view canvas { cursor: default; }
  .shown-view canvas.surface { cursor: grab; touch-action: none; }
  .pointer { min-height: 1.4em; font-variant-numeric: tabular-nums; }
  .controls-shared > * { margin: 0 0 8px; }
  .notices { display: flex; flex-direction: column; height: 3.4em; }
  .notices .error { overflow: auto; scrollbar-gutter: stable; }
  .notices .error:empty { display: none; }
  fieldset.plain { border: 0; padding: 0; margin: 0; min-width: 0; }
  .controls label {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    margin: 3px 0;
    overflow-wrap: anywhere;
  }
  .controls :is(input[type="number"], input[type="text"], select) {
    box-sizing: border-box;
    min-width: 0;
    max-width: 100%;
  }
  .controls input[type="number"], .controls input[type="text"] { width: 90px; }
  .controls select { width: min(160px, 60%); flex-shrink: 0; }
  .controls label > input[type="checkbox"] { flex: none; }
  input[type="file"] { display: block; max-width: 100%; }
  .error { color: var(--_danger); overflow-wrap: anywhere; }
  [hidden] { display: none !important; }
  .panel > * { margin: 0 0 8px; }
  .hint { color: var(--_muted); }
  .slider {
    display: grid;
    grid-template-columns: 13ch minmax(0, 1fr) 5ch;
    align-items: center;
    gap: 6px;
    margin: 3px 0;
  }
  .slider input { width: 100%; min-width: 0; margin: 0; }
  .slider output { text-align: right; font-variant-numeric: tabular-nums; }
  .buttons.narrow { gap: 4px; }
  .buttons.narrow button { padding-inline: 4px; }
  .properties { display: grid; grid-template-columns: auto minmax(0, 1fr); }
  .properties { gap: 0 8px; margin: 4px 0; font-variant-numeric: tabular-nums; }
  .properties dt { color: var(--_muted); }
  .properties dd { margin: 0; }
  .move {
    display: grid;
    grid-template-columns: 8ch minmax(0, 1fr) 62px;
    align-items: center;
    gap: 6px;
    margin: 3px 0;
  }
  .move input[type="range"] { width: 100%; min-width: 0; margin: 0; }
  .controls .move input[type="number"] { width: 100%; box-sizing: border-box; }
  .buttons { display: flex; flex-wrap: wrap; gap: 6px; margin: 6px 0 2px; }
  .steps { max-height: 8.5em; overflow: auto; margin: 2px 0; padding-left: 3ch; }
  textarea {
    box-sizing: border-box;
    width: 100%;
    font: 11px ui-monospace, monospace;
    white-space: pre;
    resize: vertical;
  }
  .description { margin: 2px 0 6px; white-space: pre-line; color: var(--_muted); }
  .tools fieldset { margin: 0 0 8px; min-width: 0; }
  .controls .tools input[type="checkbox"],
  .controls .line-tools input[type="checkbox"] { margin: 0; }
  .controls label.check { justify-content: flex-start; gap: 6px; }
  .controls label.check input { margin: 0; }
  .swatch { width: 14px; height: 3px; background: #00ccff; }
${GUIDE_STYLE}
  .switches { display: flex; flex-wrap: wrap; gap: 0 12px; }
  .view, .arrow-switch { display: flex; align-items: center; gap: 0 8px; }
  .view { flex-wrap: wrap; }
  .view > label:first-child { flex: 1 0 128px; }
  .controls .view select { flex: 1; min-width: 0; }
  .pointer { color: var(--_muted); }
  .panel > [data-testid="detect"] { width: 100%; padding: 6px; }
  [data-testid="status"] {
    display: flex;
    align-items: center;
    gap: 8px;
    font-variant-numeric: tabular-nums;
  }
  [data-testid="status"]::before {
    content: "";
    flex: none;
    width: 8px;
    height: 8px;
    background: #1a9d55;
    border-radius: 50%;
  }
  [data-testid="status"][data-generation="0"]::before { background: var(--_edge); }
  [data-testid="status"][data-busy="true"]::before {
    background: #e8930c;
    animation: busy 0.8s ease-in-out infinite alternate;
  }
  @keyframes busy { to { opacity: 0.25; } }
  @media (prefers-reduced-motion: reduce) {
    [data-testid="status"]::before { animation: none !important; }
  }
</style>
<div class="app">
  <div class="stage"><canvas data-testid="canvas"></canvas></div>
  <div class="splitter" role="separator" aria-orientation="horizontal" tabindex="0"
    aria-label="Results height" aria-controls="workspace-results" data-testid="split-results"></div>
  <div class="results" id="workspace-results">
    <div class="result-content">
      <div class="table" data-testid="table" tabindex="0" role="region" aria-label="Line table">
${TABLE_HEAD_HTML}      </div>
      <figure>
        <div class="figure-head">
          <div class="tabs" role="tablist" aria-label="Of the selected line">
            <button type="button" role="tab" id="show-profile" aria-controls="view-profile"
              aria-selected="true" data-testid="show-profile">Profile</button>
            <button type="button" role="tab" id="show-surface" aria-controls="view-surface"
              aria-selected="false" tabindex="-1" data-testid="show-surface">Surface</button>
          </div>
          <label data-testid="full-switch">
            <input type="checkbox" data-testid="full"> full
          </label>
        </div>
        <div class="shown-view" role="tabpanel" tabindex="0" id="view-profile"
          aria-labelledby="show-profile">
${PROFILE_HTML}        </div>
        <div class="shown-view" role="tabpanel" tabindex="0" id="view-surface"
          aria-labelledby="show-surface" hidden>
${SURFACE_HTML}        </div>
      </figure>
    </div>
  </div>
  <div class="splitter" role="separator" aria-orientation="vertical" tabindex="0"
    aria-label="Controls width" aria-controls="workspace-controls" data-testid="split-controls"></div>
  <div class="controls" id="workspace-controls">
    <div class="tabs" role="tablist" aria-label="What to do">
      <button type="button" role="tab" id="tab-detect" aria-controls="panel-detect"
        aria-selected="true" data-testid="tab-detect">Detect</button>
      <button type="button" role="tab" id="tab-lines" aria-controls="panel-lines"
        aria-selected="false" tabindex="-1" data-testid="tab-lines">Lines</button>
      <button type="button" role="tab" id="tab-tools" aria-controls="panel-tools"
        aria-selected="false" tabindex="-1" data-testid="tab-tools">Tools</button>
      <button type="button" role="tab" id="tab-evaluate" aria-controls="panel-evaluate"
        aria-selected="false" tabindex="-1" data-testid="tab-evaluate">Evaluate</button>
    </div>
    <div class="controls-shared" role="region" aria-label="Shared controls" tabindex="0">
      <input type="file" accept="image/*" aria-label="Image" data-testid="file">
      <label data-testid="example-label" hidden>
        example <select data-testid="example"></select>
      </label>
      <div class="view">
        <label>shown <select data-testid="layer"></select></label>
        <div class="arrow-switch">
          <label class="check"><input type="checkbox" data-testid="arrows"> arrows</label>
          ${guideButton("arrows")}
        </div>
      </div>
      <div class="notices">
        <div data-testid="status" data-busy="false" data-generation="0">
          Choose an image or drop one here.
        </div>
        <div class="error" role="alert" tabindex="0" data-testid="error"></div>
      </div>
      <fieldset data-testid="arrow-values" hidden><legend>Arrows</legend></fieldset>
      <details data-testid="display">
        <summary data-testid="display-summary">Display</summary>
        <div class="switches">
          <label class="check"><input type="checkbox" data-testid="show-image"> image</label>
          <label class="check">
            <input type="checkbox" data-testid="show-colors"> in color
          </label>
          <label class="check">
            <input type="checkbox" data-testid="show-smooth"> smooth
          </label>
          <label class="check"><input type="checkbox" data-testid="show-lines"> lines</label>
          <label class="check">
            <input type="checkbox" data-testid="show-normals"> normals
          </label>
          <label class="check"><input type="checkbox" data-testid="show-marks"> marks</label>
          <label class="check"><input type="checkbox" data-testid="show-grid"> grid</label>
          <label class="check">
            <input type="checkbox" data-testid="show-behind"> grid behind
          </label>
        </div>
        <label>colors <select data-testid="color-map"></select></label>
        <label>line color <input type="color" data-testid="line-color"></label>
        <div data-testid="display-values"></div>
        <div class="buttons">
          <button type="button" data-testid="fit-image">Fit image</button>
          <button type="button" data-testid="zoom-line" disabled>Zoom to line</button>
        </div>
      </details>
${HELP_HTML}      <div class="pointer" data-testid="pointer"></div>
    </div>
    <div class="panel" role="tabpanel" tabindex="0" id="panel-detect" aria-labelledby="tab-detect"
      data-testid="panel-detect">
      <button type="button" class="primary" data-testid="detect">Detect</button>
      <fieldset data-testid="preprocessing"><legend>Preprocessing</legend></fieldset>
      <fieldset>
        <legend>Detector ${guideButton("detector")}</legend>
        <label>detector <select data-testid="detector"></select></label>
        <label>preset <select data-testid="preset"></select></label>
        <button type="button" data-testid="reset-parameters">Reset parameters</button>
        <details data-testid="tune">
          <summary data-testid="tune-summary">Profile</summary>
          <div class="guide-row">How the sliders work ${guideButton("profile-sliders")}</div>
          <fieldset class="plain" data-testid="tune-controls">
            <div data-testid="tune-sliders"></div>
            <div class="buttons narrow">
              <button type="button" data-testid="tune-auto" disabled>Auto from image</button>
              <button type="button" data-testid="tune-apply">Apply</button>
              <button type="button" data-testid="tune-reset">Reset</button>
            </div>
          </fieldset>
          <dl class="properties" data-testid="tune-properties"></dl>
        </details>
        <fieldset class="plain" data-testid="parameters"></fieldset>
      </fieldset>
    </div>
    <div class="panel" role="tabpanel" tabindex="0" id="panel-lines" aria-labelledby="tab-lines"
      data-testid="panel-lines" hidden>
      <label>table columns <select data-testid="columns"></select></label>
      <p class="hint" data-testid="lines-hint">
        Select a line in the image or the table to change it.
      </p>
      <fieldset data-testid="move">
        <legend><span data-testid="move-legend">Selected line</span>
          ${guideButton("lines")}</legend>
        <div class="buttons">
          <button type="button" class="primary" data-testid="keep">Keep</button>
          <button type="button" data-testid="reset">Reset</button>
        </div>
      </fieldset>
      <div class="buttons">
        <button type="button" data-testid="flip-normals">Flip normals</button>
        <button type="button" data-testid="flip-direction">Flip direction</button>
      </div>
      <div class="line-tools" data-testid="line-tools"></div>
      <fieldset>
        <legend>Steps</legend>
        <ol class="steps" data-testid="steps"></ol>
        <div class="buttons">
          <button type="button" data-testid="undo">Undo</button>
          <button type="button" data-testid="repeat" hidden></button>
        </div>
        <label class="check">
          <input type="checkbox" data-testid="show-before">
          Show before <span class="swatch"></span>
        </label>
        <p class="hint">
          A new detection discards the steps. The tool steps can then be repeated.
        </p>
      </fieldset>
      <div class="buttons">
        <button type="button" data-testid="csv">Save CSV</button>
        <button type="button" data-testid="script">Python script</button>
      </div>
      <div data-testid="script-view" hidden>
        <textarea readonly rows="10" aria-label="Python script"
          data-testid="script-text"></textarea>
        <button type="button" data-testid="copy">Copy</button>
      </div>
    </div>
    <div class="panel" role="tabpanel" tabindex="0" id="panel-tools" aria-labelledby="tab-tools"
      data-testid="panel-tools" hidden>
      <p class="hint" data-testid="no-tools">
        No tool is added. In a notebook, <code>widget.session.add_tool(...)</code>
        adds one; the web server offers the tools of each installed package that
        declares some.
      </p>
      <div class="tools" data-testid="tools"></div>
    </div>
    <div class="panel" role="tabpanel" tabindex="0" id="panel-evaluate"
      aria-labelledby="tab-evaluate" data-testid="panel-evaluate" hidden>
${EVALUATION_HTML}    </div>
  </div>
</div>
`;
var Viewer = class {
  constructor(root, transport, listener) {
    this.root = root;
    this.transport = transport;
    this.listener = listener;
    this.canvas = new Canvas(this.find("canvas"));
    this.status = this.find("status");
    this.button = this.find("detect");
    this.error = this.find("error");
    this.detector = this.find("detector");
    this.preset = this.find("preset");
    this.layer = this.find("layer");
    this.pointer = this.find("pointer");
    this.table = new Table(this.find("table"), this.find("table-head"));
    const app = root.querySelector(".app");
    const sizesChanged = [
      splitter(app, this.find("split-controls"), "width", CONTROLS_WIDTH, CANVAS_WIDTH),
      splitter(app, this.find("split-results"), "height", RESULTS_HEIGHT, CANVAS_HEIGHT)
    ];
    this.workspaceSize = new ResizeObserver(() => sizesChanged.forEach((update) => update()));
    this.workspaceSize.observe(app);
    const style = document.createElement("style");
    style.textContent = RESULTS_STYLE;
    root.append(style);
    const marks = new MarksLayer(root.querySelector(".stage"));
    this.results = new ToolResults(
      {
        ask: (header) => this.ask(header),
        busy: (change) => this.countFetching(change),
        settled: () => this.changeable(),
        selected: () => this.selected
      },
      marks
    );
    this.canvas.drawn = (...view) => marks.place(...view);
    this.layer.addEventListener("change", () => {
      this.shown = this.layer.value;
      void this.showPicture();
    });
    this.table.clicked = (line) => this.select(line, "table");
    this.canvas.clicked = (x, y, reach, grabbed) => this.pick(x, y, reach, grabbed);
    this.canvas.grabbable = () => this.display.lines && this.editable() ? this.shownEnds() : null;
    this.canvas.dragStarted = () => this.keep();
    this.canvas.dragged = (line, ends) => this.setLine(line, ends);
    this.arrows = this.followArrows();
    this.analysis = this.followAnalysis();
    this.surface = new SurfaceView((name) => this.find(name), {
      ask: (header) => this.ask(header),
      selected: () => this.selected,
      lines: () => this.lines,
      move: () => this.move !== null && this.move.line === this.selected ? this.move.values : null,
      version: () => this.version,
      generation: () => this.generation,
      open: () => this.surfaceOpen(),
      busy: () => this.busy(),
      moveRefused: () => this.moveRefused(),
      report: (error) => this.report(error, false),
      clearError: () => this.error.textContent = "",
      countFetching: (change) => this.countFetching(change)
    });
    this.profile = new ProfileView((name) => this.find(name), {
      ask: (header) => this.ask(header),
      selected: () => this.selected,
      lines: () => this.lines,
      ends: () => this.shownEnds(),
      layer: () => this.drawn,
      move: () => this.move !== null && this.move.line === this.selected ? this.move.values : null,
      version: () => this.version,
      generation: () => this.generation,
      covered: () => this.surfaceOpen(),
      busy: () => this.busy(),
      moveRefused: () => this.moveRefused(),
      report: (error) => this.report(error, true),
      countFetching: (change) => this.countFetching(change),
      mark: (ends) => this.canvas.setMark(ends)
    });
    this.evaluation = new Evaluation({
      find: (name) => this.find(name),
      ask: (header, buffers) => this.ask(header, buffers),
      report: (error) => this.report(error, false),
      clearError: () => this.error.textContent = "",
      busy: (change) => this.countFetching(change),
      canvas: this.canvas,
      lines: () => this.lines,
      // the lines shown are the session's, and no request is about to change them
      settled: () => this.changeable() && this.editing === 0,
      selected: () => this.selected,
      select: (line) => this.select(line, "list")
    });
    this.buildSliders();
    this.buildDisplay();
    this.buildArrows();
    this.comparing = new Compare({
      root,
      ask: (header) => this.ask(header),
      apply: (requests) => this.applySettings(requests),
      draw: (name, parts) => this.canvas.setExtra(name, parts),
      // the graph is of the lines as the session holds them
      settled: () => this.changeable() && this.editing === 0
    });
    this.buildTabs();
    this.buildMove();
    this.buildActions();
    this.canvas.hovered = (pixel) => {
      this.hover = pixel;
      void this.readPointer();
    };
    this.detector.addEventListener("change", () => void this.setDetector());
    this.preset.addEventListener("change", () => void this.applyPreset());
    this.button.addEventListener("click", () => {
      this.dropMove();
      this.error.textContent = "";
      this.wanted = true;
      void this.detectWhenDue();
    });
    const preprocessing = this.find("preprocessing");
    for (const [name, step] of Object.entries(PREPROCESSING)) {
      const input = control(preprocessing, name, name, "number", (value) => {
        void this.setPreprocessing(name, value);
      });
      input.step = String(step);
    }
    const scaling = document.createElement("select");
    scaling.dataset.testid = "interpolation";
    scaling.append(...SCALINGS.map((name) => new Option(name)));
    scaling.addEventListener("change", () => {
      void this.setPreprocessing("interpolation", scaling.value);
    });
    const scalingLabel = document.createElement("label");
    scalingLabel.append("scaling", scaling);
    preprocessing.append(scalingLabel);
    const example = this.find("example");
    example.addEventListener("change", () => {
      const name = example.value;
      example.value = "";
      if (name !== "") {
        void this.loadExample(name);
      }
    });
    this.find("reset-parameters").addEventListener("click", () => {
      void this.resetParameters();
    });
    const columns = this.find("columns");
    columns.append(
      ...Object.keys(COLUMNS).map((name) => new Option(name))
    );
    columns.addEventListener("change", () => {
      this.table.setColumns(columns.value, this.find("table-head"));
    });
    const file = this.find("file");
    file.addEventListener("change", () => {
      const chosen = file.files?.[0];
      if (chosen !== void 0) {
        void this.load(chosen);
      }
      file.value = "";
    });
    app.addEventListener("dragover", (event) => event.preventDefault());
    app.addEventListener("drop", (event) => {
      event.preventDefault();
      const dropped = event.dataTransfer?.files[0];
      if (dropped !== void 0) {
        void this.load(dropped);
      }
    });
    this.showEditing();
    void this.read("show");
  }
  root;
  transport;
  listener;
  canvas;
  status;
  button;
  error;
  hasImage = false;
  /** Whether the shown image is no longer the prepared one. */
  imageStale = false;
  /** Whether the lines shown may not be those of the latest settings. */
  wanted = false;
  detecting = false;
  /** Pictures that are being fetched to be shown. */
  fetching = 0;
  /** Changes of the detector that are not answered yet. */
  switching = 0;
  /** Whether the chosen detector has presets. */
  presetOffered = false;
  /** Whether the chosen detector has a profile. */
  profileOffered = false;
  sliders = { ...FIRST_SLIDERS };
  /** The values suggested for the image, while it is known what they are. */
  suggested = null;
  analysis;
  display = { ...DISPLAY };
  /** Whether the next detection that succeeds outdates the error shown. */
  errorPasses = false;
  /** Changes of the session that are not answered yet. */
  pending = 0;
  generation = 0;
  parameters = [];
  preprocessing = {
    scale: 1,
    noise: 0,
    blur: 0,
    interpolation: "linear"
  };
  /** The names the parameter controls were built for. */
  built = "";
  detector;
  preset;
  layer;
  table;
  workspaceSize;
  pointer;
  profile;
  lines = new Float64Array();
  selected = -1;
  /** Whether a person has selected a line among the lines that are shown. */
  picked = false;
  /** What a person wants to see: "image" or a layer's name. */
  shown = "image";
  /** What the canvas shows, "" while that is out of date. */
  drawn = "";
  /** Whether the session holds the lines of the last detection. */
  detected = false;
  prepared = null;
  /** Whether the image has colors, and whether they are on the canvas. */
  colored = false;
  colorsShown = -1;
  hover = null;
  reading = false;
  /** The move of the selected line that is not kept yet. */
  move = null;
  /**
   * Where the selected line is drawn, where not where it is: its end points and,
   * of a previewed move, its normal there.
   */
  preview = null;
  /** Whether a preview is being asked for. */
  previewing = false;
  /** Whether the error shown is that of a refused preview. */
  previewFailed = false;
  /** Changes of lines that are not answered yet. */
  editing = 0;
  /**
   * Runs and repetitions of tools and undos among them: what they answer can be
   * other lines, so until then nothing may name a line by the number it has on
   * the screen.
   */
  replacing = 0;
  /** The names of the session's steps, the oldest first. */
  steps = [];
  /** The names of the tool steps the session can run again. */
  repeatable = [];
  /** Counts the earlier lines asked for, so that a late answer is dropped. */
  earlier = 0;
  /** The controls of each tool that is shown, and what they were built from. */
  tools = /* @__PURE__ */ new Map();
  /** What the tools show besides lines. */
  results;
  /** Counts the prepared images, to tell what belongs to which. */
  version = 0;
  arrowValues = { ...ARROWS, source: "gradient" };
  /** Whether a change told of is being read. */
  syncing = false;
  /** Whether such a read is due, and if so whether it keeps the selection. */
  syncDue = null;
  /** The arrows that are drawn: their key and their values. */
  arrowsShown = null;
  arrows;
  evaluation;
  comparing;
  surface;
  /**
   * Read what a session offers and what it is set to, and the image it holds if
   * it holds one.
   *
   * @param how - "show" shows the session's lines and detects where it has
   *   none; "sync" shows them without ever detecting, and "edited" does so
   *   keeping the selection while their number stays.
   */
  async read(how) {
    this.evaluation.outdate();
    const requests = async () => {
      const [
        detector,
        preprocessing,
        parameters,
        layers,
        tools,
        picture,
        found,
        kept,
        examples
      ] = await Promise.all([
        this.ask({ op: "detector" }),
        this.ask({ op: "preprocessing" }),
        this.ask({ op: "parameters" }),
        this.ask({ op: "layers" }),
        this.ask({ op: "tools" }),
        // refused where no image is loaded, which is no error here
        this.transport.request({ op: "prepared_image" }),
        this.ask({ op: "lines" }),
        this.ask({ op: "tool_results" }),
        this.ask({ op: "examples" })
      ]);
      this.offerExamples(examples.header.examples);
      if (picture.header.status === "ok") {
        this.hasImage = true;
        this.colored = picture.header.colored === true;
        const prepared = grayOf(picture, 0);
        if (this.imageStale || !sameGray(this.prepared, prepared)) {
          this.imageChanged();
        }
        this.prepared = prepared;
        this.imageStale = false;
        this.drawn = "";
        this.colorsShown = -1;
        if (!this.colored) {
          this.canvas.setColors(null);
        }
      }
      this.offer(layers.header.layers);
      this.showTools(tools.header.tools);
      const names = detector.header.detectors;
      this.detector.replaceChildren(...names.map((name) => new Option(name)));
      this.detector.value = String(detector.header.detector);
      this.offerChosen(detector.header);
      this.preprocessing = preprocessing.header.preprocessing;
      this.parameters = parameters.header.parameters;
      if (!this.hasImage) {
        return;
      }
      if (how === "show" && found.header.lines === null) {
        this.wanted = true;
      } else {
        this.showFound(found, how === "edited");
        this.results.read(kept);
      }
    };
    await this.change(requests, false);
  }
  /** Show the lines the session holds, of an answer to `lines`. */
  showFound(found, edited) {
    this.detected = found.header.lines !== null;
    this.showHistory(found.header);
    if (this.shown === "image" || !this.detected) {
      this.canvas.setImage(this.prepared, "image");
      this.drawn = "image";
    }
    const lines = this.detected ? new Float64Array(found.buffers[0]) : new Float64Array();
    if (edited && this.detected) {
      if (this.move !== null && !sameRow(this.lines, lines, this.move.line)) {
        this.dropMove();
      }
      this.showEdited(lines);
    } else {
      this.showLines(lines);
    }
    this.showCount(this.detected ? "" : "No lines yet.");
    if (this.detected && !edited) {
      this.listener.detected?.(this.lines.length / 6);
    }
  }
  reload() {
    this.dropMove();
    void this.read("show");
  }
  sync(edited) {
    this.syncDue = edited && (this.syncDue ?? true);
    if (!this.syncing) {
      void this.follow();
    }
  }
  /** Read the session until no change has been told of during the last read. */
  async follow() {
    this.syncing = true;
    while (this.syncDue !== null) {
      const edited = this.syncDue;
      this.syncDue = null;
      try {
        await this.read(edited ? "edited" : "sync");
      } catch (error) {
        this.report(error, false);
      }
    }
    this.syncing = false;
  }
  /** Mark a line for the host, which is not told of it. */
  choose(line) {
    const known = Number.isInteger(line) && line >= 0 && line < this.lines.length / 6;
    if (line >= 0 && line !== this.selected) {
      this.picked = false;
    }
    if (!known && this.selected >= 0) {
      this.dropMove();
    }
    if ((known ? line : -1) !== this.selected) {
      this.mark(known ? line : -1, "host");
    }
  }
  dispose() {
    this.listener = {};
    this.workspaceSize.disconnect();
    this.comparing.dispose();
    this.canvas.dispose();
  }
  /** Change the settings as the tab `Compare` asks, then show them anew. */
  async applySettings(requests) {
    this.dropMove();
    this.preset.value = "";
    let failure;
    try {
      for (const request of requests) {
        await this.ask(request);
      }
    } catch (error) {
      failure = error;
    }
    await this.read("show");
    if (failure !== void 0) {
      this.report(failure, false);
    }
  }
  async setDetector() {
    this.dropMove();
    const name = this.detector.value;
    this.preset.value = "";
    this.switching += 1;
    this.holdControls();
    await this.change(async () => {
      try {
        const [chosen, parameters, layers] = await Promise.all([
          this.ask({ op: "set_detector", detector: name }),
          this.ask({ op: "parameters" }),
          this.ask({ op: "layers" })
        ]);
        this.offerChosen(chosen.header);
        this.offer(layers.header.layers);
        this.parameters = parameters.header.parameters;
      } finally {
        this.switching -= 1;
        if (this.switching === 0) {
          this.showValues();
        }
        this.holdControls();
      }
    });
  }
  /**
   * Offer what the chosen detector has, as an answer about the detector states.
   *
   * @param header - Holds `presets` and `profile`.
   */
  offerChosen(header) {
    const presets = header.presets;
    this.preset.replaceChildren(
      new Option("choose a preset", ""),
      ...presets.map((name) => new Option(name))
    );
    this.presetOffered = presets.length > 0;
    this.profileOffered = header.profile === true;
    this.holdControls();
  }
  /**
   * Disable what the detector lacks, and what sets its values while the
   * detector changes.
   */
  holdControls() {
    const held = this.switching > 0;
    this.preset.disabled = held || !this.presetOffered;
    this.find("parameters").disabled = held;
    this.find("reset-parameters").disabled = held;
    this.find("tune-controls").disabled = held || !this.profileOffered;
  }
  /** Add the sliders of the detector's profile and wire its buttons. */
  buildSliders() {
    buildSliderRows(this.find("tune-sliders"), (name, value) => {
      this.sliders[name] = value;
      this.showSliders();
    });
    this.showSliders();
    this.showAnalysis(null);
    this.find("tune-auto").addEventListener("click", () => {
      this.sliders = { ...this.suggested ?? this.sliders };
      this.showSliders();
    });
    this.find("tune-reset").addEventListener("click", () => {
      this.sliders = { ...FIRST_SLIDERS };
      this.showSliders();
    });
    this.find("tune-apply").addEventListener("click", () => void this.applyProfile());
    this.find("tune").addEventListener("toggle", () => this.showProperties());
  }
  showSliders() {
    showSliderValues((name) => this.find(name), this.sliders);
  }
  async applyProfile() {
    this.dropMove();
    this.preset.value = "";
    await this.change(async () => {
      const reply = await this.ask({ op: "apply_profile", ...this.sliders });
      this.parameters = reply.header.parameters;
    });
  }
  /**
   * State the image's properties where the profile is open. While a change or a
   * detection is unanswered, what follows it does so.
   */
  showProperties() {
    if (!this.busy() || !this.find("tune").open) {
      void this.analysis.update();
    }
  }
  followAnalysis() {
    return new Latest({
      want: () => {
        if (!this.find("tune").open || !this.hasImage) {
          return null;
        }
        return { header: { op: "suggest_profile" }, key: String(this.version) };
      },
      ask: (header) => this.ask(header),
      show: (reply) => this.showAnalysis(reply.header),
      clear: () => this.showAnalysis(null),
      fail: (error) => {
        this.showAnalysis(null);
        this.report(error, false);
      },
      busy: (change) => this.countFetching(change)
    });
  }
  /** State the properties of an answer to `suggest_profile`, or none. */
  showAnalysis(found) {
    this.suggested = found && suggestedSliders(found);
    this.find("tune-auto").disabled = found === null;
    this.find("tune-properties").replaceChildren(...propertyItems(found));
  }
  /** Offer the image and the detector's layers to be shown. */
  offer(layers) {
    const options = layers.map(({ name, description }) => {
      const option = new Option(name);
      option.title = description;
      return option;
    });
    this.layer.replaceChildren(new Option("image"), ...options);
    if (!layers.some((layer) => layer.name === this.shown)) {
      this.shown = "image";
    }
    this.layer.value = this.shown;
  }
  async applyPreset() {
    const preset = this.preset.value;
    if (preset === "") {
      return;
    }
    this.dropMove();
    await this.change(async () => {
      try {
        const reply = await this.ask({ op: "apply_preset", preset });
        this.parameters = reply.header.parameters;
      } catch (error) {
        this.preset.value = "";
        throw error;
      }
    });
  }
  async resetParameters() {
    this.dropMove();
    this.preset.value = "";
    await this.change(async () => {
      const reply = await this.ask({ op: "reset_parameters" });
      this.parameters = reply.header.parameters;
    });
  }
  async setParameter(name, value) {
    this.dropMove();
    this.preset.value = "";
    await this.change(async () => {
      try {
        const reply = await this.ask({ op: "set_parameters", values: { [name]: value } });
        this.parameters = reply.header.parameters;
      } catch (error) {
        const reply = await this.ask({ op: "parameters" });
        this.parameters = reply.header.parameters;
        throw error;
      }
    });
  }
  async setPreprocessing(name, value) {
    this.dropMove();
    await this.change(async () => {
      try {
        const reply = await this.ask({ op: "set_preprocessing", [name]: value });
        this.preprocessing = reply.header.preprocessing;
        this.imageStale = true;
        this.drawn = "";
        this.imageChanged();
      } catch (error) {
        const reply = await this.ask({ op: "preprocessing" });
        this.preprocessing = reply.header.preprocessing;
        throw error;
      }
    });
  }
  /** Let the controls show the values the session last stated. */
  showValues() {
    for (const name of Object.keys(PREPROCESSING)) {
      show2(this.find(name), this.preprocessing[name]);
    }
    show2(this.find("interpolation"), this.preprocessing.interpolation);
    this.built = showParameters(
      this.find("parameters"),
      this.parameters,
      this.built,
      (name, value) => void this.setParameter(name, value)
    );
    const detectors = [...this.detector.options].map((option) => option.value);
    this.comparing.offer(detectors, this.detector.value, this.parameters);
  }
  find(name) {
    return this.root.querySelector(`[data-testid="${name}"]`);
  }
  /** Send a request; a refused one throws the core's message. */
  async ask(header, buffers) {
    const reply = await this.transport.request(header, buffers);
    if (reply.header.status === "error") {
      throw new Error(String(reply.header.error));
    }
    return reply;
  }
  /**
   * Show an error.
   *
   * @param error - What went wrong.
   * @param passes - Whether a detection that succeeds later outdates it, as it
   *   does not for a refused change.
   */
  report(error, passes) {
    this.error.textContent = error instanceof Error ? error.message : String(error);
    this.errorPasses = passes;
    this.previewFailed = false;
  }
  /** Save the lines as the session writes them. */
  async saveCsv() {
    try {
      const reply = await this.ask({ op: "csv" });
      save("lines.csv", textOf(reply), "text/csv");
    } catch (error) {
      this.report(error, false);
    }
  }
  async load(file) {
    this.dropMove();
    await this.change(async () => {
      await this.ask({ op: "load_image" }, [await file.arrayBuffer()]);
      this.showLoaded();
    });
  }
  /** Load an example image, and the ground truth it comes with. */
  async loadExample(name) {
    this.dropMove();
    await this.change(async () => {
      await this.ask({ op: "load_example", name });
      this.evaluation.outdate();
      this.showLoaded();
    });
  }
  /** Take over that the session holds another image. */
  showLoaded() {
    this.hasImage = true;
    this.canvas.loaded();
    this.imageStale = true;
    this.drawn = "";
    this.imageChanged();
  }
  /** Offer the examples there are, those with ground truth marked so. */
  offerExamples(examples) {
    const select = this.find("example");
    select.replaceChildren(
      new Option("choose an example", ""),
      ...examples.map(
        ({ name, truth }) => new Option(truth ? `${name} (with ground truth)` : name, name)
      )
    );
    this.find("example-label").hidden = examples.length === 0;
  }
  /**
   * Change the session, then detect with what has become of it.
   *
   * @param requests - Sends the change and reads its answers.
   * @param detects - Whether a detection follows; not where nothing changed.
   */
  async change(requests, detects = true) {
    this.error.textContent = "";
    this.pending += 1;
    this.showBusy();
    try {
      await requests();
      this.wanted ||= detects;
    } catch (error) {
      this.report(error, false);
    } finally {
      this.pending -= 1;
      if (this.pending === 0) {
        this.showValues();
      }
      void this.detectWhenDue();
    }
  }
  /** Detect, unless a detection or a change is unanswered: they call again. */
  async detectWhenDue() {
    if (!this.detecting && this.pending === 0 && this.wanted) {
      this.wanted = false;
      if (this.hasImage) {
        this.detecting = true;
        this.showBusy();
        try {
          await this.detect();
        } catch (error) {
          this.report(error, true);
        }
        this.detecting = false;
        void this.detectWhenDue();
        return;
      }
    }
    this.showBusy();
    void this.showPicture();
    void this.showColors();
    this.showArrows();
    this.showProperties();
    this.evaluation.update();
    this.results.update();
    this.comparing.update();
  }
  busy() {
    return this.detecting || this.pending > 0 || this.wanted;
  }
  showBusy() {
    this.status.dataset.busy = String(
      this.busy() || this.fetching > 0 || this.editing > 0 || this.previewing
    );
    this.button.textContent = this.detecting ? "Detecting..." : "Detect";
    this.showEditing();
  }
  /** Detect once and draw the lines together with the image they belong to. */
  async detect() {
    const started = performance.now();
    const name = this.shown;
    const layers = name === "image" ? [] : [name];
    const picture = name === "image" && this.imageStale ? this.preparedImage() : null;
    const [image, detection, history] = await Promise.allSettled([
      picture,
      this.ask({ op: "detect", layers }),
      // what a detection answers does not say which steps can be repeated
      this.ask({ op: "steps" })
    ]);
    this.detected = detection.status === "fulfilled";
    if (this.detected && this.errorPasses) {
      this.error.textContent = "";
    }
    const lines = detection.status === "fulfilled" ? new Float64Array(detection.value.buffers[0]) : new Float64Array();
    if (detection.status === "fulfilled" && name !== "image") {
      this.canvas.setImage(grayOf(detection.value, 1), name);
      this.drawn = name;
    } else if (name === "image" && image.status === "fulfilled" && this.prepared) {
      this.canvas.setImage(this.prepared, name);
      this.drawn = name;
    } else {
      this.drawn = "";
    }
    this.showHistory(
      history.status === "fulfilled" ? history.value.header : { steps: [], repeatable: [] }
    );
    this.showLines(lines);
    const time = Math.round(performance.now() - started);
    this.showCount(this.detected ? ` in ${time} ms` : "Detection failed.");
    if (this.detected) {
      this.listener.detected?.(lines.length / 6);
    }
    if (image.status === "rejected") {
      throw image.reason;
    }
    if (detection.status === "rejected") {
      throw detection.reason;
    }
  }
  /** Draw other lines and list them; the selection is of the old ones. */
  showLines(lines) {
    const same = sameNumbers(lines, this.lines);
    const stale = this.picked && !same;
    this.picked &&= same;
    const dropped = this.selected >= 0 || stale;
    this.lines = lines;
    const other = !same || !this.detected;
    this.move = null;
    this.preview = null;
    this.showMove();
    this.canvas.setLines(lines);
    this.canvas.select(-1);
    this.table.setLines(lines);
    this.hideScript();
    this.selected = -1;
    this.results.dropLines(this.detected);
    this.evaluation.follow(other);
    if (other) {
      this.comparing.follow();
    }
    this.showEditing();
    if (dropped) {
      this.listener.dropped?.(stale);
    }
    void this.showBefore();
    void this.showViews();
    void this.readPointer();
    this.canvas.draw();
  }
  /**
   * Draw and list lines that a change has made of the shown ones. The selected
   * line stays selected while their number is the same.
   */
  showEdited(lines) {
    const kept = lines.length === this.lines.length;
    const line = this.selected;
    const changed = line >= 0 && kept && !sameRow(this.lines, lines, line);
    const other = !sameNumbers(lines, this.lines);
    this.lines = lines;
    if (this.move === null) {
      this.preview = null;
    }
    this.canvas.setLines(lines);
    this.table.setLines(lines);
    this.hideScript();
    if (line >= 0 && !kept) {
      const stale = this.picked;
      this.picked = false;
      this.selected = -1;
      this.dropMove();
      this.listener.dropped?.(stale);
    }
    this.canvas.select(this.selected);
    this.canvas.place(this.preview);
    this.table.select(this.selected);
    if (other) {
      this.results.dropLines(true);
    }
    this.evaluation.follow(other);
    if (other) {
      this.comparing.follow();
    }
    if (changed) {
      const values = lines.subarray(6 * line, 6 * line + 6);
      this.listener.moved?.(line, Array.from(values));
    }
    this.showEditing();
    void this.showBefore();
    void this.showViews();
    void this.readPointer();
    this.canvas.draw();
  }
  /** Change lines in the session and show what has become of them. */
  async edit(header) {
    const replaces = REPLACING.includes(String(header.op)) ? 1 : 0;
    this.editing += 1;
    this.replacing += replaces;
    this.error.textContent = "";
    this.showBusy();
    try {
      const reply = await this.ask(header);
      const count = this.lines.length;
      this.showHistory(reply.header);
      this.showEdited(new Float64Array(reply.buffers[0]));
      if (this.lines.length !== count) {
        this.showCount("");
      }
      if (header.op === "run_tool") {
        this.results.answered(String(header.name), reply);
      } else if (header.op === "repeat_steps" || header.op === "undo") {
        this.results.read(await this.ask({ op: "tool_results" }));
      }
    } catch (error) {
      this.preview = null;
      this.canvas.place(null);
      void this.showViews();
      if (header.op === "repeat_steps") {
        await this.showAnew();
      }
      this.report(error, false);
    } finally {
      this.editing -= 1;
      this.replacing -= replaces;
      this.showBusy();
      this.evaluation.update();
      this.results.update();
      this.comparing.update();
    }
  }
  /** Read the lines again after a change that an error has cut short. */
  async showAnew() {
    try {
      this.showFound(await this.ask({ op: "lines" }), true);
      this.results.read(await this.ask({ op: "tool_results" }));
    } catch {
    }
  }
  /** Whether lines can be changed now: not while they are being replaced. */
  changeable() {
    return this.detected && !this.busy() && this.replacing === 0;
  }
  /** Whether the selected line may be changed. */
  editable() {
    return this.selected >= 0 && this.changeable();
  }
  /** The end points the selected line is shown at. */
  shownEnds() {
    const own = 6 * this.selected;
    return this.preview ?? Array.from(this.lines.subarray(own, own + 4));
  }
  /** Wire the choices of how the lines are drawn. */
  buildDisplay() {
    const choose = (change) => {
      this.display = { ...this.display, ...change };
      this.canvas.show(this.display);
    };
    for (const name of SWITCHES) {
      const input = this.find(`show-${name}`);
      input.checked = this.display[name];
      input.addEventListener("change", () => {
        choose({ [name]: input.checked });
        if (name === "colors") {
          void this.showColors();
        }
      });
    }
    const map = this.find("color-map");
    map.append(...COLOR_MAPS.map((name) => new Option(name)));
    map.value = this.display.map;
    map.addEventListener("change", () => choose({ map: map.value }));
    this.find("fit-image").addEventListener("click", () => this.canvas.fit());
    this.find("zoom-line").addEventListener("click", () => {
      if (this.selected >= 0) {
        this.canvas.zoomTo(this.shownEnds());
      }
    });
    const color = this.find("line-color");
    color.value = this.display.color;
    color.addEventListener("input", () => choose({ color: color.value }));
    const [least, most] = NORMAL_BOUNDS;
    const box = this.find("display-values");
    const length = control(box, "normal-length", "normal length", "number", (value) => {
      choose({ length: Math.min(most, Math.max(least, Number(value))) });
      show2(length, this.display.length);
    });
    length.min = String(least);
    length.max = String(most);
    show2(length, this.display.length);
  }
  /** Select what a click in the image hits. */
  pick(x, y, reach, grabbed) {
    let lines = this.display.lines ? this.lines : new Float64Array();
    if (this.preview !== null && this.display.lines) {
      lines = lines.slice();
      lines.set(this.preview, 6 * this.selected);
    }
    lines = this.evaluation.pickable(lines);
    const line = nearestLine(lines, x, y, reach);
    const away = (index) => Math.sqrt(distanceSquared(lines, 6 * index, x, y));
    const lineAway = line < 0 ? Infinity : away(line);
    const onTruth = this.evaluation.pick(x, y, reach, lineAway + reach / 2);
    if (onTruth && line < 0) {
      return;
    }
    if (grabbed) {
      if (line < 0 || away(this.selected) <= away(line) + reach / PICK_DISTANCE) {
        return;
      }
    }
    this.select(line, "image");
  }
  /** Set the selected line to where it has been dragged. */
  setLine(line, ends) {
    if (!this.editable() || line !== this.selected) {
      this.canvas.place(this.preview);
      return;
    }
    this.preview = ends;
    this.canvas.place(ends);
    this.profile.showMark();
    void this.edit({ op: "set_line", line, endpoints: ends });
  }
  /** Let each list of tabs show the panel of the one that is chosen. */
  buildTabs() {
    for (const list2 of this.root.querySelectorAll('[role="tablist"]')) {
      const tabs = [...list2.querySelectorAll('[role="tab"]')];
      const open2 = (chosen) => {
        for (const tab of tabs) {
          const selected = tab === chosen;
          tab.setAttribute("aria-selected", String(selected));
          tab.tabIndex = selected ? 0 : -1;
          const panel = tab.getAttribute("aria-controls");
          this.root.getElementById(panel).hidden = !selected;
        }
        if (chosen.id.startsWith("tab-")) {
          const evaluating = chosen.id === "tab-evaluate";
          this.evaluation.open(evaluating);
          this.comparing.open(chosen.id === "tab-compare");
        }
        if (chosen.id.startsWith("show-")) {
          this.find("full-switch").hidden = this.surfaceOpen();
          void this.showViews();
        }
      };
      tabs.forEach((tab, at) => {
        tab.addEventListener("click", () => open2(tab));
        tab.addEventListener("keydown", (event) => {
          const to = {
            ArrowLeft: at + tabs.length - 1,
            ArrowRight: at + 1,
            Home: 0,
            End: tabs.length - 1
          }[event.key];
          if (to === void 0) {
            return;
          }
          event.preventDefault();
          event.stopPropagation();
          const next = tabs[to % tabs.length];
          open2(next);
          next.focus();
        });
      });
    }
  }
  /** Add a slider and a number field for each value of a move. */
  buildMove() {
    const fieldset = this.find("move");
    const buttons = fieldset.querySelector(".buttons");
    for (const name of MOVE_NAMES) {
      const { label, reach } = MOVES[name];
      const row = document.createElement("div");
      row.className = "move";
      const text = document.createElement("span");
      text.textContent = label;
      const slider = document.createElement("input");
      slider.type = "range";
      slider.min = String(-reach);
      slider.max = String(reach);
      slider.step = "0.1";
      slider.value = "0";
      slider.dataset.testid = `move-${name}`;
      slider.setAttribute("aria-label", `${label}, slider`);
      const field = document.createElement("input");
      field.type = "number";
      field.step = "any";
      field.value = "0";
      field.dataset.testid = `move-${name}-value`;
      field.setAttribute("aria-label", label);
      slider.addEventListener("input", () => {
        field.value = slider.value;
        this.setMove(name, Number(slider.value));
      });
      field.addEventListener("input", () => {
        const value = Number(field.value);
        if (field.value !== "" && Number.isFinite(value)) {
          slider.value = field.value;
          this.setMove(name, value);
        }
      });
      field.addEventListener("change", () => {
        field.value = String(this.move?.values[name] ?? 0);
      });
      row.append(text, slider, field);
      fieldset.insertBefore(row, buttons);
    }
    this.find("keep").addEventListener("click", () => this.keep());
    this.find("reset").addEventListener("click", () => this.dropMove());
  }
  setMove(name, value) {
    if (!this.editable()) {
      return;
    }
    this.move ??= {
      line: this.selected,
      values: { shift: 0, rotate: 0, start: 0, end: 0 },
      stale: false
    };
    this.move.values[name] = value;
    this.move.stale = true;
    if (MOVE_NAMES.every((other) => this.move.values[other] === 0)) {
      this.move = null;
      this.preview = null;
      this.canvas.place(null);
      void this.showViews();
    } else {
      void this.previewMove();
    }
    this.showEditing();
  }
  /**
   * Show where the pending move puts the line, asking for one preview at a time:
   * the latest values are asked for next.
   */
  async previewMove() {
    if (this.previewing) {
      return;
    }
    this.previewing = true;
    this.showBusy();
    for (let move = this.move; move !== null && move.stale; move = this.move) {
      move.stale = false;
      const [preview] = await Promise.allSettled([
        this.ask({ op: "preview_line", line: move.line, ...move.values }),
        this.showViews()
      ]);
      if (this.move !== move) {
        continue;
      }
      if (preview.status === "fulfilled") {
        this.preview = Array.from(new Float64Array(preview.value.buffers[0]));
        this.canvas.place(this.preview);
        if (this.previewFailed) {
          this.previewFailed = false;
          this.error.textContent = "";
        }
      } else {
        this.preview = null;
        this.canvas.place(null);
        this.report(preview.reason, false);
        this.previewFailed = true;
      }
      this.profile.showMark();
    }
    this.previewing = false;
    this.showBusy();
  }
  /** Make the pending move a step. */
  keep() {
    const move = this.move;
    if (move === null) {
      return;
    }
    this.move = null;
    this.showMove();
    void this.edit({ op: "move_line", line: move.line, ...move.values });
  }
  /** Forget the pending move. */
  dropMove() {
    if (this.move === null) {
      return;
    }
    this.move = null;
    this.preview = null;
    this.canvas.place(null);
    this.showMove();
    void this.showViews();
  }
  /** Let the move's controls show the pending values. */
  showMove() {
    for (const name of MOVE_NAMES) {
      const value = String(this.move?.values[name] ?? 0);
      this.find(`move-${name}`).value = value;
      this.find(`move-${name}-value`).value = value;
    }
    this.showEditing();
  }
  /** Enable what can change lines now. */
  showEditing() {
    const editable = this.editable();
    this.find("zoom-line").disabled = this.selected < 0;
    this.find("lines-hint").hidden = this.selected >= 0;
    this.find("move-legend").textContent = this.selected < 0 ? "Selected line" : `Line ${this.selected}`;
    this.find("move").disabled = !editable;
    const pending = editable && this.move !== null;
    this.find("keep").disabled = !pending;
    this.find("reset").disabled = !pending;
    const changeable = this.changeable();
    for (const name of Object.keys(FLIPS)) {
      this.find(name).disabled = !changeable;
    }
    this.find("csv").disabled = !this.detected || this.busy() || this.editing > 0;
    this.find("script").disabled = !this.hasImage || this.busy();
    this.find("undo").disabled = !changeable || this.steps.length === 0 && this.move === null;
    const repeat = this.find("repeat");
    repeat.hidden = !this.detected || this.repeatable.length === 0;
    repeat.disabled = !changeable;
    const runs = this.root.querySelectorAll(
      '.tools [data-testid="run"], .line-tools [data-testid="run"]'
    );
    for (const run of runs) {
      run.disabled = !changeable;
    }
    this.evaluation.holdControls();
  }
  /** Wire the buttons that work on all lines. */
  buildActions() {
    for (const [button, name] of Object.entries(FLIPS)) {
      this.find(button).addEventListener("click", () => {
        this.keep();
        void this.edit({ op: "run_tool", name });
      });
    }
    this.find("undo").addEventListener("click", () => {
      if (this.move !== null) {
        this.dropMove();
        return;
      }
      void this.edit({ op: "undo" });
    });
    this.find("repeat").addEventListener("click", () => {
      this.keep();
      void this.edit({ op: "repeat_steps" });
    });
    this.find("show-before").addEventListener("change", () => void this.showBefore());
    this.find("csv").addEventListener("click", () => void this.saveCsv());
    this.find("script").addEventListener("click", () => void this.showScript());
    this.find("copy").addEventListener("click", () => void this.copyScript());
  }
  /**
   * List the steps and offer to repeat, as an answer about the lines states.
   *
   * @param header - Holds `steps` and `repeatable`.
   */
  showHistory(header) {
    const steps = header.steps;
    this.steps = steps;
    this.repeatable = header.repeatable;
    const count = this.repeatable.length;
    const repeat = this.find("repeat");
    repeat.textContent = `Repeat ${count} ${count === 1 ? "step" : "steps"}`;
    repeat.title = this.repeatable.join(", ");
    const list2 = this.find("steps");
    list2.replaceChildren(
      ...steps.map((name) => {
        const item = document.createElement("li");
        item.textContent = name;
        return item;
      })
    );
    list2.scrollTop = list2.scrollHeight;
  }
  /**
   * Draw the lines as they were before the last step, while a person asks for
   * them and there is a step.
   */
  async showBefore() {
    const asked = ++this.earlier;
    const wanted = this.find("show-before").checked;
    if (!wanted || !this.detected || this.steps.length === 0) {
      this.canvas.setBefore(null);
      return;
    }
    this.fetching += 1;
    this.showBusy();
    try {
      const reply = await this.ask({ op: "before" });
      if (asked === this.earlier) {
        this.canvas.setBefore(
          reply.header.lines === null ? null : endsOf(new Float64Array(reply.buffers[0]))
        );
      }
    } catch (error) {
      if (asked === this.earlier) {
        this.canvas.setBefore(null);
        if (!this.busy()) {
          this.report(error, true);
        }
      }
    } finally {
      this.fetching -= 1;
      this.showBusy();
    }
  }
  async showScript() {
    this.editing += 1;
    this.showBusy();
    try {
      const reply = await this.ask({ op: "script" });
      this.find("script-text").value = String(reply.header.script);
      this.find("copy").textContent = "Copy";
      this.find("script-view").hidden = false;
    } catch (error) {
      this.report(error, false);
    } finally {
      this.editing -= 1;
      this.showBusy();
    }
  }
  hideScript() {
    this.find("script-view").hidden = true;
  }
  async copyScript() {
    const text = this.find("script-text");
    let done = "Copied";
    try {
      await navigator.clipboard.writeText(text.value);
    } catch {
      text.focus();
      text.select();
      done = "Selected, now copy it";
    }
    this.find("copy").textContent = done;
  }
  /**
   * Show the controls of the tools, those of the tab `lines` beside the lines.
   * Those of a tool that is as it was stay, and a value a person has entered is
   * taken over into new ones.
   */
  showTools(tools) {
    const flips = Object.values(FLIPS);
    const offered = tools.filter((tool) => !flips.includes(tool.name));
    const before = this.tools;
    this.tools = new Map(
      offered.map((tool) => {
        const built = JSON.stringify(tool);
        const old = before.get(tool.name);
        if (old?.built === built) {
          return [tool.name, old];
        }
        const box = this.buildTool(tool);
        if (old !== void 0) {
          takeOver(old.box, box);
        }
        return [tool.name, { built, box }];
      })
    );
    this.results.offer(offered.map((tool) => tool.name));
    const boxes = [...this.tools.values()].map(({ box }) => box);
    const others = boxes.filter((box) => !(box instanceof HTMLDetailsElement));
    this.find("no-tools").hidden = others.length > 0;
    place(this.find("tools"), others);
    place(
      this.find("line-tools"),
      boxes.filter((box) => box instanceof HTMLDetailsElement)
    );
    this.showEditing();
  }
  /**
   * The controls of one tool: one per value and a button that runs it. Beside
   * the lines they open on request, so that the tab stays short.
   */
  buildTool(tool) {
    const folded = tool.tab === "lines";
    const box = document.createElement(folded ? "details" : "fieldset");
    box.dataset.testid = folded ? "line-tool" : "tool";
    box.dataset.tool = tool.name;
    fillTool(box, tool, folded ? "summary" : "legend", (values) => {
      this.keep();
      if (tool.follows) {
        this.results.follow(tool.name, values);
        return;
      }
      const request = { op: "run_tool", name: tool.name, values };
      void this.edit({ ...request, selected: this.selected });
    });
    box.append(this.results.area(tool.name));
    return box;
  }
  /** Drop what was computed from the prepared image before this one. */
  imageChanged() {
    this.version += 1;
    this.arrowsShown = null;
    this.arrows.forget();
    this.canvas.setArrows(null);
    this.colorsShown = -1;
    this.canvas.setColors(null);
    this.analysis.forget();
    this.showAnalysis(null);
    this.surface.forget();
    this.results.dropLines(false);
    this.comparing.imageChanged();
  }
  /**
   * Bring the image's colors to the canvas where they are asked for. While a
   * change or a detection is unanswered, what follows it does so.
   */
  async showColors() {
    const version = this.version;
    const wanted = this.display.colors && this.hasImage && this.colored;
    this.find("show-colors").disabled = this.hasImage && !this.colored;
    if (!wanted || this.busy() || this.colorsShown === version) {
      return;
    }
    this.colorsShown = version;
    this.countFetching(1);
    try {
      const reply = await this.ask({ op: "color_image" });
      if (this.version === version) {
        this.canvas.setColors(grayOf(reply, 0));
      }
    } catch (error) {
      this.colorsShown = -1;
      if (!this.busy()) {
        this.report(error, true);
      }
    } finally {
      this.countFetching(-1);
    }
  }
  /** Add the switch of the gradient arrows and the controls of their values. */
  buildArrows() {
    const box = this.find("arrow-values");
    const entered = (name) => (value) => {
      this.arrowValues = { ...this.arrowValues, [name]: value };
      this.showArrowValues();
      this.error.textContent = "";
      this.showArrows();
    };
    const source = document.createElement("select");
    source.dataset.testid = "arrow-source";
    source.title = "Phase arrows need a detector with a quadrature filter.";
    source.append(...ARROW_SOURCES.map(([name, label]) => new Option(label, name)));
    source.addEventListener("change", () => entered("source")(source.value));
    const sourceLabel = document.createElement("label");
    sourceLabel.append("source", source);
    box.append(sourceLabel);
    for (const name of ["cell", "threshold"]) {
      control(box, `arrow-${name}`, name, "number", entered(name));
    }
    control(box, "arrow-scaled", "scaled", "checkbox", entered("scaled"));
    const color = document.createElement("input");
    color.type = "color";
    color.dataset.testid = "arrow-color";
    color.value = this.display.arrowColor;
    color.addEventListener("input", () => {
      this.display = { ...this.display, arrowColor: color.value };
      this.canvas.show(this.display);
    });
    const colorLabel = document.createElement("label");
    colorLabel.append("color", color);
    box.append(colorLabel);
    this.showArrowValues();
    const switched = this.find("arrows");
    switched.addEventListener("change", () => {
      box.hidden = !switched.checked;
      this.showArrows();
    });
  }
  showArrowValues() {
    for (const [name, value] of Object.entries(this.arrowValues)) {
      show2(this.find(`arrow-${name}`), value);
    }
  }
  /**
   * Bring the arrows up to date. While a change or a detection is unanswered,
   * what follows it does so.
   */
  showArrows() {
    if (!this.busy() || !this.find("arrows").checked) {
      void this.arrows.update();
    }
  }
  followArrows() {
    return new Latest({
      want: () => {
        if (!this.find("arrows").checked || !this.hasImage) {
          return null;
        }
        const values = this.arrowValues;
        const header = { op: "arrows", ...values };
        const detection = values.source === "gradient" ? null : this.generation;
        if (detection !== null && !this.detected) {
          return null;
        }
        return { header, values, key: JSON.stringify([this.version, detection, header]) };
      },
      ask: (header) => this.ask(header),
      show: (reply, { key, values }) => {
        this.arrowsShown = { key, values };
        this.canvas.setArrows(new Float32Array(reply.buffers[0]));
      },
      clear: () => {
        this.arrowsShown = null;
        this.canvas.setArrows(null);
      },
      fail: (error) => {
        this.report(error, false);
        const shown = this.arrowsShown;
        if (shown === null || shown.values.source !== "gradient") {
          this.arrowsShown = null;
          this.canvas.setArrows(null);
          return;
        }
        this.arrowValues = shown.values;
        this.showArrowValues();
        return shown.key;
      },
      busy: (change) => this.countFetching(change)
    });
  }
  /** Count a picture or a result that is being fetched to be shown. */
  countFetching(change) {
    this.fetching += change;
    this.showBusy();
  }
  /**
   * State how many lines there are, or why there are none.
   *
   * @param note - What follows the count, or what stands in its place.
   */
  showCount(note) {
    const count = this.lines.length / 6;
    this.status.textContent = this.detected ? `${count} lines${note}` : note;
    if (this.detected) {
      this.status.dataset.count = String(count);
    } else {
      delete this.status.dataset.count;
    }
    this.status.dataset.generation = String(++this.generation);
  }
  /** Fetch the image a detection reads. */
  async preparedImage() {
    this.imageStale = false;
    try {
      const reply = await this.ask({ op: "prepared_image" });
      this.colored = reply.header.colored === true;
      this.prepared = grayOf(reply, 0);
    } catch (error) {
      this.imageStale = true;
      throw error;
    }
  }
  /**
   * Bring the canvas to what a person wants to see. While a change or a
   * detection is unanswered, the detection that follows does it.
   */
  async showPicture() {
    const name = this.detected ? this.shown : "image";
    if (!this.hasImage || this.busy() || this.drawn === name) {
      return;
    }
    this.fetching += 1;
    this.showBusy();
    try {
      let image;
      if (name === "image") {
        if (this.imageStale) {
          await this.preparedImage();
          void this.showColors();
        }
        image = this.prepared;
      } else {
        image = grayOf(await this.ask({ op: "layer_image", layer: name }), 0);
      }
      if (name !== (this.detected ? this.shown : "image")) {
        return;
      }
      this.canvas.setImage(image, name);
      this.drawn = name;
      this.canvas.draw();
      void this.showViews();
      void this.readPointer();
    } catch (error) {
      if (!this.busy()) {
        this.report(error, true);
      }
    } finally {
      this.fetching -= 1;
      this.showBusy();
    }
  }
  /** Select a line, or none with -1, as a person did in image or table. */
  select(line, where) {
    this.picked = line >= 0;
    this.mark(line, where);
    const values = line < 0 ? [] : this.lines.subarray(6 * line, 6 * line + 6);
    this.listener.selected?.(line, Array.from(values));
  }
  /** Mark a line everywhere and bring it into view where it was not chosen. */
  mark(line, where) {
    if (line !== this.selected) {
      this.keep();
      this.preview = null;
    }
    this.selected = line;
    this.canvas.select(line);
    this.table.select(line);
    if (line >= 0 && where !== "table") {
      this.table.reveal(line);
    }
    if (line >= 0 && where !== "image") {
      const [x1, y1, x2, y2] = this.lines.subarray(6 * line, 6 * line + 4);
      this.canvas.reveal((x1 + x2) / 2, (y1 + y2) / 2);
    }
    this.showEditing();
    void this.showViews();
    this.evaluation.selectionChanged();
  }
  /**
   * Bring the view of the selected line that is shown up to date; the other one
   * asks for nothing.
   *
   * @returns Settles with the profile's answer.
   */
  showViews() {
    this.results.update();
    this.surface.show();
    return this.profile.show();
  }
  surfaceOpen() {
    return !this.root.getElementById("view-surface").hidden;
  }
  /** Whether the pending move has been refused, which its preview reports. */
  moveRefused() {
    return this.previewFailed && this.move !== null;
  }
  /**
   * State the pixel under the pointer and its value. A layer's value is asked
   * for, one at a time: the pointer's last place is asked for next.
   */
  async readPointer() {
    const at = this.hover;
    const name = this.drawn;
    if (at === null || name === "") {
      this.state(null);
      return;
    }
    if (name === "image") {
      const { pixels, width, height } = this.prepared;
      if (at.x >= width || at.y >= height) {
        this.state(null);
        return;
      }
      this.state({ ...at, name, value: pixels[at.y * width + at.x] });
      return;
    }
    if (this.reading) {
      return;
    }
    this.reading = true;
    let value;
    try {
      const reply = await this.ask({ op: "layer_value", layer: name, ...at });
      value = reply.header.value;
    } catch {
      value = void 0;
    }
    this.reading = false;
    if (this.hover === at && this.drawn === name) {
      this.state(value === void 0 ? null : { ...at, name, value });
    } else {
      void this.readPointer();
    }
  }
  state(read) {
    this.pointer.textContent = read === null ? "" : `x ${read.x}  y ${read.y}  ${read.name} ${read.value}`;
    this.pointer.dataset.value = read === null ? "" : String(read.value);
  }
};
function mount(element, transport, listener = {}) {
  const root = element.attachShadow({ mode: "open" });
  root.innerHTML = PAGE;
  installGuides(root);
  let viewer = null;
  try {
    viewer = new Viewer(root, transport, listener);
  } catch (error) {
    root.querySelector('[data-testid="error"]').textContent = String(error);
  }
  transport.follow?.((notice) => {
    if (ownNotice(notice)) {
      viewer?.sync(notice.edited === true);
    }
  });
  return {
    reload: () => viewer?.reload(),
    sync: (edited = false) => viewer?.sync(edited),
    select: (line) => viewer?.choose(line),
    dispose: () => {
      closeGuide(root);
      viewer?.dispose();
    }
  };
}
var HEIGHT = "640px";
function render({ model, el }) {
  if (model.get("_part") !== void 0) {
    return renderPart({ model, el });
  }
  const box = document.createElement("div");
  box.style.height = HEIGHT;
  box.style.cssText += "border: 1px solid rgba(128, 138, 157, 0.35); border-radius: 8px; overflow: hidden";
  el.append(box);
  const transport = widgetTransport(model);
  const view = mount(box, transport, {
    // show the line that is selected in Python, which drops the selection
    // itself once the lines are others
    detected: () => view.select(Number(model.get("selected"))),
    selected: (line) => select(line),
    // the kernel may have taken it for one of the new lines
    dropped: (stale) => {
      if (stale) {
        select(-1);
      }
    }
  });
  const select = (line) => {
    model.set("selected", line);
    model.save_changes();
  };
  const follow2 = () => view.select(Number(model.get("selected")));
  const reload = (content) => {
    if (content.refresh === true) {
      view.reload();
    } else if ("changed" in content && !transport.sent(content.changed)) {
      view.sync(content.edited === true);
    }
  };
  model.on("change:selected", follow2);
  model.on("msg:custom", reload);
  return () => {
    model.off("change:selected", follow2);
    model.off("msg:custom", reload);
    transport.close();
    view.dispose();
    box.remove();
  };
}
var viewer_default = { render };
function register() {
  class AnalyzerElement extends HTMLElement {
    static observedAttributes = ["url"];
    /** The address the element shows now. */
    #url = null;
    shown = null;
    constructor() {
      super();
      const style = document.createElement("style");
      style.textContent = `:host { display: block; height: ${HEIGHT}; }`;
      this.attachShadow({ mode: "open" }).append(style);
    }
    get url() {
      return this.getAttribute("url");
    }
    set url(value) {
      if (value === null) {
        this.removeAttribute("url");
      } else {
        this.setAttribute("url", value);
      }
    }
    connectedCallback() {
      if (Object.prototype.hasOwnProperty.call(this, "url")) {
        const early = this.url;
        delete this.url;
        this.url = early;
      }
      this.update();
    }
    disconnectedCallback() {
      this.update();
    }
    attributeChangedCallback() {
      this.update();
    }
    /** Show the server at the element's address, if it is in a page. */
    update() {
      const url = this.isConnected ? this.getAttribute("url") : null;
      if (url === this.#url) {
        return;
      }
      this.#url = url;
      this.shown?.view.dispose();
      this.shown?.close();
      this.shown?.box.remove();
      this.shown = null;
      if (url === null) {
        return;
      }
      const box = document.createElement("div");
      box.style.height = "100%";
      this.shadowRoot.append(box);
      let transport;
      try {
        transport = webSocketTransport(url);
      } catch (error) {
        transport = { request: () => Promise.reject(error), close: () => {
        } };
      }
      const view = mount(box, transport, {
        detected: (count) => this.tell("lsfm-detect", { count }),
        selected: (index, line) => this.tell("lsfm-select", index < 0 ? { index } : { index, line }),
        dropped: () => this.tell("lsfm-select", { index: -1 }),
        moved: (index, line) => this.tell("lsfm-select", { index, line })
      });
      this.shown = { box, view, close: () => transport.close() };
    }
    tell(name, detail) {
      this.dispatchEvent(
        new CustomEvent(name, { detail, bubbles: true, composed: true })
      );
    }
  }
  customElements.define("lsfm-analyzer", AnalyzerElement);
}
if (typeof customElements !== "undefined" && !customElements.get("lsfm-analyzer")) {
  register();
}
registerElements();
export {
  viewer_default as default,
  mount,
  webSocketTransport
};
