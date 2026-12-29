/**
 * The view of a line's quality surface: its controls, the drawing that a person
 * turns, and the marks of the line's and of the best position.
 */

import { choice, control, short, show } from "./controls";
import { guideButton } from "./guides";
import { Latest, type Wanted } from "./latest";
import type { Header, Reply } from "./transport";
import { PLOT } from "./theme";

/**
 * The values of the quality surface, as the page starts with them: `source` is
 * what its values are read from, and `count` tells that `step` is a number of
 * samples along the line, not their distance in pixels.
 */
const SURFACE = {
  shift: 1,
  rotation: 1,
  samples: 41,
  interpolation: "bilinear",
  source: "sobel",
  step: 1,
  count: false,
  fast: false,
};

/** The sources of the surface's values: the Sobel magnitude or a layer. */
const SOURCES = ["sobel", "mag"];

/** How the surface is drawn, and what is drawn around it. */
const STYLES = [
  "filled mesh",
  "filled",
  "wireframe",
  "hidden line",
  "points",
  "no plot",
] as const;
const FRAMES = ["frame", "box", "none"] as const;

interface Look {
  style: (typeof STYLES)[number];
  frame: (typeof FRAMES)[number];
}

/** The views from a side, along the rotations and along the shifts. */
const SIDES = {
  shift: { azimuth: 0, elevation: 0 },
  rotation: { azimuth: -90, elevation: 0 },
};

type SurfaceValues = typeof SURFACE;

/** How the surface is seen at first: turned about the upright axis and tilted. */
const FIRST_SIGHT = { azimuth: -35, elevation: 30 };

/** How far a drag turns the surface, in degrees per screen pixel. */
const TURN = 0.5;

/** How high the surface is drawn, where its sides are 2 wide. */
const SURFACE_HEIGHT = 1.2;

/** The quality of a line over shifts and rotations, as the session states it. */
export interface Surface {
  line: number;
  /** Shifts and rotations run from minus to plus these. */
  shift: number;
  rotation: number;
  /** How many shifts, and as many rotations. */
  samples: number;
  /** Rows of rotations, columns of shifts. */
  values: Float64Array;
  /** At the line as it is. */
  value: number;
  bestShift: number;
  bestRotation: number;
  bestValue: number;
}

/** The colors of the layers, from blue for 0 to red for 1. */
export function colorOf(share: number): string {
  const [red, green, blue] = [3, 2, 1].map((at) =>
    Math.round(255 * Math.min(1, Math.max(0, 1.5 - Math.abs(4 * share - at)))),
  );
  return `rgb(${red}, ${green}, ${blue})`;
}

/** A place of the drawn surface: on the canvas, and how near to the viewer. */
type Place = [x: number, y: number, near: number];

/**
 * Draw a quality surface as a mesh of filled cells, the far ones first, with
 * its axes and the marks of the line's and of the best position.
 *
 * @param element - The canvas; a hidden one is left alone.
 * @param surface - What to draw, or null to clear.
 * @param azimuth - Degrees about the upright axis.
 * @param elevation - Degrees from the side, 0, to the top, 90.
 * @param look - How the surface and what surrounds it are drawn.
 */
function drawSurface(
  element: HTMLCanvasElement,
  surface: Surface | null,
  azimuth: number,
  elevation: number,
  look: Look,
): void {
  const ratio = window.devicePixelRatio;
  const width = element.clientWidth;
  const height = element.clientHeight;
  element.width = Math.round(width * ratio);
  element.height = Math.round(height * ratio);
  const context = element.getContext("2d")!;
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
  // the best position need not be a sample, and can lie above them all
  const top = Number.isFinite(surface.bestValue)
    ? Math.max(largest, surface.bestValue)
    : largest;
  const range = top - least || 1;
  const upright = (value: number) => ((value - least) / range - 0.5) * SURFACE_HEIGHT;

  // x runs over the shifts and y over the rotations, both from -1 to 1
  const turn = (azimuth * Math.PI) / 180;
  const tilt = (elevation * Math.PI) / 180;
  const [cos, sin] = [Math.cos(turn), Math.sin(turn)];
  const [flat, steep] = [Math.cos(tilt), Math.sin(tilt)];
  // the scale depends on the tilt alone, so that a turn does not zoom
  const reach = (SURFACE_HEIGHT / 2) * flat + Math.SQRT2 * steep;
  const scale = Math.max(
    0,
    Math.min((width - 90) / (2 * Math.SQRT2), (height - 36) / (2 * reach)),
  );
  const project = (x: number, y: number, z: number): Place => {
    const across = x * cos - y * sin;
    const away = x * sin + y * cos;
    return [
      width / 2 + scale * across,
      height / 2 - scale * (z * flat + away * steep),
      z * steep - away * flat,
    ];
  };
  const floor = -SURFACE_HEIGHT / 2;
  const path = (places: Place[], closed: boolean) => {
    context.beginPath();
    places.forEach(([x, y], at) => context[at === 0 ? "moveTo" : "lineTo"](x, y));
    if (closed) {
      context.closePath();
    }
  };

  context.lineWidth = 1;
  context.strokeStyle = PLOT.grid;
  const corners: [number, number][] = [
    [-1, -1],
    [1, -1],
    [1, 1],
    [-1, 1],
  ];
  const ring = (z: number) => {
    path(
      corners.map(([x, y]) => project(x, y, z)),
      true,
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

  const places: Place[] = [];
  const along = (index: number) => (2 * index) / (samples - 1) - 1;
  values.forEach((value, index) => {
    const column = index % samples;
    const row = (index - column) / samples;
    places.push(project(along(column), along(row), upright(value)));
  });
  const cells: { first: number; near: number; share: number }[] = [];
  for (let row = 0; row + 1 < samples; row++) {
    for (let column = 0; column + 1 < samples; column++) {
      const first = row * samples + column;
      const around = [first, first + 1, first + samples + 1, first + samples];
      let near = 0;
      let height = 0;
      for (const at of around) {
        near += places[at][2] / 4;
        height += values[at] / 4;
      }
      cells.push({ first, near, share: (height - least) / range });
    }
  }
  cells.sort((one, other) => one.near - other.near);
  context.lineJoin = "round";
  context.lineWidth = samples > 61 ? 0.25 : 0.6;
  const mesh = "rgba(0, 0, 0, 0.45)";
  const { style } = look;
  // "no plot" leaves the frame, the axes and the marks
  for (const { first, share } of style === "no plot" ? [] : cells) {
    path(
      [
        places[first],
        places[first + 1],
        places[first + samples + 1],
        places[first + samples],
      ],
      true,
    );
    if (style === "points") {
      continue;
    }
    if (style !== "wireframe") {
      // a hidden line's cells are cleared to the background, to hide the far
      const hidden = style === "hidden line";
      context.globalCompositeOperation = hidden ? "destination-out" : "source-over";
      context.fillStyle = hidden ? "#000" : colorOf(share);
      context.fill();
      context.globalCompositeOperation = "source-over";
    }
    // a filled cell is stroked in its own color, to close the seams
    context.strokeStyle =
      style === "filled mesh"
        ? mesh
        : style === "filled" || style === "wireframe"
          ? colorOf(share)
          : PLOT.text;
    context.stroke();
  }
  if (style === "points") {
    values.forEach((value, index) => {
      const [x, y] = places[index];
      context.fillStyle = colorOf((value - least) / range);
      context.fillRect(x - 1.5, y - 1.5, 3, 3);
    });
  }

  // the axes are the edges of the floor that are nearest, and the upright one
  // at the corner furthest to the left
  const front = cos >= 0 ? -1 : 1;
  const side = sin >= 0 ? -1 : 1;
  const [leftX, leftY] = corners.reduce((one, other) =>
    project(...other, floor)[0] < project(...one, floor)[0] ? other : one,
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
  // the texts of an axis stand off its own edge, so that those of the two axes
  // part at the corner they share
  const axis = (
    place: (along: number) => Place,
    most: number,
    name: string,
    room: number,
  ) => {
    const [x, y] = place(0);
    const length = Math.hypot(x - centerX, y - centerY) || 1;
    const out = [(x - centerX) / length, (y - centerY) / length];
    path([place(-1), place(1)], false);
    context.stroke();
    const label = (text: string, [atX, atY]: Place, away: number) =>
      context.fillText(text, atX + out[0] * away, atY + out[1] * away);
    label(short(-most), place(-1), 12);
    label(short(most), place(1), 12);
    label(name, place(0), room);
  };
  axis((along) => project(along, front, floor), shift, "shift (px)", 24);
  axis((along) => project(side, along, floor), rotation, "rotation (\u00b0)", 36);
  const foot = project(leftX, leftY, floor);
  const head = project(leftX, leftY, upright(top));
  path([foot, head], false);
  context.stroke();
  context.textAlign = "right";
  context.textBaseline = "bottom";
  context.fillText(short(least), foot[0] - 4, foot[1] - 1);
  context.textBaseline = "middle";
  context.fillText(short(top), head[0] - 4, head[1]);

  drawMarks();

  function mark(x: number, y: number, value: number, color: string): void {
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

  /** The marks of the line's and of the best position. */
  function drawMarks(): void {
    mark(0, 0, surface!.value, "#fff");
    mark(
      surface!.bestShift / shift,
      surface!.bestRotation / rotation,
      surface!.bestValue,
      "#ff00ff",
    );
  }
}

/** A request of a quality surface. */
interface SurfaceWanted extends Wanted {
  line: number;
  values: SurfaceValues;
  /** The image, the line and its move: everything but the surface's values. */
  basis: string;
}

/** The markup of the view, for a shadow root or a panel of one. */
export const SURFACE_HTML = `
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

/** The styles of the view besides those of its row of values. */
export const SURFACE_STYLE = `
  figure canvas.surface { cursor: grab; }
  .marks { display: flex; flex-wrap: wrap; align-items: center; gap: 2px 12px; }
  .marks { padding: 2px 8px 4px; font-variant-numeric: tabular-nums; }
  .marks label { display: flex; gap: 4px; align-items: center; }
  .marks select { margin: 0; font: inherit; }
  .dot { display: inline-block; width: 7px; height: 7px; margin-right: 4px; }
  .dot { border: 1.5px solid var(--_text); border-radius: 50%; background: #fff; }
  .dot.best { background: #ff00ff; }
`;

/** What the view needs of what it is part of. */
export interface SurfaceHost {
  /** Send a request; a refused one throws. */
  ask(header: Header): Promise<Reply>;
  /** The selected line, -1 for none. */
  selected(): number;
  /** The lines: six numbers each. */
  lines(): Float64Array;
  /** The pending move of the selected line, or null. */
  move(): Record<string, number> | null;
  /** Counts the images, to tell what belongs to which. */
  version(): number;
  /** Counts the detections, whose layers a surface can be read from. */
  generation(): number;
  /** Whether the view is shown; a hidden one asks for nothing. */
  open(): boolean;
  /** Whether a change or a detection is under way, which drops the lines. */
  busy(): boolean;
  /** Whether a pending move has been refused, which is reported already. */
  moveRefused(): boolean;
  /** Show an error. */
  report(error: unknown): void;
  clearError(): void;
  /** Count a result that is being fetched: 1 at its start, -1 at its end. */
  countFetching(change: number): void;
}

export class SurfaceView {
  private values: SurfaceValues = { ...SURFACE };
  /** The surface that is drawn, and what it was asked with. */
  private drawn: (SurfaceWanted & { data: Surface }) | null = null;
  private readonly surfaces: Latest<SurfaceWanted>;
  private sight = { ...FIRST_SIGHT };
  private look: Look = { style: "filled mesh", frame: "frame" };
  private readonly canvas: HTMLCanvasElement;
  /** Whether the surface is to be drawn before the next frame. */
  private turning = false;
  /** A surface handed over as numbers, which no request computes. */
  private given: Surface | null = null;

  /**
   * @param find - Finds an element of the view's markup by its test id.
   * @param host - What the view is part of.
   */
  constructor(
    private readonly find: <T extends HTMLElement>(name: string) => T,
    private readonly host: SurfaceHost,
  ) {
    this.canvas = this.find("surface");
    this.surfaces = this.follow();
    this.build();
  }

  /** Bring the surface up to date, where it is shown. */
  show(): void {
    const selected = this.host.selected();
    // the surface of another line does not stay while this one's is on its way
    if (this.drawn !== null && this.drawn.data.line !== selected) {
      this.forget();
    }
    this.find("surface-caption").textContent =
      selected < 0
        ? "Select a line to see its quality surface."
        : `Line ${selected}: mean gradient over shift and rotation`;
    void this.surfaces.update();
  }

  /** Drop what is drawn, so that it is asked for again. */
  forget(): void {
    this.surfaces.forget();
    this.drop();
  }

  /**
   * Draw a surface that is handed over, without a session, or with null none.
   * Its values are not to be chosen then, so their controls are hidden.
   */
  give(data: Surface | null): void {
    this.given = data;
    this.find("surface-values").hidden = data !== null;
    this.find("surface-caption").textContent =
      data === null ? "" : "Mean gradient over shift and rotation";
    this.describe(data);
    this.draw();
  }

  private follow(): Latest<SurfaceWanted> {
    const host = this.host;
    return new Latest({
      want: () => {
        const line = host.selected();
        if (!host.open() || line < 0) {
          return null;
        }
        const values = this.values;
        const { source, step, count, ...rest } = values;
        const header: Header = { op: "surface", line, ...rest };
        header[count ? "points" : "step"] = step;
        if (source !== "sobel") {
          header.layer = source;
        }
        const move = host.move();
        if (move !== null) {
          header.move = { ...move };
        }
        const row = Array.from(host.lines().subarray(6 * line, 6 * line + 6));
        // a layer is another one after another detection
        const found = header.layer === undefined ? 0 : host.generation();
        const key = JSON.stringify([host.version(), found, row, header]);
        const basis = JSON.stringify([host.version(), found, line, row, header.move]);
        return { header, key, basis, line, values };
      },
      ask: (header) => host.ask(header),
      show: ({ header, buffers }, wanted) => {
        const { line, values } = wanted;
        const data: Surface = {
          line,
          shift: values.shift,
          rotation: values.rotation,
          samples: values.samples,
          values: new Float64Array(buffers[0]),
          // a number that JSON cannot write arrives as its name
          value: Number(header.value),
          bestShift: Number(header.best_shift),
          bestRotation: Number(header.best_rotation),
          bestValue: Number(header.best_value),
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
          this.drop(); // it is of the line as it was
          return;
        }
        // the controls have to state the values of what is drawn
        this.values = shown.values;
        this.showValues();
        return shown.key;
      },
      busy: (change) => host.countFetching(change),
    });
  }

  /** Take the drawn surface away. */
  private drop(): void {
    this.drawn = null;
    this.describe(null);
    this.draw();
  }

  /** State the marked positions and the values the surface spans. */
  private describe(data: Surface | null): void {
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
    const number = (value: number) => String(Number(value.toPrecision(4)));
    const at = (shift: number, rotation: number, value: number) =>
      `shift ${number(shift)} px, rotation ${number(rotation)}\u00b0, ` +
      `value ${number(value)}`;
    // a surface that was handed over may come without its marks
    current.textContent = Number.isFinite(data.value)
      ? `current: ${at(0, 0, data.value)}`
      : "";
    best.textContent = Number.isFinite(data.bestValue)
      ? `best: ${at(data.bestShift, data.bestRotation, data.bestValue)}`
      : "";
    range.textContent = `values ${number(least)} to ${number(largest)}`;
    Object.assign(canvas.dataset, {
      line: data.line,
      grid: [data.samples, least, largest].join(),
      value: String(data.value),
      best: [data.bestShift, data.bestRotation, data.bestValue].join(),
    });
  }

  /** Draw the surface as it is seen now. */
  private draw(): void {
    this.turning = false;
    const { azimuth, elevation } = this.sight;
    this.canvas.dataset.view = `${azimuth},${elevation}`;
    const data = this.given ?? this.drawn?.data ?? null;
    Object.assign(this.canvas.dataset, this.look);
    drawSurface(this.canvas, data, azimuth, elevation, this.look);
  }

  private showValues(): void {
    for (const [name, value] of Object.entries(this.values)) {
      show(this.find(`surface-${name}`), value);
    }
  }

  /** Add the controls of the values, and let the mouse turn the surface. */
  private build(): void {
    const box = this.find("surface-values");
    const labels = {
      shift: "shift (px)",
      rotation: "rotation (\u00b0)",
      samples: "samples",
      step: "line step",
      count: "step is a count",
      fast: "fast",
    };
    const entered = (name: keyof SurfaceValues, value: unknown) => {
      this.values = { ...this.values, [name]: value };
      this.showValues();
      this.host.clearError();
      this.show();
    };
    for (const name of ["shift", "rotation", "samples", "step"] as const) {
      control(box, `surface-${name}`, labels[name], "number", (value) => {
        entered(name, value);
      });
    }
    for (const name of ["count", "fast"] as const) {
      control(box, `surface-${name}`, labels[name], "checkbox", (value) => {
        entered(name, value);
      });
    }
    const select = (name: string, choices: readonly string[], chosen: string) => {
      const element = this.find<HTMLSelectElement>(name);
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
      ["frame", FRAMES],
    ] as const) {
      const element = select(`surface-${name}`, choices, this.look[name]);
      element.addEventListener("change", () => {
        this.look = { ...this.look, [name]: element.value };
        this.draw();
      });
    }
    for (const side of ["shift", "rotation"] as const) {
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
    let last: [number, number] | null = null;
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
        elevation: Math.min(90, Math.max(0, elevation + (event.clientY - y) * TURN)),
      };
      // drawn once a frame, however often the pointer moves
      if (!this.turning) {
        this.turning = true;
        requestAnimationFrame(() => this.draw());
      }
    });
    for (const end of ["pointerup", "pointercancel"]) {
      canvas.addEventListener(end, () => (last = null));
    }
    this.find("surface-reset").addEventListener("click", () => {
      this.sight = { ...FIRST_SIGHT };
      this.draw();
    });
    new ResizeObserver(() => this.draw()).observe(canvas);
  }
}
