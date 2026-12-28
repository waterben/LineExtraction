/**
 * What tools show besides lines: tables, plots and pictures with each tool's
 * controls, marks over the image, and the runs of the tools that follow the
 * selection.
 */

import type { Header, Reply } from "./viewer";

/** What the results need of the view they are part of. */
export interface ResultsHost {
  /** Send a request; a refused one throws the core's message. */
  ask(header: Header): Promise<Reply>;
  /** Count a request that is unanswered, with 1, and -1 once it is. */
  busy(change: number): void;
  /** Whether the lines shown are the session's and nothing is replacing them. */
  settled(): boolean;
  /** The selected line, or -1. */
  selected(): number;
}

/** A result as an answer describes it, its numbers as arrays named apart. */
interface Described {
  type: "table" | "plot" | "picture" | "marks";
  title: string;
  columns?: { name: string; array?: string; texts?: string[] }[];
  x_label?: string;
  y_label?: string;
  series?: { name: string; style: string; x: string; y: string }[];
  array?: string;
  color?: string | null;
  points?: string;
  segments?: string;
  labels?: Label[];
}

interface Label {
  x: number;
  y: number;
  text: string;
}

interface Table {
  type: "table";
  title: string;
  columns: { name: string; values: Float64Array | string[] }[];
}

interface Series {
  name: string;
  style: string;
  x: Float64Array;
  y: Float64Array;
}

interface Plot {
  type: "plot";
  title: string;
  xLabel: string;
  yLabel: string;
  series: Series[];
}

interface Picture {
  type: "picture";
  title: string;
  pixels: Uint8Array;
  width: number;
  height: number;
  channels: number;
}

interface Marks {
  type: "marks";
  title: string;
  color: string;
  points: Float64Array;
  segments: Float64Array;
  labels: Label[];
}

type Result = Table | Plot | Picture | Marks;

/** A tool that is run again whenever the selection or the lines change. */
interface Followed {
  values: Record<string, unknown>;
  results: Result[];
  error: string;
  /** What the last answer was for, "" before the first. */
  done: string;
  asking: boolean;
}

/** The color of marks that name none. */
const MARK_COLOR = "#00e5ff";

/** The colors of a plot's series, in turn. */
const SERIES_COLORS = [
  "#0066cc",
  "#e8710a",
  "#188038",
  "#d93025",
  "#9334e6",
  "#795548",
  "#e52592",
  "#607d8b",
];

/**
 * The most parts of one path: a browser strokes one long path far more slowly
 * than the same parts in several.
 */
const PATH_PARTS = 500;

/**
 * The most marks that are drawn anew with every frame. Beyond it, what is drawn
 * is moved with the image and drawn anew once the view rests.
 */
const MARKS_PER_FRAME = 5_000;

/** How long a view has to rest before many marks are drawn anew, in ms. */
const REST = 120;

/** The height of a row of a table, in pixels. */
const ROW = 18;

/** The rows of a table that are built at a time; its box shows fewer. */
const ROWS_BUILT = 16;

/** The styles of the results, for the root the view is built in. */
export const RESULTS_STYLE = `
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
    border: 1px solid #ddd;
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
  .result-head { position: sticky; top: 0; z-index: 1; background: #fff; }
  .result-head { font-weight: 600; box-shadow: 0 1px #ddd; }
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

/** The results that an answer lists, with their arrays taken from it. */
function parse(reply: Reply, listed: Described[]): Result[] {
  const arrays = reply.header.arrays as { name: string; shape: number[] }[];
  const places = new Map(arrays.map((array, place) => [array.name, place]));
  const numbers = (name: string) =>
    new Float64Array(reply.buffers[places.get(name)!]);
  return listed.map((one): Result => {
    const title = one.title;
    if (one.type === "table") {
      const columns = one.columns!.map((column) => ({
        name: column.name,
        values: column.texts ?? numbers(column.array!),
      }));
      return { type: "table", title, columns };
    }
    if (one.type === "plot") {
      const series = one.series!.map(({ name, style, x, y }) => ({
        name,
        style,
        x: numbers(x),
        y: numbers(y),
      }));
      const [xLabel, yLabel] = [one.x_label!, one.y_label!];
      return { type: "plot", title, xLabel, yLabel, series };
    }
    if (one.type === "picture") {
      const place = places.get(one.array!)!;
      const [height, width, channels = 1] = arrays[place].shape;
      const pixels = new Uint8Array(reply.buffers[place]);
      return { type: "picture", title, pixels, width, height, channels };
    }
    return {
      type: "marks",
      title,
      color: one.color ?? MARK_COLOR,
      points: numbers(one.points!),
      segments: numbers(one.segments!),
      labels: one.labels!,
    };
  });
}

/** A number as a table or an axis states it. */
function stated(value: number): string {
  return Number.isInteger(value) ? String(value) : String(Number(value.toPrecision(6)));
}

/** An element of a tag and, where given, its class and its text. */
function make<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  name = "",
  text = "",
): HTMLElementTagNameMap[K] {
  const element = document.createElement(tag);
  if (name !== "") {
    element.className = name;
  }
  element.textContent = text;
  return element;
}

/** A table that builds only the rows in view. */
function tableOf({ columns }: Table): HTMLElement {
  const box = make("div", "result-table");
  box.dataset.testid = "result-table";
  const count = columns[0]?.values.length ?? 0;
  box.dataset.rows = String(count);
  const template = `repeat(${columns.length}, minmax(7ch, 1fr))`;
  const width = `max(100%, ${8 * columns.length}ch)`;
  const row = (texts: string[], name: string) => {
    const line = make("div", name);
    line.style.gridTemplateColumns = template;
    texts.forEach((text, place) => {
      const column = columns[place];
      const cell = make("span", Array.isArray(column.values) ? "text" : "", text);
      cell.title = text;
      line.append(cell);
    });
    return line;
  };
  const head = row(
    columns.map(({ name }) => name),
    "result-row result-head",
  );
  head.style.width = width;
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
      const texts = columns.map(({ values }) =>
        Array.isArray(values) ? values[at] : stated(values[at]),
      );
      const line = row(texts, "result-row");
      line.style.top = `${at * ROW}px`;
      rows.push(line);
    }
    body.replaceChildren(...rows);
  };
  box.addEventListener("scroll", fill);
  fill();
  box.append(head, body);
  return box;
}

/** The least and the most of the finite numbers of all arrays. */
function extent(arrays: Float64Array[], start: [number, number]): [number, number] {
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

/** Round places within a range, about `count` of them. */
function ticks(least: number, most: number, count: number): number[] {
  const rough = (most - least) / count;
  const power = 10 ** Math.floor(Math.log10(rough));
  const step = power * ([1, 2, 5].find((one) => one * power >= rough) ?? 10);
  const first = Math.ceil(least / step);
  // counted from 0, as adding 1 to a huge number can leave it as it is
  return Array.from({ length: 2 * count + 1 }, (_, at) => (first + at) * step)
    .filter((place) => place <= most)
    .map((place) => Number(place.toPrecision(12)));
}

/** Draw a plot's axes and series at the size its canvas has. */
function drawPlot(canvas: HTMLCanvasElement, plot: Plot): void {
  const { clientWidth: width, clientHeight: height } = canvas;
  if (width === 0 || height === 0) {
    return; // its tab is not shown; it is drawn once it is
  }
  const ratio = window.devicePixelRatio;
  canvas.width = Math.round(width * ratio);
  canvas.height = Math.round(height * ratio);
  const context = canvas.getContext("2d")!;
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.font = "10px system-ui, sans-serif";

  const bars = plot.series.filter(({ style }) => style === "bars");
  let [low, high] = extent(
    plot.series.map(({ x }) => x),
    [Infinity, -Infinity],
  );
  // half a bar's room on either side, so that the outer bars are whole
  const room =
    bars.length === 0
      ? 0
      : (high - low) / Math.max(1, ...bars.map(({ x }) => x.length - 1));
  [low, high] = [low - room / 2, high + room / 2];
  const [bottom, top] = extent(
    plot.series.map(({ y }) => y),
    bars.length === 0 ? [Infinity, -Infinity] : [0, 0],
  );
  const left = plot.yLabel === "" ? 36 : 48;
  const under = plot.xLabel === "" ? 16 : 28;
  const [across, upward] = [width - left - 6, height - under - 6];
  const px = (value: number) => left + ((value - low) / (high - low)) * across;
  const py = (value: number) => 6 + ((top - value) / (top - bottom)) * upward;

  context.strokeStyle = "#ddd";
  context.fillStyle = "#555";
  context.textAlign = "right";
  context.textBaseline = "middle";
  for (const value of ticks(bottom, top, 4)) {
    context.beginPath();
    context.moveTo(left, py(value));
    context.lineTo(width - 6, py(value));
    context.stroke();
    context.fillText(stated(value), left - 4, py(value));
  }
  context.textAlign = "center";
  context.textBaseline = "top";
  for (const value of ticks(low, high, 5)) {
    context.fillText(stated(value), px(value), 6 + upward + 3);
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

  const slot = (room / (high - low)) * across * 0.8;
  plot.series.forEach((series, place) => {
    const { x, y, style } = series;
    const color = SERIES_COLORS[place % SERIES_COLORS.length];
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
          Math.abs(zero - atY),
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

/** A plot with its legend, drawn whenever its canvas takes a size. */
function plotOf(plot: Plot): HTMLElement[] {
  const canvas = make("canvas", "plot");
  canvas.dataset.testid = "result-plot";
  canvas.dataset.series = plot.series.map(({ x }) => x.length).join();
  new ResizeObserver(() => drawPlot(canvas, plot)).observe(canvas);
  const legend = make("div", "result-legend");
  plot.series.forEach(({ name }, place) => {
    if (name !== "") {
      const entry = make("span");
      const mark = make("i");
      mark.style.background = SERIES_COLORS[place % SERIES_COLORS.length];
      entry.append(mark, name);
      legend.append(entry);
    }
  });
  return [canvas, legend];
}

/** A picture, one canvas pixel for each of its own. */
function pictureOf({ pixels, width, height, channels }: Picture): HTMLElement {
  const canvas = make("canvas", "picture");
  canvas.dataset.testid = "result-picture";
  canvas.width = width;
  canvas.height = height;
  try {
    const context = canvas.getContext("2d")!;
    const image = context.createImageData(width, height);
    for (let at = 0, to = 0; to < image.data.length; at += channels, to += 4) {
      image.data[to] = pixels[at];
      image.data[to + 1] = pixels[at + (channels === 3 ? 1 : 0)];
      image.data[to + 2] = pixels[at + (channels === 3 ? 2 : 0)];
      image.data[to + 3] = 255;
    }
    context.putImageData(image, 0, 0);
  } catch {
    // a side longer than a canvas may be
    return make("p", "error", `A picture of ${width} by ${height} cannot be drawn.`);
  }
  return canvas;
}

/** How many of something there are. */
function counted(count: number, what: string): string {
  return `${count} ${what}${count === 1 ? "" : "s"}`;
}

/** What a tool's controls say of marks, which are drawn over the image. */
function marksNote({ color, points, segments, labels }: Marks): HTMLElement {
  const note = make("div");
  note.dataset.testid = "result-marks";
  const swatch = make("i", "result-swatch");
  swatch.style.background = color;
  const held = [
    [points.length / 2, "point"],
    [segments.length / 4, "segment"],
    [labels.length, "label"],
  ] as const;
  const listed = held
    .filter(([count]) => count > 0)
    .map(([count, what]) => counted(count, what));
  note.append(swatch, `${listed.join(", ") || "Nothing"} on the image`);
  return note;
}

/** One result under its title. */
function figureOf(result: Result): HTMLElement {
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

/** Marks of results, drawn on a canvas of their own over the image. */
class MarksLayer {
  private readonly canvas = make("canvas", "tool-marks");
  private marks: Marks[] = [];
  private view = { scale: 1, left: 0, top: 0, width: 0, height: 0 };
  /** The view that is drawn, or null while nothing is. */
  private drawn: MarksLayer["view"] | null = null;
  private count = 0;
  private due = 0;

  constructor(stage: HTMLElement) {
    this.canvas.dataset.testid = "tool-marks";
    stage.append(this.canvas);
  }

  show(marks: Marks[]): void {
    this.marks = marks;
    const count = (of: (one: Marks) => number) =>
      marks.reduce((sum, one) => sum + of(one), 0);
    const held = [
      count(({ points }) => points.length / 2),
      count(({ segments }) => segments.length / 4),
      count(({ labels }) => labels.length),
    ];
    this.canvas.dataset.marks = held.join();
    this.count = held[0] + held[1] + held[2];
    this.draw();
  }

  /** Follow the image's view, all in the canvas's own pixels. */
  place(
    scale: number,
    left: number,
    top: number,
    width: number,
    height: number,
  ): void {
    this.view = { scale, left, top, width, height };
    const drawn = this.drawn;
    if (
      this.count <= MARKS_PER_FRAME ||
      drawn === null ||
      drawn.width !== width ||
      drawn.height !== height
    ) {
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

  private draw(): void {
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
    const context = canvas.getContext("2d")!;
    context.clearRect(0, 0, width, height);
    this.drawn = this.marks.length > 0 ? this.view : null;
    const ratio = window.devicePixelRatio;
    // pixel (x, y) has its middle half a pixel right of and below its corner
    const px = (x: number) => left + (x + 0.5) * scale;
    const py = (y: number) => top + (y + 0.5) * scale;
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
}

/** The results of the tools a view shows. */
export class ToolResults {
  /** What the session keeps of the lines, by tool. */
  private kept = new Map<string, Result[]>();
  private readonly followed = new Map<string, Followed>();
  /** Where each tool's results go, beside its controls. */
  private readonly areas = new Map<string, HTMLElement>();
  private readonly marks: MarksLayer;
  /** Counts the changes of the lines, which outdate what follows them. */
  private version = 0;

  /**
   * @param host - The view that shows them.
   * @param stage - Holds the image's canvas; gets the marks' over it.
   */
  constructor(
    private readonly host: ResultsHost,
    stage: HTMLElement,
  ) {
    this.marks = new MarksLayer(stage);
  }

  /** Follow the image's view, all in the canvas's own pixels. */
  place(...view: Parameters<MarksLayer["place"]>): void {
    this.marks.place(...view);
  }

  /** A new area for a tool's results, to go with its controls. */
  area(name: string): HTMLElement {
    const area = make("div", "tool-results");
    area.dataset.testid = "tool-results";
    this.areas.set(name, area);
    this.render(name);
    return area;
  }

  /** Forget the tools that are not offered any more. */
  offer(names: string[]): void {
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
  answered(name: string, reply: Reply): void {
    const results = parse(reply, reply.header.results as Described[]);
    this.kept.set(name, results);
    this.render(name);
  }

  /** Show what the session keeps, of an answer to `tool_results`. */
  read(reply: Reply): void {
    const listed = reply.header.tool_results as {
      tool: string;
      results: Described[];
    }[];
    this.replace(
      new Map(listed.map(({ tool, results }) => [tool, parse(reply, results)])),
    );
  }

  /**
   * The lines are others: what the session kept of them is gone, and what
   * follows them is to be run again.
   *
   * @param detected - Whether there are lines; without, nothing stays shown.
   */
  dropLines(detected: boolean): void {
    this.version += 1;
    if (!detected) {
      for (const [name, followed] of this.followed) {
        followed.results = [];
        followed.error = "";
        this.render(name);
      }
    }
    this.replace(new Map());
  }

  /** Run a tool now, and again whenever the selection or the lines change. */
  follow(name: string, values: Record<string, unknown>): void {
    const results = this.followed.get(name)?.results ?? [];
    this.followed.set(name, {
      values,
      results,
      error: "",
      done: "",
      asking: false,
    });
    this.render(name);
    this.update();
  }

  /** Bring the tools that follow up to date. */
  update(): void {
    for (const name of this.followed.keys()) {
      void this.run(name);
    }
  }

  /** Run a following tool until its answer is that of what is shown. */
  private async run(name: string): Promise<void> {
    const followed = this.followed.get(name)!;
    const key = () => `${this.version}:${this.host.selected()}`;
    const due = () =>
      this.followed.get(name) === followed &&
      this.host.settled() &&
      key() !== followed.done;
    if (followed.asking || !due()) {
      return;
    }
    followed.asking = true;
    this.host.busy(1);
    while (due()) {
      const asked = key();
      const current = () =>
        this.followed.get(name) === followed && key() === asked;
      try {
        const reply = await this.host.ask({
          op: "run_tool",
          name,
          values: followed.values,
          selected: this.host.selected(),
        });
        if (current()) {
          followed.results = parse(reply, reply.header.results as Described[]);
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
  private replace(kept: Map<string, Result[]>): void {
    const names = new Set([...this.kept.keys(), ...kept.keys()]);
    this.kept = kept;
    for (const name of names) {
      this.render(name);
    }
  }

  /** Fill a tool's area, and draw the marks of all. */
  private render(name: string): void {
    const area = this.areas.get(name);
    const followed = this.followed.get(name);
    const results = followed?.results ?? this.kept.get(name) ?? [];
    const parts: HTMLElement[] = [];
    if (followed !== undefined) {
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

  private showMarks(): void {
    const shown = new Map(this.kept);
    for (const [name, { results }] of this.followed) {
      shown.set(name, results);
    }
    this.marks.show(
      [...shown.values()].flat().filter((one): one is Marks => one.type === "marks"),
    );
  }
}
