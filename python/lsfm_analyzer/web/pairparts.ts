/**
 * The views of a pair of pictures: the two pictures side by side with their
 * matched lines, and the 3D lines of the matches. Both are bound to the
 * `PairLink` that they share, and hold the controls of what they show.
 */

import type { Gray } from "./canvas";
import { save } from "./controls";
import { nearestLine } from "./geometry";
import { GUIDE_STYLE, closeGuide, guideButton, installGuides } from "./guides";
import {
  PairLink,
  SIDES,
  type Matcher,
  type PairChanged,
  type Side,
} from "./pairlink";
import { PART_STYLE } from "./parts";
import { STAGE } from "./theme";
import { colorOf } from "./surface";
import { valueControl } from "./tools";

/** How far a click may miss a line, in CSS pixels. */
const REACH = 6;

/** How much farther than this a press may move and still be a click. */
const CLICK = 4;

const PAIR_STYLE = `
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

/** A view of a pair, built in the shadow root of an element. */
export abstract class PairPart {
  protected readonly root: ShadowRoot;
  protected link: PairLink | null = null;
  private stop: () => void = () => {};
  private frame = 0;

  constructor(
    element: HTMLElement,
    style: string,
    html: string,
  ) {
    this.root = element.shadowRoot ?? element.attachShadow({ mode: "open" });
    this.root.innerHTML = `<style>${PART_STYLE}${GUIDE_STYLE}${PAIR_STYLE}${style}</style>
      <div class="part">${html}<div class="error" role="alert" data-testid="error"></div></div>`;
    installGuides(this.root);
  }

  bind(link: PairLink | null): void {
    if (link === this.link) {
      return;
    }
    this.stop();
    this.link = link;
    this.stop = link?.subscribe((what) => this.changed(what)) ?? (() => {});
    this.changed("state");
    this.changed("status");
    if (link?.live) {
      void link.open();
    }
  }

  dispose(): void {
    closeGuide(this.root);
    this.bind(null);
    cancelAnimationFrame(this.frame);
    this.frame = 0;
  }

  protected find<T extends HTMLElement>(name: string): T {
    return this.root.querySelector<T>(`[data-testid="${name}"]`)!;
  }

  protected showStatus(): void {
    this.find("error").textContent = this.link?.problem() ?? "";
    this.root.host.setAttribute("data-busy", String(this.link?.busy() ?? false));
  }

  /** Draw once, however many changes are told one after the other. */
  protected redraw(): void {
    if (this.frame === 0) {
      this.frame = requestAnimationFrame(() => {
        this.frame = 0;
        this.draw();
      });
    }
  }

  protected abstract draw(): void;

  protected abstract changed(what: PairChanged): void;
}

/** Size a canvas to its place on the screen; returns its context in CSS pixels. */
function prepare(
  canvas: HTMLCanvasElement,
): { context: CanvasRenderingContext2D; width: number; height: number } {
  const ratio = window.devicePixelRatio;
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (
    canvas.width !== Math.round(width * ratio) ||
    canvas.height !== Math.round(height * ratio)
  ) {
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
  }
  const context = canvas.getContext("2d")!;
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.clearRect(0, 0, width, height);
  return { context, width, height };
}

/** Follow presses on a canvas: a drag, a click and the wheel. */
function follow(
  canvas: HTMLCanvasElement,
  handlers: {
    drag(x: number, y: number, dx: number, dy: number, event: PointerEvent): void;
    click(x: number, y: number, event: PointerEvent): void;
    move(x: number, y: number): void;
    leave(): void;
    wheel(x: number, y: number, factor: number): void;
  },
): void {
  let press: { x: number; y: number; lastX: number; lastY: number; moved: boolean } | null =
    null;
  const at = (event: { clientX: number; clientY: number }) => {
    const box = canvas.getBoundingClientRect();
    return [event.clientX - box.left, event.clientY - box.top] as const;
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
  canvas.addEventListener("pointercancel", () => (press = null));
  canvas.addEventListener("pointerleave", () => handlers.leave());
  canvas.addEventListener(
    "wheel",
    (event) => {
      event.preventDefault();
      handlers.wheel(...at(event), Math.exp(-event.deltaY * 0.0015));
    },
    { passive: false },
  );
}

/** Whether two selected lines are the two of one match. */
function joined(link: PairLink, left: number, right: number): boolean {
  return right >= 0 && link.partner("left", left) === right;
}

/** A depth or a position, without an exponent for the large ones. */
function written(value: number): string {
  return Math.abs(value) >= 100 ? value.toFixed(0) : value.toPrecision(3);
}

/** The color of the match of a left line, far from that of its neighbors. */
function matchColor(line: number, alpha = 1): string {
  return `hsla(${Math.round((line * 137.508) % 360)}, 90%, 60%, ${alpha})`;
}

/** The gray values of a picture as something a canvas can draw. */
const bitmaps = new WeakMap<Gray, HTMLCanvasElement>();

function bitmapOf(image: Gray): HTMLCanvasElement {
  let bitmap = bitmaps.get(image);
  if (bitmap === undefined) {
    bitmap = document.createElement("canvas");
    bitmap.width = image.width;
    bitmap.height = image.height;
    const context = bitmap.getContext("2d")!;
    const data = context.createImageData(image.width, image.height);
    const rgba = new Uint32Array(data.data.buffer);
    for (let at = 0; at < rgba.length; at++) {
      rgba[at] = 0xff000000 | (image.pixels[at] * 0x010101);
    }
    context.putImageData(data, 0, 0);
    bitmaps.set(image, bitmap);
  }
  return bitmap;
}

/** Where a picture lies on the canvas: a pixel (x, y) is at ox + s * x. */
interface Pane {
  left: number;
  width: number;
  height: number;
  s: number;
  ox: number;
  oy: number;
}

/** A line of one of the two pictures. */
interface Hit {
  side: Side;
  line: number;
}

const GAP = 12;

const MATCHES_STYLE = `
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

const MATCHES_HTML = `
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

/** The two pictures side by side with their matched lines. */
export class MatchesPart extends PairPart {
  private readonly canvas: HTMLCanvasElement;
  private view = { zoom: 1, dx: 0, dy: 0 };
  /** The sizes of the pictures the view was fitted to. */
  private sizes = "";
  private hover: Hit | null = null;
  private built = "";
  /** The values a person has chosen for each matcher. */
  private readonly chosen = new Map<string, Record<string, unknown>>();

  constructor(element: HTMLElement) {
    super(element, MATCHES_STYLE, MATCHES_HTML);
    this.canvas = this.find("pictures");
    new ResizeObserver(() => this.redraw()).observe(this.canvas);
    follow(this.canvas, {
      drag: (_x, _y, dx, dy) => this.pan(dx, dy),
      click: (x, y, event) => this.click(x, y, event.shiftKey),
      move: (x, y) => this.point(this.hit(x, y)),
      leave: () => this.point(null),
      wheel: (x, y, factor) => this.zoom(x, y, factor),
    });
    this.find("matcher").addEventListener("change", () => this.showValues());
    this.find("match").addEventListener("click", () => {
      const matcher = this.find<HTMLSelectElement>("matcher").value;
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
    for (const side of SIDES) {
      for (const name of [`file-${side}`, `drop-${side}`]) {
        const input = this.find<HTMLInputElement>(name);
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

  override bind(link: PairLink | null): void {
    if (link !== this.link) {
      this.built = "";
      this.sizes = "";
      this.hover = null;
    }
    super.bind(link);
  }

  protected changed(what: PairChanged): void {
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

  private async load(side: Side, file: File | undefined): Promise<void> {
    if (file !== undefined && this.link?.live) {
      await this.link.load(side, await file.arrayBuffer());
    }
  }

  /** Offer the matchers, once their names are known. */
  private showMatchers(): void {
    const matchers: Matcher[] = this.link?.matchers ?? [];
    const key = matchers.map((one) => one.name).join();
    if (key === this.built) {
      return;
    }
    this.built = key;
    const select = this.find<HTMLSelectElement>("matcher");
    const before = select.value;
    select.replaceChildren(...matchers.map((one) => new Option(one.name)));
    if (matchers.some((one) => one.name === before)) {
      select.value = before;
    }
    this.showValues();
  }

  private showValues(): void {
    const select = this.find<HTMLSelectElement>("matcher");
    const matcher = this.link?.matchers.find((one) => one.name === select.value);
    const list = this.find("values");
    if (matcher === undefined) {
      list.replaceChildren();
      return;
    }
    select.title = matcher.description;
    const chosen = this.chosen.get(matcher.name) ?? {};
    this.chosen.set(matcher.name, chosen);
    list.replaceChildren(
      ...matcher.parameters.map((value) => {
        const input = valueControl({
          ...value,
          default: (chosen[value.name] ?? value.default) as number | boolean | string,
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
      }),
    );
  }

  private showControls(): void {
    const link = this.link;
    const busy = link?.busy() ?? true;
    const lines = (side: Side) => (link?.side(side).lines.length ?? 0) / 6;
    const left = link?.left.selected ?? -1;
    const right = link?.right.selected ?? -1;
    const matched = link !== null && joined(link, left, right);
    this.find<HTMLButtonElement>("match").disabled =
      busy || !link?.live || lines("left") === 0 || lines("right") === 0;
    this.find<HTMLButtonElement>("join").disabled =
      busy || left < 0 || right < 0 || matched;
    this.find<HTMLButtonElement>("remove").disabled = busy || !matched;
    this.find<HTMLButtonElement>("matches-csv").disabled =
      busy || link?.matcher === null || link === null;
    for (const side of SIDES) {
      this.find(`choose-${side}`).hidden =
        (link?.side(side).image ?? null) !== null || !(link?.live ?? false);
    }
    this.find("count").textContent = this.describe();
  }

  private describe(): string {
    const link = this.link;
    if (link === null) {
      return "";
    }
    const lines = SIDES.map((side) => `${side} ${link.side(side).lines.length / 6} lines`);
    const matches =
      link.matcher === null ? "not matched" : `${link.pairs.length / 2} matches`;
    const left = link.left.selected;
    const right = link.right.selected;
    let chosen = "";
    if (left >= 0 || right >= 0) {
      const name = (line: number) => (line < 0 ? "none" : String(line));
      chosen = ` · selected left ${name(left)}, right ${name(right)}`;
      const row = left < 0 ? -1 : link.matchRow(left);
      if (row >= 0 && joined(link, left, right)) {
        const distance = link.distances[row];
        chosen += Number.isNaN(distance)
          ? ", matched by hand"
          : `, distance ${distance.toFixed(3)}`;
      }
    }
    return `${matches} · ${lines.join(", ")}${chosen}`;
  }

  private panes(width: number, height: number): Record<Side, Pane | null> {
    const half = (width - GAP) / 2;
    const pane = (side: Side): Pane | null => {
      const image = this.link?.side(side).image ?? null;
      if (image === null || half <= 0 || height <= 0) {
        return null;
      }
      const s =
        Math.min(half / image.width, height / image.height) * this.view.zoom;
      const left = side === "left" ? 0 : half + GAP;
      return {
        left,
        width: half,
        height,
        s,
        ox: left + half / 2 - (image.width / 2 + this.view.dx * image.width - 0.5) * s,
        oy: height / 2 - (image.height / 2 + this.view.dy * image.height - 0.5) * s,
      };
    };
    return { left: pane("left"), right: pane("right") };
  }

  /** The pane at a place of the canvas, and its side. */
  private paneAt(x: number, y: number): { side: Side; pane: Pane } | null {
    const panes = this.panes(this.canvas.clientWidth, this.canvas.clientHeight);
    for (const side of SIDES) {
      const pane = panes[side];
      if (pane !== null && x >= pane.left && x <= pane.left + pane.width && y >= 0) {
        return { side, pane };
      }
    }
    return null;
  }

  private hit(x: number, y: number): Hit | null {
    const found = this.paneAt(x, y);
    if (found === null || this.link === null) {
      return null;
    }
    const { side, pane } = found;
    const line = nearestLine(
      this.link.side(side).lines,
      (x - pane.ox) / pane.s,
      (y - pane.oy) / pane.s,
      REACH / pane.s,
    );
    return { side, line };
  }

  private point(hit: Hit | null): void {
    const next = hit !== null && hit.line >= 0 ? hit : null;
    if (next?.side !== this.hover?.side || next?.line !== this.hover?.line) {
      this.hover = next;
      this.redraw();
    }
  }

  private click(x: number, y: number, shift: boolean): void {
    const hit = this.hit(x, y);
    if (hit !== null && (hit.line >= 0 || !shift)) {
      this.link!.choose(hit.side, hit.line, shift);
    }
  }

  private pan(dx: number, dy: number): void {
    const panes = this.panes(this.canvas.clientWidth, this.canvas.clientHeight);
    for (const side of SIDES) {
      const pane = panes[side];
      const image = this.link?.side(side).image;
      if (pane !== null && image) {
        this.view.dx -= dx / (pane.s * image.width);
        this.view.dy -= dy / (pane.s * image.height);
        break; // the two pictures move as one
      }
    }
    this.redraw();
  }

  /** Zoom about the point under the pointer, in both pictures alike. */
  private zoom(x: number, y: number, factor: number): void {
    const found = this.paneAt(x, y);
    const image = found && this.link?.side(found.side).image;
    if (!found || !image) {
      return;
    }
    const { pane } = found;
    const zoom = Math.min(40, Math.max(0.5, this.view.zoom * factor));
    const s = (pane.s / this.view.zoom) * zoom;
    const across = x - pane.left - pane.width / 2;
    const down = y - pane.height / 2;
    this.view.dx += (across / pane.s - across / s) / image.width;
    this.view.dy += (down / pane.s - down / s) / image.height;
    this.view.zoom = zoom;
    this.redraw();
  }

  /** The lines that are drawn over the others: the selected and hovered ones. */
  private highlighted(): Record<Side, Set<number>> {
    const found = { left: new Set<number>(), right: new Set<number>() };
    const link = this.link;
    if (link === null) {
      return found;
    }
    const add = (side: Side, line: number) => {
      if (line < 0 || 6 * line >= link.side(side).lines.length) {
        return;
      }
      found[side].add(line);
      const partner = link.partner(side, line);
      if (partner >= 0) {
        found[side === "left" ? "right" : "left"].add(partner);
      }
    };
    for (const side of SIDES) {
      add(side, link.side(side).selected);
    }
    if (this.hover !== null) {
      add(this.hover.side, this.hover.line);
    }
    return found;
  }

  protected draw(): void {
    const { context, width, height } = prepare(this.canvas);
    const link = this.link;
    if (link === null) {
      return;
    }
    const sizes = SIDES.map((side) => {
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
    for (const side of SIDES) {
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
        image.height * pane.s,
      );
      drawn += this.drawLines(context, pane, side, marked[side]);
      context.restore();
    }
    const links = this.drawLinks(context, panes, marked);
    this.canvas.dataset.lines = String(drawn);
    this.canvas.dataset.links = String(links);
    this.canvas.dataset.selected = `${link.left.selected}:${link.right.selected}`;
  }

  private drawLines(
    context: CanvasRenderingContext2D,
    pane: Pane,
    side: Side,
    marked: Set<number>,
  ): number {
    const link = this.link!;
    const lines = link.side(side).lines;
    const stroke = (line: number, color: string, width: number) => {
      const at = 6 * line;
      context.strokeStyle = color;
      context.lineWidth = width;
      context.beginPath();
      context.moveTo(pane.ox + pane.s * lines[at], pane.oy + pane.s * lines[at + 1]);
      context.lineTo(pane.ox + pane.s * lines[at + 2], pane.oy + pane.s * lines[at + 3]);
      context.stroke();
    };
    const colorFor = (line: number) => {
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
  private drawLinks(
    context: CanvasRenderingContext2D,
    panes: Record<Side, Pane | null>,
    marked: Record<Side, Set<number>>,
  ): number {
    const link = this.link!;
    const { left, right } = panes;
    if (left === null || right === null) {
      return 0;
    }
    const all = this.find<HTMLInputElement>("links").checked;
    const middle = (pane: Pane, lines: Float64Array, line: number) => {
      const at = 6 * line;
      const x = pane.ox + (pane.s * (lines[at] + lines[at + 2])) / 2;
      const y = pane.oy + (pane.s * (lines[at + 1] + lines[at + 3])) / 2;
      const inside =
        x >= pane.left && x <= pane.left + pane.width && y >= 0 && y <= pane.height;
      return inside ? ([x, y] as const) : null;
    };
    let drawn = 0;
    const join = (one: number, other: number, width: number, alpha: number) => {
      if (6 * one >= link.left.lines.length || 6 * other >= link.right.lines.length) {
        return; // the lines are being read anew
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
    // the more matches there are, the fainter each link, so the pictures show
    const faint = Math.min(0.5, Math.max(0.16, 60 / (link.pairs.length / 2 || 1)));
    const highlighted: [number, number][] = [];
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
}

const LINES3D_STYLE = `
  :host { height: 480px; }
  .stage canvas { cursor: grab; }
`;

const LINES3D_HTML = `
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

/** How the 3D lines are seen at first, turned a little from the left camera. */
const FIRST_SIGHT = { azimuth: -25, elevation: 15, zoom: 1, x: 0, y: 0 };

/** A point of a 3D line as the canvas has it: place and nearness. */
type Seen = [x: number, y: number, near: number];

/**
 * The 3D lines of a pair's matches, turned, moved and zoomed. The axes are the
 * cameras': x to the right, y down and z forward.
 */
export class Lines3DPart extends PairPart {
  private readonly canvas: HTMLCanvasElement;
  private sight = { ...FIRST_SIGHT };
  /** The calibration the fields were last filled from. */
  private filled = "";
  /** Each line's two ends on the canvas as last drawn. */
  private shown: [Seen, Seen][] = [];

  constructor(element: HTMLElement) {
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
            Math.max(-89, this.sight.elevation + dy * 0.4),
          );
        }
        this.redraw();
      },
      click: (x, y) => this.click(x, y),
      move: () => {},
      leave: () => {},
      wheel: (x, y, factor) => {
        const zoom = Math.min(60, Math.max(0.2, this.sight.zoom * factor));
        const grown = zoom / this.sight.zoom;
        const across = x - this.canvas.clientWidth / 2 - this.sight.x;
        const down = y - this.canvas.clientHeight / 2 - this.sight.y;
        this.sight.x -= across * (grown - 1);
        this.sight.y -= down * (grown - 1);
        this.sight.zoom = zoom;
        this.redraw();
      },
    });
    this.find("front").addEventListener("click", () => {
      this.sight = { ...FIRST_SIGHT, azimuth: 0, elevation: 0 };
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
    const calib = this.find<HTMLInputElement>("calib");
    calib.addEventListener("change", async () => {
      const file = calib.files?.[0];
      calib.value = "";
      if (file !== undefined) {
        await this.link?.calibrate({ middlebury: await file.text() });
      }
    });
    for (const [name, what, file] of [
      ["obj", "lines3d_obj", "lines3d.obj"],
      ["csv3d", "lines3d_csv", "lines3d.csv"],
    ]) {
      this.find(name).addEventListener("click", async () => {
        const text = await this.link?.export(what);
        if (typeof text === "string") {
          save(file, text, "text/plain");
        }
      });
    }
  }

  override bind(link: PairLink | null): void {
    if (link !== this.link) {
      this.filled = "";
    }
    super.bind(link);
  }

  protected changed(what: PairChanged): void {
    if (what === "status") {
      this.showStatus();
    } else if (what === "state") {
      this.fill();
    }
    this.showControls();
    this.redraw();
  }

  private field(name: string): HTMLInputElement {
    return this.find<HTMLInputElement>(name);
  }

  /**
   * Show the calibration in use, or else the middle of the left picture, both
   * in the pixels of the loaded picture, whatever its preprocessing scale.
   */
  private fill(): void {
    const link = this.link;
    const calibration = link?.calibration ?? null;
    const size = link?.size ?? null;
    const key = JSON.stringify([calibration, size]);
    if (key === this.filled) {
      return;
    }
    this.filled = key;
    const set = (name: string, value: number | undefined) => {
      this.field(name).value = value === undefined ? "" : String(value);
    };
    if (calibration !== null) {
      set("focal", calibration.focal[0]);
      set("cx", calibration.center[0]);
      set("cy", calibration.center[1]);
      set("cx-right", calibration.center_right[0]);
      set("baseline", calibration.baseline);
      // a new calibration shows the calibration's picture anew
      this.sight = { ...FIRST_SIGHT };
    } else if (size !== null && this.field("focal").value === "") {
      set("cx", (size[0] - 1) / 2);
      set("cy", (size[1] - 1) / 2);
    }
  }

  private calibrate(): void {
    const value = (name: string) =>
      this.field(name).value === "" ? null : Number(this.field(name).value);
    const [focal, cx, cy, baseline, right] = [
      "focal",
      "cx",
      "cy",
      "baseline",
      "cx-right",
    ].map(value);
    if (focal === null || cx === null || cy === null || baseline === null) {
      this.find("error").textContent =
        "the calibration needs a focal length, a center and a baseline";
      return;
    }
    const size = this.link?.size;
    void this.link?.calibrate({
      rectified: {
        focal,
        cx,
        cy,
        baseline,
        ...(right === null ? {} : { cx_right: right }),
        ...(size ? { width: size[0], height: size[1] } : {}),
      },
    });
  }

  private showControls(): void {
    const link = this.link;
    const busy = link?.busy() ?? true;
    const off = busy || !link?.live;
    this.find<HTMLButtonElement>("reconstruct").disabled =
      off || link?.matcher === null || link?.calibration === null;
    for (const name of ["calibrate", "forget"]) {
      this.find<HTMLButtonElement>(name).disabled = off;
    }
    for (const name of ["obj", "csv3d"]) {
      this.find<HTMLButtonElement>(name).disabled = busy || !link?.reconstructed;
    }
    this.find("count").textContent = this.describe();
  }

  private describe(): string {
    const link = this.link;
    if (link === null) {
      return "";
    }
    if (link.calibration === null) {
      return "No calibration: give one to compute 3D lines.";
    }
    if (!link.reconstructed) {
      return link.matcher === null
        ? "No matches yet: match the lines first."
        : "Ready to reconstruct.";
    }
    const reasons = [...link.skipped.values()];
    const count = (reason: string) => reasons.filter((one) => one === reason).length;
    const without =
      reasons.length === 0
        ? ""
        : `, ${reasons.length} without (${count("epipolar")} along the epipolar ` +
          `line, ${count("behind")} behind a camera)`;
    const row = link.left.selected < 0 ? -1 : link.matchRow(link.left.selected);
    const chosen = link.segmentMatches.indexOf(row);
    let selected = "";
    if (row >= 0 && chosen >= 0) {
      const z = (end: number) => written(link.segments[6 * chosen + end]);
      selected = ` · selected: depth ${z(2)} to ${z(5)}`;
    } else if (row >= 0) {
      const why = link.skipped.get(row);
      selected = why === undefined ? "" : ` · selected has no 3D line: ${why}`;
    }
    return `${link.segments.length / 6} 3D lines${without}${selected}`;
  }

  private click(x: number, y: number): void {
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
      const share =
        size > 0
          ? Math.min(1, Math.max(0, ((x - from[0]) * alongX + (y - from[1]) * alongY) / size))
          : 0;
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

  protected draw(): void {
    const { context, width, height } = prepare(this.canvas);
    const link = this.link;
    this.shown = [];
    this.canvas.dataset.lines = String(link ? link.segments.length / 6 : 0);
    if (link === null || link.segments.length === 0 || width === 0 || height === 0) {
      return;
    }
    const segments = link.segments;
    const count = segments.length / 6;
    // the middle and the extent that most lines keep within, so that a few far
    // ones do not push the rest into a corner
    const middles = [0, 1, 2].map((axis) =>
      Array.from(
        { length: count },
        (_, at) => (segments[6 * at + axis] + segments[6 * at + 3 + axis]) / 2,
      ),
    );
    const sorted = (values: number[]) => [...values].sort((one, other) => one - other);
    const quantile = (values: number[], share: number) =>
      values[Math.min(values.length - 1, Math.floor(share * values.length))];
    const center = middles.map((values) => quantile(sorted(values), 0.5));
    const away = sorted(
      middles[0].map((_, at) =>
        Math.hypot(...middles.map((values, axis) => values[at] - center[axis])),
      ),
    );
    const radius = quantile(away, 0.9) || away[away.length - 1] || 1;
    const depths = sorted(middles[2]);
    const [near, far] = [quantile(depths, 0.02), quantile(depths, 0.98)];

    const turn = (this.sight.azimuth * Math.PI) / 180;
    const tilt = (this.sight.elevation * Math.PI) / 180;
    const [cos, sin] = [Math.cos(turn), Math.sin(turn)];
    const [flat, steep] = [Math.cos(tilt), Math.sin(tilt)];
    const scale = (Math.min(width, height) / 1.6 / radius) * this.sight.zoom;
    const project = (x: number, y: number, z: number): Seen => {
      const [dx, dy, dz] = [x - center[0], y - center[1], z - center[2]];
      // turn about the upright axis, then tilt towards the viewer
      const across = dx * cos + dz * sin;
      const deep = -dx * sin + dz * cos;
      const down = dy * flat + deep * steep;
      const forward = -dy * steep + deep * flat;
      return [
        width / 2 + this.sight.x + scale * across,
        height / 2 + this.sight.y + scale * down,
        forward,
      ];
    };

    const byDistance = this.find<HTMLSelectElement>("color").value === "distance";
    let worst = 0;
    for (const distance of link.distances) {
      worst = Math.max(worst, Number.isNaN(distance) ? 0 : distance);
    }
    const color = (at: number): string => {
      const row = link.segmentMatches[at];
      if (byDistance) {
        const distance = link.distances[row];
        return Number.isNaN(distance) ? "#ddd" : colorOf(distance / (worst || 1));
      }
      const share = (middles[2][at] - near) / (far - near || 1);
      return colorOf(1 - Math.min(1, Math.max(0, share)));
    };

    this.drawCameras(context, link, project);
    const ends: [Seen, Seen][] = [];
    for (let at = 0; at < count; at++) {
      const point = (end: number) =>
        project(segments[end], segments[end + 1], segments[end + 2]);
      ends.push([point(6 * at), point(6 * at + 3)]);
    }
    this.shown = ends;
    const chosen = link.left.selected < 0 ? -1 : link.matchRow(link.left.selected);
    const order = ends
      .map((_, at) => at)
      .sort((one, other) =>
        // the far ones first, the chosen one last
        Number(link.segmentMatches[one] === chosen) -
          Number(link.segmentMatches[other] === chosen) ||
        ends[other][0][2] + ends[other][1][2] - ends[one][0][2] - ends[one][1][2],
      );
    context.lineCap = "round";
    const stroke = (at: number, ink: string, thick: number) => {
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
    const scaleText = byDistance
      ? `distance 0 (blue) to ${worst.toPrecision(2)} (red)`
      : `depth ${written(near)} (red) to ${written(far)} (blue)`;
    context.fillText(scaleText, 8, height - 8);
  }

  /** Mark where the two cameras stand and the way they look. */
  private drawCameras(
    context: CanvasRenderingContext2D,
    link: PairLink,
    project: (x: number, y: number, z: number) => Seen,
  ): void {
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
}
