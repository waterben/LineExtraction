/**
 * The profile of the selected line: mean and deviation across it and, in full,
 * the values along it with the cross-section at one position. The full page and
 * the view on its own show it through `ProfileView`.
 */

import { choice, control, short, show } from "./controls";
import { guideButton } from "./guides";
import { Latest, type Wanted } from "./latest";
import type { Header, Reply } from "./transport";
import { PLOT } from "./theme";

/** How a line's profile is sampled, as the page starts with it. */
const PROFILE = { range: 5, per: 1, step: 1, interpolation: "bilinear" };

type ProfileValues = typeof PROFILE;

/**
 * The least and the most of each number of the profile: the range and the
 * sample distance in pixels, and the offsets per pixel.
 */
const PROFILE_BOUNDS = { range: [1, 50], per: [1, 40], step: [0.1, 1000] } as const;

/** The most positions the values along a line are asked for at. */
const MAX_ALONG = 10_000;

/** What the plots of a line's profile are drawn from. */
interface Plot {
  line: number;
  offsets: number[];
  mean: Float64Array;
  deviation: Float64Array;
  /** The values along the line, where the full profile is shown. */
  along: { values: Float64Array; step: number; length: number } | null;
}

/** The values across a line at one position. */
interface Cross {
  line: number;
  /** Pixels from the line's first end point. */
  position: number;
  /** One value per offset of the profile. */
  values: Float64Array;
}

/**
 * Clear a plot's canvas and draw its frame, with the least and largest value.
 *
 * @param element - The canvas; a hidden one is left alone.
 * @param values - What the plot has to hold; NaN does not count.
 * @returns What to draw with, or null where there is nothing to draw.
 */
function plotFrame(
  element: HTMLCanvasElement,
  values: Iterable<number>,
  held: [number, number] | null = null,
) {
  const ratio = window.devicePixelRatio;
  const width = element.clientWidth;
  const height = element.clientHeight;
  element.width = Math.round(width * ratio);
  element.height = Math.round(height * ratio);
  const context = element.getContext("2d")!;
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
  const y = (value: number) => bottom - ((value - lowest) * (bottom - 8)) / range;
  context.strokeStyle = PLOT.grid;
  context.strokeRect(left, 8, right - left, bottom - 8);
  context.fillStyle = PLOT.text;
  context.font = "11px system-ui, sans-serif";
  context.textAlign = "right";
  context.fillText(short(highest), left - 4, 16);
  context.fillText(short(lowest), left - 4, bottom);
  context.textAlign = "center";
  return { context, left, right, bottom, height, y, bounds: [lowest, highest] as const };
}

/** Draw values as one curve; a value that is NaN leaves a gap. */
function curve(
  context: CanvasRenderingContext2D,
  values: Float64Array,
  x: (index: number) => number,
  y: (value: number) => number,
  color: string,
): void {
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

/**
 * Draw the profile across a line: the mean over the offsets, around it the
 * deviation and, where given, the values at one position. An offset without a
 * value, which is NaN, leaves a gap.
 *
 * @param deviation - Whether the deviation is drawn around the mean.
 * @param held - The values the axis spans, or null to fit what is drawn.
 * @returns The values the axis spans, or null where nothing is drawn.
 */
function drawProfile(
  element: HTMLCanvasElement,
  plot: Plot | null,
  cross: Float64Array | null,
  shown: boolean,
  held: [number, number] | null,
): [number, number] | null {
  const { offsets, mean, deviation } = plot ?? {
    offsets: [],
    mean: new Float64Array(),
    deviation: new Float64Array(),
  };
  const around = shown
    ? [-1, 1].flatMap((side) =>
        Array.from(mean, (value, index) => value + side * deviation[index]),
      )
    : Array.from(mean);
  const frame = plotFrame(element, [...around, ...(cross ?? [])], held);
  if (frame === null) {
    return null;
  }
  const { context, left, right, bottom, height, y } = frame;
  // the offsets increase; those handed over need not be evenly spaced
  const first = offsets[0];
  const span = offsets[offsets.length - 1] - first || 1;
  const at = (offset: number) => left + ((offset - first) * (right - left)) / span;
  const x = (index: number) => at(offsets[index]);
  const ticks = new Set([first, offsets[offsets.length - 1]]);
  if (first <= 0 && offsets[offsets.length - 1] >= 0) {
    ticks.add(0);
    context.strokeStyle = PLOT.grid;
    context.beginPath();
    context.moveTo(at(0), 8);
    context.lineTo(at(0), bottom);
    context.stroke();
  }
  for (const offset of ticks) {
    context.fillText(String(offset), at(offset), height - 4);
  }

  // what a held axis does not span stays outside the frame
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

/** Draw the values along a line, with a share of its length marked. */
function drawAlong(
  element: HTMLCanvasElement,
  along: Plot["along"],
  share: number,
): void {
  const frame = plotFrame(element, along?.values ?? []);
  if (frame === null || along === null) {
    return;
  }
  const { context, left, right, bottom, height, y } = frame;
  const { values, step, length } = along;
  const at = (position: number) => left + (position / length) * (right - left);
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

/** The markup of the view; the box that asks for the full profile is the host's. */
export const PROFILE_HTML = `        ${guideButton("line-profile", true)}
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

export const PROFILE_STYLE = `
  .position { padding: 2px 8px 4px; }
  .position input { flex: 1; min-width: 0; margin: 0; }
  .position output { min-width: 17ch; font-variant-numeric: tabular-nums; }
`;

/** A profile as numbers, which the view draws without a session. */
export interface ProfileData {
  offsets: ArrayLike<number>;
  mean: ArrayLike<number>;
  deviation: ArrayLike<number>;
  /** Values along the line, `step` pixels apart, and the line's length. */
  along?: { values: ArrayLike<number>; step: number; length: number };
}

/** What the view needs of the page or the part that shows it. */
export interface ProfileHost {
  ask(header: Header): Promise<Reply>;
  /** The selected line, -1 for none. */
  selected(): number;
  /** The lines, six numbers each. */
  lines(): Float64Array;
  /** The end points of the selected line as it is shown. */
  ends(): number[];
  /** The layer that is shown, "" while there is no image. */
  layer(): string;
  /** A pending move of the selected line, or null. */
  move(): { start: number; end: number } | null;
  version(): number;
  generation(): number;
  /** Whether something else is shown in the view's place. */
  covered(): boolean;
  busy(): boolean;
  moveRefused(): boolean;
  report(error: unknown): void;
  countFetching(change: number): void;
  /** Draw where the cross-section lies, or nothing with null. */
  mark(ends: number[] | null): void;
  /** A person has moved the cross-section to this share of the line. */
  placed?(share: number): void;
  /** The box of the full profile has changed what the view needs of room. */
  resized?(): void;
}

export class ProfileView {
  private readonly canvas: HTMLCanvasElement;
  private readonly along: HTMLCanvasElement;
  private readonly full: HTMLInputElement;
  private values: ProfileValues = { ...PROFILE };
  /** How the plot across a line is drawn. */
  private look = { deviation: true, autofit: true };
  /** The values the axis across a line spans, kept while it does not fit. */
  private bounds: [number, number] | null = null;
  /** The position of the cross-section, as a share of the line's length. */
  private share = 0.5;
  private plot: Plot | null = null;
  private cross: Cross | null = null;
  private readonly crossSection: Latest<Wanted & Omit<Cross, "values">>;
  /** Counts the profiles asked for, so that a late answer is dropped. */
  private asked = 0;
  /** A handed over profile, which is shown instead of a session's. */
  private given = false;
  private readonly observer: ResizeObserver;

  constructor(
    private readonly find: <T extends HTMLElement>(name: string) => T,
    private readonly host: ProfileHost,
  ) {
    this.canvas = find("profile");
    this.along = find("along");
    this.full = find("full");
    this.crossSection = this.followCross();
    this.build();
    this.observer = new ResizeObserver(() => this.draw());
    this.observer.observe(this.canvas);
    this.observer.observe(this.along);
  }

  /** Whether the full profile is asked for. */
  get inFull(): boolean {
    return this.full.checked;
  }

  /** Ask for the full profile, or stop, as the box does. */
  setFull(full: boolean): void {
    this.full.checked = full;
    if (this.given) {
      return; // handed over numbers are all there is to show
    }
    this.lay(full);
    this.host.resized?.();
    void this.show();
  }

  /** Show the controls and the plot of the full profile, or hide them. */
  private lay(full: boolean): void {
    this.find("profile-values").hidden = !full;
    this.along.hidden = !full;
    this.find("position-row").hidden = !full;
  }

  /** Move the cross-section to a share of the line's length. */
  place(share: number): void {
    if (share === this.share) {
      return;
    }
    this.share = share;
    const position = this.find<HTMLInputElement>("position");
    position.value = String(Math.round(share * Number(position.max)));
    this.moved();
  }

  /** Draw the profile of the selected line across what is shown. */
  async show(): Promise<void> {
    if (this.given) {
      return;
    }
    const asked = ++this.asked;
    const line = this.host.selected();
    const layer = this.host.layer();
    this.showMark();
    if (this.host.covered()) {
      // nothing is asked for; another line's profile is not kept for later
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
    // a request names each position, so a very long line gets fewer of them
    const count = Math.floor(length / step + 1e-9) + 1;
    const spaced = count > MAX_ALONG ? length / (MAX_ALONG - 1) : step;
    this.host.countFetching(1);
    try {
      const [across, along] = await Promise.all([
        this.host.ask({ op: "profile", ...sampled, offsets, step }),
        full
          ? this.host.ask({
              op: "line_samples",
              ...sampled,
              positions: Array.from(
                { length: Math.min(count, MAX_ALONG) },
                (_, at) => at * spaced,
              ),
              offsets: [0],
            })
          : null,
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
        along: values && { values, step: spaced, length },
      };
      this.find("caption").textContent = `Line ${line} across ${layer}: mean and deviation`;
      Object.assign(this.canvas.dataset, {
        line,
        layer,
        offsets: offsets.join(),
        mean: mean.join(),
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
      this.clear(); // what is drawn belongs to another choice
      // a change that is under way has dropped the lines in the session
      if (!this.host.busy()) {
        this.host.report(error);
      }
    } finally {
      this.host.countFetching(-1);
      void this.crossSection.update();
    }
  }

  /** Draw a profile that is handed over, which no session samples. */
  give(data: ProfileData | null): void {
    if (data === null) {
      if (this.given) {
        this.given = false;
        this.full.parentElement!.hidden = false;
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
      along: along ? { ...along, values: Float64Array.from(along.values) } : null,
    };
    this.find("caption").textContent = "Across the line: mean and deviation";
    Object.assign(this.canvas.dataset, { offsets: offsets.join(), mean: mean.join() });
    // the controls of a session's profile have nothing to change
    this.lay(false);
    this.full.parentElement!.hidden = true;
    this.along.hidden = !along;
    if (along) {
      this.along.dataset.values = this.plot.along!.values.join();
    }
    this.draw();
  }

  /** Take the drawn profile away. */
  clear(): void {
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
  draw(): void {
    const plot = this.plot;
    // the cross-section of another line, or of other offsets, is not drawn
    const cross =
      plot !== null &&
      this.cross?.line === plot.line &&
      this.cross.values.length === plot.offsets.length
        ? this.cross
        : null;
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
    const stated = this.find("value-at");
    if (cross === null) {
      stated.textContent = "";
      delete this.canvas.dataset.cross;
      delete stated.dataset.value;
      return;
    }
    const value = cross.values[(cross.values.length - 1) / 2];
    stated.textContent = `at ${cross.position.toFixed(1)} px: ${Number(value.toPrecision(5))}`;
    stated.dataset.value = String(value);
    this.canvas.dataset.cross = cross.values.join();
  }

  /** Mark in the image where the cross-section of the selected line lies. */
  showMark(): void {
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
  dispose(): void {
    this.observer.disconnect();
    this.asked += 1;
  }

  /** The marks follow the pointer, the values as fast as they are answered. */
  private moved(): void {
    this.showMark();
    this.draw();
    void this.crossSection.update();
  }

  /** The offsets of the profile, the same number to either side. */
  private offsets(): number[] {
    const { range, per } = this.values;
    const side = Math.floor(range * per + 1e-9);
    return Array.from({ length: 2 * side + 1 }, (_, at) => (at - side) / per);
  }

  /** The fields of a request that samples the selected line as it is shown. */
  private sampled(): Header {
    const { interpolation } = this.values;
    const header: Header = { line: this.host.selected(), interpolation };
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
  private length(): number {
    const [x1, y1, x2, y2] = this.host.lines().subarray(6 * this.host.selected());
    const length = Math.hypot(x2 - x1, y2 - y1);
    // a move moves each end along the line, positive towards the second
    const move = this.host.move();
    return move !== null ? length + move.end - move.start : length;
  }

  private followCross(): Latest<Wanted & Omit<Cross, "values">> {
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
          offsets: this.offsets(),
        };
        const row = Array.from(this.host.lines().subarray(6 * line, 6 * line + 6));
        const basis = [this.host.version(), this.host.generation(), row];
        const key = JSON.stringify([...basis, header]);
        // while the slider is dragged, an answer for a place it has left shows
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
      busy: (change) => this.host.countFetching(change),
    });
  }

  /** Add the controls of the full profile. */
  private build(): void {
    const box = this.find("profile-values");
    const labels = { range: "range (px)", per: "per px", step: "every (px)" };
    for (const name of ["range", "per", "step"] as const) {
      const [least, most] = PROFILE_BOUNDS[name];
      const input = control(box, `profile-${name}`, labels[name], "number", (value) => {
        const held = Math.min(most, Math.max(least, Number(value)));
        this.values[name] = name === "per" ? Math.round(held) : held;
        show(input, this.values[name]);
        void this.show();
      });
      input.min = String(least);
      input.max = String(most);
      show(input, this.values[name]);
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
    for (const name of ["deviation", "autofit"] as const) {
      const label = name === "autofit" ? "auto fit" : name;
      const input = control(box, `profile-${name}`, label, "checkbox", (value) => {
        this.look = { ...this.look, [name]: value === true };
        fit.disabled = this.look.autofit;
        this.draw();
      });
      show(input, this.look[name]);
    }
    box.append(fit);

    this.full.addEventListener("change", () => this.setFull(this.full.checked));
    const position = this.find<HTMLInputElement>("position");
    position.addEventListener("input", () => {
      this.share = Number(position.value) / Number(position.max);
      this.moved();
      this.host.placed?.(this.share);
    });
  }
}
