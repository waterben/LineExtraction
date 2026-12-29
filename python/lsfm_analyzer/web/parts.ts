/**
 * The views of the analyzer on their own: the lines over the picture, and the
 * quality surface and the profile of the selected one. Each is bound to the `SessionLink` that
 * views of one session share, or is handed numbers.
 */

import { ARROWS, Canvas, PICK_DISTANCE, type Gray } from "./canvas";
import { VALUES_STYLE } from "./controls";
import { STAGE, THEME_STYLE } from "./theme";
import { distanceSquared, nearestLine } from "./geometry";
import { GUIDE_STYLE, closeGuide, installGuides } from "./guides";
import { SessionLink, type Changed } from "./link";
import {
  PROFILE_HTML,
  PROFILE_STYLE,
  ProfileView,
  type ProfileData,
} from "./profile";
import { SURFACE_HTML, SURFACE_STYLE, SurfaceView, type Surface } from "./surface";
import { MarksLayer } from "./results";

/** The styles of every view on its own. */
export const PART_STYLE = `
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

const LINES_STYLE = `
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

const SURFACE_PART_STYLE = `
  :host { height: 320px; }
`;

const PROFILE_PART_STYLE = `
  :host { height: 240px; }
  :host([full]) { height: 420px; }
  figure canvas { width: 100%; flex: 1 1 0; }
  .full { display: flex; gap: 4px; align-items: center; padding: 0 8px; }
  .full input { margin: 0; }
  .position input { flex: 1; min-width: 0; margin: 0; }
`;

/** A surface as numbers, which `lsfm-surface` draws without a session. */
export interface SurfaceData {
  /** Rows of rotations, columns of shifts, as many of each. */
  values: ArrayLike<number>;
  /** Shifts and rotations run from minus to plus these. */
  shift: number;
  rotation: number;
  /** At the line as it is, and at the best position. */
  value?: number;
  bestShift?: number;
  bestRotation?: number;
  bestValue?: number;
}

/** An image and lines, which `lsfm-lines` shows without a session. */
export interface LinesData {
  image: Gray;
  /** Six numbers each: x1, y1, x2, y2 and the normal. */
  lines: ArrayLike<number>;
}

/** A view that is built in the shadow root of an element. */
export abstract class Part {
  protected readonly root: ShadowRoot;
  protected link: SessionLink | null = null;
  private stop: () => void = () => {};

  constructor(element: HTMLElement, style: string, html: string) {
    this.root = element.shadowRoot ?? element.attachShadow({ mode: "open" });
    installGuides(this.root);
    this.root.innerHTML = `<style>${PART_STYLE}${GUIDE_STYLE}${style}</style>
      <div class="part">${html}<div class="error" role="alert" data-testid="error"></div></div>`;
  }

  /** Show what a link holds, or nothing with null. */
  bind(link: SessionLink | null): void {
    if (link === this.link) {
      return;
    }
    this.stop();
    this.link = link;
    this.stop = link?.subscribe((what) => this.changed(what)) ?? (() => {});
    for (const what of [
      "image",
      "lines",
      "layer",
      "selected",
      "position",
      "mark",
      "overlay",
      "marks",
      "status",
    ] as const) {
      this.changed(what);
    }
    if (link?.live) {
      void link.open();
    }
  }

  /** Whether the view shows numbers that were handed to it. */
  get local(): boolean {
    return this.link !== null && !this.link.live;
  }

  /** Stop showing and give back what the browser holds for the view. */
  dispose(): void {
    closeGuide(this.root);
    this.bind(null);
  }

  protected find<T extends HTMLElement>(name: string): T {
    return this.root.querySelector<T>(`[data-testid="${name}"]`)!;
  }

  protected report(error: unknown): void {
    this.find("error").textContent =
      error instanceof Error ? error.message : String(error);
  }

  protected showStatus(): void {
    const link = this.link;
    this.find("error").textContent = link?.error ?? "";
    this.root.host.setAttribute("data-busy", String(link?.busy() ?? false));
  }

  protected abstract changed(what: Changed): void;
}

/** The image or a layer with the lines, which a person selects and drags. */
export class LinesPart extends Part {
  private readonly canvas: Canvas;
  private readonly marks: MarksLayer;
  /** What the canvas shows, "" while it is to be drawn anew. */
  private drawn = "";
  private version = -1;
  /** Whether arrows are drawn, and what they were fetched for. */
  private arrows = false;
  private arrowsOf = "";

  constructor(element: HTMLElement) {
    super(
      element,
      LINES_STYLE,
      `<div class="stage">
        <canvas data-testid="canvas"></canvas>
        <label class="choose" data-testid="choose">
          Choose an image or drop one here.
          <input type="file" accept="image/*" aria-label="Image" data-testid="file">
        </label>
      </div>`,
    );
    this.canvas = new Canvas(this.find("canvas"));
    const marks = new MarksLayer(this.root.querySelector<HTMLElement>(".stage")!);
    this.marks = marks;
    this.canvas.drawn = (...view) => marks.place(...view);
    this.canvas.clicked = (x, y, reach, grabbed) => this.pick(x, y, reach, grabbed);
    this.canvas.grabbable = () => this.grabbable();
    this.canvas.dragged = (line, ends) => this.drag(line, ends);
    const file = this.find<HTMLInputElement>("file");
    file.addEventListener("change", () => {
      const chosen = file.files?.[0];
      file.value = "";
      void this.load(chosen);
    });
    const stage = this.root.querySelector<HTMLElement>(".stage")!;
    stage.addEventListener("dragover", (event) => event.preventDefault());
    stage.addEventListener("drop", (event) => {
      event.preventDefault();
      void this.load(event.dataTransfer?.files[0]);
    });
  }

  /** Show the prepared image, "image", or a layer, in every view of the link. */
  show(layer: string): void {
    this.link?.show(layer);
  }

  /** Draw gradient arrows over the image, or stop. */
  drawArrows(wanted: boolean): void {
    this.arrows = wanted;
    void this.showArrows();
  }

  override bind(link: SessionLink | null): void {
    if (link !== this.link) {
      // another link counts its images and layers from the start again
      this.drawn = "";
      this.version = -1;
      this.arrowsOf = "";
    }
    super.bind(link);
  }

  override dispose(): void {
    super.dispose();
    this.canvas.dispose();
  }

  protected changed(what: Changed): void {
    const link = this.link;
    if (what === "status") {
      this.showStatus();
    } else if (what === "lines") {
      this.canvas.setLines(link?.lines ?? new Float64Array());
      this.canvas.select(link?.selected ?? -1);
      this.find("canvas").dataset.count = String((link?.lines.length ?? 0) / 6);
      this.draw(); // the canvas has dropped what it knew of each line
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
      this.canvas.reveal(...link!.revealed);
    } else if (what === "image" || what === "layer") {
      void this.showPicture();
      void this.showArrows();
    }
    const empty = (link?.image ?? null) === null;
    this.find("choose").hidden = !empty || !(link?.live ?? false);
  }

  /** Draw over the picture what another view of the link asks for. */
  private draw(): void {
    this.canvas.setOverlay(this.link?.overlay ?? null);
    this.canvas.coloredBy(this.link?.coloredBy ?? null);
  }

  private async load(file: File | undefined): Promise<void> {
    if (file !== undefined && this.link?.live) {
      this.canvas.loaded();
      await this.link.load(await file.arrayBuffer());
    }
  }

  /** Bring the canvas to the picture that is shown. */
  private async showPicture(): Promise<void> {
    const link = this.link;
    if (link === null) {
      return;
    }
    const wanted = () =>
      `${link.version}:${link.generation}:${link.detected ? link.layer : "image"}`;
    const key = wanted();
    if (this.drawn === key) {
      return;
    }
    const name = link.detected ? link.layer : "image";
    try {
      const picture = await link.picture();
      // another one may have been chosen meanwhile
      if (picture === null || this.link !== link || wanted() !== key) {
        return;
      }
      if (link.version !== this.version) {
        this.version = link.version;
        this.canvas.loaded(); // another image is fitted
      }
      this.canvas.setImage(picture, name);
      this.drawn = key;
      this.canvas.redraw();
    } catch (error) {
      this.report(error);
    }
  }

  private async showArrows(): Promise<void> {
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
  private reveal(): void {
    const line = this.link?.selected ?? -1;
    this.canvas.select(line);
    if (line >= 0) {
      const [x1, y1, x2, y2] = this.link!.lines.subarray(6 * line, 6 * line + 4);
      this.canvas.reveal((x1 + x2) / 2, (y1 + y2) / 2);
    }
  }

  private pick(x: number, y: number, reach: number, grabbed: boolean): void {
    const link = this.link;
    if (link === null) {
      return;
    }
    const lines = link.picker?.pickable(link.lines) ?? link.lines;
    const line = nearestLine(lines, x, y, reach);
    const away = (index: number) =>
      Math.sqrt(distanceSquared(lines, 6 * index, x, y));
    // a truth line can be chosen too; where it alone is hit, the line stays
    const nearest = line < 0 ? Infinity : away(line) + reach / 2;
    if (link.picker?.pick(x, y, reach, nearest) && line < 0) {
      return;
    }
    // a click on the selected line, or on its handle, changes nothing
    if (grabbed) {
      if (line < 0 || away(link.selected) <= away(line) + reach / PICK_DISTANCE) {
        return;
      }
    }
    link.select(line, true);
  }

  private grabbable(): number[] | null {
    const link = this.link;
    if (!link?.live || link.busy() || link.selected < 0) {
      return null;
    }
    const own = 6 * link.selected;
    return Array.from(link.lines.subarray(own, own + 4));
  }

  private drag(line: number, ends: number[]): void {
    if (this.grabbable() === null || line !== this.link!.selected) {
      this.canvas.place(null);
      return;
    }
    this.canvas.place(ends);
    // the line goes back where it is if the session refuses the points
    void this.link!.setLine(line, ends).then(() => this.canvas.place(null));
  }
}

/** The quality surface of the selected line, which a person turns. */
export class SurfacePart extends Part {
  private readonly surface: SurfaceView;
  private fetching = 0;
  private given: SurfaceData | null = null;

  constructor(element: HTMLElement) {
    super(
      element,
      SURFACE_PART_STYLE + VALUES_STYLE + SURFACE_STYLE,
      `<figure>${SURFACE_HTML}</figure>`,
    );
    this.surface = new SurfaceView((name) => this.find(name), {
      ask: (header) => this.link!.ask(header),
      selected: () => this.link?.selected ?? -1,
      lines: () => this.link?.lines ?? new Float64Array(),
      move: () => null,
      version: () => this.link?.version ?? 0,
      generation: () => this.link?.generation ?? 0,
      open: () => this.link?.live ?? false,
      busy: () => this.link?.busy() ?? false,
      moveRefused: () => false,
      report: (error) => this.report(error),
      clearError: () => (this.find("error").textContent = ""),
      countFetching: (change) => {
        this.fetching += change;
        this.showStatus();
      },
    });
    this.surface.show();
  }

  /** Draw a surface that is handed over, which no session computes. */
  give(data: SurfaceData | null): void {
    if (data === null && this.given === null) {
      return;
    }
    this.given = data;
    this.surface.give(data === null ? null : asSurface(data));
    if (data === null) {
      this.surface.show();
    }
  }

  protected override showStatus(): void {
    super.showStatus();
    if (this.fetching > 0) {
      this.root.host.setAttribute("data-busy", "true");
    }
  }

  protected changed(what: Changed): void {
    if (what === "status") {
      this.showStatus();
    } else if (this.given === null) {
      if (what === "image") {
        this.surface.forget();
      }
      this.surface.show();
    }
  }
}

/** A surface of numbers as the view draws it; marks without a value are left out. */
function asSurface(data: SurfaceData): Surface {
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
    bestValue: data.bestValue ?? NaN,
  };
}

/**
 * The profile of the selected line, in full with the values along it and a
 * cross-section whose place the view of the lines marks.
 */
export class ProfilePart extends Part {
  private readonly profile: ProfileView;
  private fetching = 0;
  private given: ProfileData | null = null;
  /** Whether the profile is to be sampled anew once the changes are told. */
  private due = false;

  constructor(element: HTMLElement) {
    super(
      element,
      PROFILE_PART_STYLE + VALUES_STYLE + PROFILE_STYLE,
      `<figure>
        <label class="full">
          <input type="checkbox" data-testid="full"> full profile
        </label>
        ${PROFILE_HTML}</figure>`,
    );
    this.profile = new ProfileView((name) => this.find(name), {
      ask: (header) => this.link!.ask(header),
      selected: () => this.link?.selected ?? -1,
      lines: () => this.link?.lines ?? new Float64Array(),
      ends: () => {
        const own = 6 * this.link!.selected;
        return Array.from(this.link!.lines.subarray(own, own + 4));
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
      placed: (share) => this.link?.place(share),
    });
  }

  override bind(link: SessionLink | null): void {
    if (link !== this.link) {
      this.link?.setMark(null);
    }
    super.bind(link);
  }

  override dispose(): void {
    super.dispose();
    this.profile.dispose();
  }

  /** Show the values along the line and the cross-section too, or stop. */
  drawFull(wanted: boolean): void {
    if (wanted !== this.profile.inFull) {
      this.profile.setFull(wanted);
    }
  }

  /** Draw a profile that is handed over, which no session samples. */
  give(data: ProfileData | null): void {
    this.given = data;
    this.profile.give(data);
  }

  protected override showStatus(): void {
    super.showStatus();
    if (this.fetching > 0 || this.due) {
      this.root.host.setAttribute("data-busy", "true");
    }
  }

  protected changed(what: Changed): void {
    if (what === "status") {
      this.showStatus();
    } else if (what === "position") {
      this.profile.place(this.link?.position ?? 0.5);
    } else if (what !== "mark" && this.given === null && !this.due) {
      // one request for the changes that are told one after the other
      this.due = true;
      queueMicrotask(() => {
        this.due = false;
        void this.profile.show();
        this.showStatus();
      });
    }
  }

  private layer(): string {
    const link = this.link;
    if (link === null || link.image === null) {
      return "";
    }
    return link.detected ? link.layer : "image";
  }
}
