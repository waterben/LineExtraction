/**
 * What the views of one session share: the data they show and the view state
 * that links them, which is the selected line, the layer shown and the position
 * of the cross-section. It reaches the session through a transport, or holds
 * numbers that are handed to it and has none.
 */

import { grayOf, sameGray, type Gray, type Overlay } from "./canvas";
import { sameNumbers, sameRow } from "./geometry";
import { ownNotice, type Header, type Reply, type Transport } from "./transport";
import type { Marks } from "./results";

/** What of the shared data or view state has changed. */
export type Changed =
  | "image"
  | "lines"
  | "selected"
  | "layer"
  | "position"
  | "mark"
  | "marks"
  | "overlay"
  | "reveal"
  | "status";

/** What a view that draws over the picture offers to the view of the lines. */
export interface Picker {
  /** The lines that a click can hit, those that are drawn. */
  pickable(lines: Float64Array): Float64Array;
  /**
   * Choose what a click at x, y hits, no farther than `nearest`.
   *
   * @returns Whether it chose something.
   */
  pick(x: number, y: number, reach: number, nearest: number): boolean;
}

/** What the host of the views is told, as a page's events carry it. */
export interface LinkListener {
  /** The lines of a detection are there. */
  detected?(count: number): void;
  /**
   * A person has selected a line, or -1 for none, or the lines have dropped or
   * moved the selected one. `values` are x1, y1, x2, y2 and the normal.
   */
  selected?(line: number, values: number[]): void;
}

export class SessionLink {
  /** The lines, six numbers each. */
  lines: Float64Array = new Float64Array();
  /** Whether the session holds lines. */
  detected = false;
  /** The prepared image, null while there is none. */
  image: Gray | null = null;
  /** Counts the images, to tell what belongs to which. */
  version = 0;
  /** Counts the detections and readings, after which layers are others. */
  generation = 0;
  /** The names of the layers of the chosen detector. */
  layers: string[] = [];
  /** The selected line, -1 for none. */
  selected = -1;
  /** The layer shown, "image" or one of `layers`. */
  layer = "image";
  /** Where the cross-section lies, as a share of the selected line's length. */
  position = 0.5;
  /** Where the cross-section lies in the image, as the profile's view has it. */
  mark: number[] | null = null;
  /** The names of the session's steps, the oldest first. */
  steps: string[] = [];
  /** What a view draws over the picture, such as ground truth; null for none. */
  overlay: Overlay | null = null;
  /** What the colors of the lines come from, or null where they have none. */
  coloredBy: string | null = null;
  /** The point that a view has asked to be brought into view. */
  revealed: [number, number] = [0, 0];
  picker: Picker | null = null;
  /** What tools draw over the picture, by the view that was told of it. */
  private readonly marked = new Map<object, Marks[]>();
  /** The message of the request that has failed, or "". */
  error = "";
  listener: LinkListener = {};
  private pending = 0;
  /** The changes that wait for one another, so that each reads the last one. */
  private queue: Promise<void> = Promise.resolve();
  private readonly views = new Set<(what: Changed) => void>();
  private pictures: { key: string; image: Promise<Gray> } | null = null;
  /** Whether a change that is told of is being read. */
  private syncing = false;
  /** The read that is due: whether it keeps the selection, and detects. */
  private due: { edited: boolean; detects: boolean } | null = null;
  /** The read a view asks for when it first binds. */
  private opened: Promise<void> | null = null;

  /**
   * @param transport - Reaches the session, or null for a link that only holds
   *   what `give` hands to it.
   */
  constructor(private readonly transport: Transport | null) {
    transport?.follow?.((notice) => {
      // a link that no view has read has nothing to bring up to date
      if (ownNotice(notice) && (this.views.size > 0 || this.opened !== null)) {
        this.sync(notice.edited === true);
      }
    });
  }

  /** Whether the views can change the session. */
  get live(): boolean {
    return this.transport !== null;
  }

  /** Hand over an image and lines, without a session. */
  give(image: Gray | null, lines: Float64Array): void {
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
  subscribe(view: (what: Changed) => void): () => void {
    this.views.add(view);
    return () => this.views.delete(view);
  }

  /** Send a request; a refused one throws the core's message. */
  async ask(header: Header, buffers?: readonly ArrayBuffer[]): Promise<Reply> {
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
  busy(): boolean {
    return this.pending > 0 || this.syncing;
  }

  /**
   * Read the session for the first view, and detect where it holds an image and
   * no lines; later views share what is there.
   */
  open(): Promise<void> {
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
  sync(edited: boolean, detects = false): void {
    this.due = {
      edited: edited && (this.due?.edited ?? true),
      detects: detects || (this.due?.detects ?? false),
    };
    if (!this.syncing) {
      void this.follow();
    }
  }

  /** Load an image file or the bytes of one, and detect. */
  load(data: ArrayBuffer): Promise<void> {
    return this.run(async () => {
      await this.ask({ op: "load_image" }, [data]);
      await this.read(false, true);
    });
  }

  detect(): Promise<void> {
    return this.queued(() => this.detectNow());
  }

  /**
   * Send the requests that change the session's settings, one after the other,
   * then read it and detect where the change has dropped the lines.
   */
  change(requests: Header[]): Promise<void> {
    return this.queued(async () => {
      try {
        for (const header of requests) {
          await this.ask(header);
        }
      } finally {
        // the controls state what the session holds, after a refusal too
        await this.read(false, true);
      }
    });
  }

  /** Send a request that changes lines, then read what has become of them. */
  apply(header: Header): Promise<void> {
    return this.queued(async () => {
      try {
        await this.ask(header);
      } finally {
        await this.read(true, false);
      }
    });
  }

  /** Draw something over the picture in every view of the lines. */
  setOverlay(overlay: Overlay | null): void {
    if (overlay !== null || this.overlay !== null) {
      this.overlay = overlay;
      this.tell("overlay");
    }
  }

  /** The marks of all tools, which the views of the lines draw. */
  get marks(): Marks[] {
    return [...this.marked.values()].flat();
  }

  /** Draw these marks in every view of the lines, in place of `from`'s last. */
  setMarks(from: object, marks: Marks[]): void {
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
  setColoredBy(from: string | null): void {
    if (from !== this.coloredBy) {
      this.coloredBy = from;
      this.tell("overlay");
    }
  }

  /** Ask every view of the lines to bring a point into view. */
  reveal(x: number, y: number): void {
    this.revealed = [x, y];
    this.tell("reveal");
  }

  /** Set the end points of a line, as a step of the session. */
  setLine(line: number, ends: number[]): Promise<void> {
    return this.run(async () => {
      const reply = await this.ask({ op: "set_line", line, endpoints: ends });
      this.take(new Float64Array(reply.buffers[0]), true);
      this.steps = (reply.header.steps ?? []) as string[];
      this.tell("lines");
    });
  }

  /**
   * Select a line, or none with -1.
   *
   * @param person - Whether a person did, of which the host is told.
   */
  select(line: number, person: boolean): void {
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
  show(layer: string): void {
    if (layer !== this.layer) {
      this.layer = layer;
      this.tell("layer");
    }
  }

  /** Move the cross-section along the selected line, from 0 to 1. */
  place(position: number): void {
    const held = Math.min(1, Math.max(0, position));
    if (held !== this.position) {
      this.position = held;
      this.tell("position");
    }
  }

  /** Mark where the cross-section lies, x1, y1, x2, y2, or nothing with null. */
  setMark(mark: number[] | null): void {
    if (mark?.join() !== this.mark?.join()) {
      this.mark = mark;
      this.tell("mark");
    }
  }

  /** The image or the layer that is shown, fetched once for all views. */
  async picture(): Promise<Gray | null> {
    const name = this.detected ? this.layer : "image";
    if (name === "image") {
      return this.image;
    }
    const key = `${this.version}:${this.generation}:${name}`;
    if (this.pictures?.key !== key) {
      const image = this.ask({ op: "layer_image", layer: name }).then((reply) =>
        grayOf(reply, 0),
      );
      this.pictures = { key, image };
      image.catch(() => (this.pictures = null)); // the caller reports it
    }
    return this.pictures.image;
  }

  private row(line: number): number[] {
    return line < 0 ? [] : Array.from(this.lines.subarray(6 * line, 6 * line + 6));
  }

  private tell(what: Changed): void {
    for (const view of this.views) {
      view(what);
    }
  }

  /** Do something that changes what is shown, and report its failure. */
  private async run(work: () => Promise<void>): Promise<void> {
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
  private queued(work: () => Promise<void>): Promise<void> {
    this.pending += 1;
    this.tell("status");
    const done = this.queue.then(() => this.run(work));
    this.queue = done.then(() => {
      this.pending -= 1;
      this.tell("status");
    });
    return this.queue;
  }

  private async follow(): Promise<void> {
    this.syncing = true;
    this.tell("status");
    while (this.due !== null) {
      const { edited, detects } = this.due;
      this.due = null;
      // a view that only follows never detects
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
  private async read(edited: boolean, detects: boolean): Promise<void> {
    const [layers, picture, found] = await Promise.all([
      this.ask({ op: "layers" }),
      // refused where no image is loaded, which is no error here
      this.transport!.request({ op: "prepared_image" }),
      this.ask({ op: "lines" }),
    ]);
    this.layers = (layers.header.layers as { name: string }[]).map((one) => one.name);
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
    this.steps = (found.header.steps ?? []) as string[];
    this.take(
      found.header.lines === null ? null : new Float64Array(found.buffers[0]),
      edited,
    );
    this.tell("image");
    if (detects && this.image !== null && !this.detected) {
      await this.detectNow();
    } else {
      this.tell("lines");
    }
  }

  private async detectNow(): Promise<void> {
    const reply = await this.ask({ op: "detect", layers: [] });
    if (reply.header.status === "superseded") {
      return; // a newer detection, of this view or another, takes its place
    }
    this.generation += 1;
    this.steps = [];
    this.take(new Float64Array(reply.buffers[0]), false);
    this.tell("lines");
    this.listener.detected?.(this.lines.length / 6);
  }

  /** Take other lines, and keep the selection where it still names its line. */
  private take(lines: Float64Array | null, edited: boolean): void {
    const next = lines ?? new Float64Array();
    const same = sameNumbers(next, this.lines);
    const kept = same || (edited && next.length === this.lines.length);
    const moved = !same && kept && this.selected >= 0 &&
      !sameRow(this.lines, next, this.selected);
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
}
