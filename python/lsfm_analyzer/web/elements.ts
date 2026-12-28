/**
 * The parts on their own as a page and a notebook use them: the elements
 * `<lsfm-session>`, the views `<lsfm-lines>`, `<lsfm-surface>` and
 * `<lsfm-profile>`, the panels `<lsfm-table>`, `<lsfm-detector>`,
 * `<lsfm-tools>` and `<lsfm-evaluation>`, and the rendering of a widget that
 * shows one part.
 *
 * The views inside one `<lsfm-session url="ws://.../ws?token=...">` share its
 * session and view state. A view also takes numbers in its `data` property,
 * and needs no session then. The session element sends the events
 * `lsfm-detect`, with the `count` of lines, and `lsfm-select`, with the line's
 * `index` and its numbers as `line`, or the index -1 alone.
 */

import type { Gray, Overlay } from "./canvas";
import { SessionLink, type LinkListener } from "./link";
import {
  LinesPart,
  ProfilePart,
  SurfacePart,
  type LinesData,
  type Part,
  type SurfaceData,
} from "./parts";
import { DetectorPart, EvaluationPart, TablePart, ToolsPart } from "./panels";
import type { ProfileData } from "./profile";
import {
  bytesOf,
  webSocketTransport,
  widgetTransport,
  type Binary,
  type ClosableTransport,
  type Header,
  type Model,
  type Reply,
} from "./transport";
import type { Marks } from "./results";

/** Send an event that leaves shadow roots. */
function emit(from: HTMLElement, name: string, detail: object): void {
  from.dispatchEvent(new CustomEvent(name, { detail, bubbles: true, composed: true }));
}

/** Tell a page of a link's detections and selections by events. */
function told(element: HTMLElement): LinkListener {
  return {
    detected: (count) => emit(element, "lsfm-detect", { count }),
    selected: (index, line) =>
      emit(element, "lsfm-select", index < 0 ? { index } : { index, line }),
  };
}

/** Make a property that was set before the element was defined its own. */
function upgrade(element: HTMLElement, name: string): void {
  if (Object.prototype.hasOwnProperty.call(element, name)) {
    const early = (element as unknown as Record<string, unknown>)[name];
    delete (element as unknown as Record<string, unknown>)[name];
    (element as unknown as Record<string, unknown>)[name] = early;
  }
}

/** Define the elements, `<lsfm-session>` first so that views find it upgraded. */
export function registerElements(): void {
  if (typeof customElements === "undefined" || customElements.get("lsfm-session")) {
    return;
  }

  class SessionElement extends HTMLElement {
    static readonly observedAttributes = ["url"];
    #url: string | null = null;
    private link: SessionLink | null = null;
    private transport: ClosableTransport | null = null;
    private readonly watchers = new Set<(link: SessionLink | null) => void>();

    constructor() {
      super();
      this.attachShadow({ mode: "open" }).innerHTML =
        "<style>:host { display: contents; }</style><slot></slot>";
    }

    get url(): string | null {
      return this.getAttribute("url");
    }

    set url(value: string | null) {
      if (value === null) {
        this.removeAttribute("url");
      } else {
        this.setAttribute("url", value);
      }
    }

    /** The selected line, -1 for none. */
    get selected(): number {
      return this.link?.selected ?? -1;
    }

    /** The lines, six numbers each: x1, y1, x2, y2 and the normal. */
    get lines(): Float64Array {
      return this.link?.lines.slice() ?? new Float64Array();
    }

    /** Load an image file or its bytes, and detect. */
    async load(data: Blob | ArrayBuffer): Promise<void> {
      const bytes = data instanceof Blob ? await data.arrayBuffer() : data;
      await this.bound().load(bytes);
    }

    detect(): Promise<void> {
      return this.bound().detect();
    }

    /**
     * Send a request to the session and read what it has changed. A change that
     * drops the lines is followed by `detect()`.
     */
    async request(header: Header, buffers?: readonly ArrayBuffer[]): Promise<Reply> {
      const link = this.bound();
      try {
        return await link.ask(header, buffers);
      } finally {
        link.sync(false);
      }
    }

    /** Select a line, or none with -1. */
    select(line: number): void {
      this.link?.select(line, false);
    }

    /** Call `watcher` with the link now and whenever it is another one. */
    watch(watcher: (link: SessionLink | null) => void): () => void {
      this.watchers.add(watcher);
      watcher(this.link);
      return () => this.watchers.delete(watcher);
    }

    connectedCallback(): void {
      upgrade(this, "url");
      this.update();
    }

    disconnectedCallback(): void {
      this.update();
    }

    attributeChangedCallback(): void {
      this.update();
    }

    private bound(): SessionLink {
      if (this.link === null) {
        throw new Error("the lsfm-session element has no url");
      }
      return this.link;
    }

    /** Connect to the server at the element's address, if it is in a page. */
    private update(): void {
      const url = this.isConnected ? this.getAttribute("url") : null;
      if (url === this.#url) {
        return;
      }
      this.#url = url;
      this.transport?.close();
      this.transport = null;
      this.link = null;
      if (url !== null) {
        try {
          this.transport = webSocketTransport(url);
        } catch (error) {
          this.transport = {
            request: () => Promise.reject(error),
            close: () => {},
          };
        }
        this.link = new SessionLink(this.transport);
        this.link.listener = told(this);
      }
      for (const watcher of this.watchers) {
        watcher(this.link);
      }
    }
  }

  /**
   * An element that shows one view: of the session around it, or of the numbers
   * in its `data` property.
   */
  abstract class ViewElement<P extends Part, D> extends HTMLElement {
    protected view: P | null = null;
    #data: D | null = null;
    private stop: () => void = () => {};

    protected abstract make(): P;
    /** Hand the numbers in `data` to the view, or with null take them back. */
    protected abstract give(part: P, data: D | null): void;

    get data(): D | null {
      return this.#data;
    }

    set data(value: D | null) {
      this.#data = value;
      if (this.view !== null) {
        this.connect();
      }
    }

    connectedCallback(): void {
      upgrade(this, "data");
      this.view ??= this.make();
      this.connect();
    }

    disconnectedCallback(): void {
      // an element that was only moved is connected again and keeps its view
      if (!this.isConnected) {
        this.stop();
        this.stop = () => {};
        this.view?.dispose();
        this.view = null;
      }
    }

    /** Bind the view to the data, or to the session around the element. */
    protected connect(): void {
      const part = this.view!;
      this.stop();
      this.stop = () => {};
      if (this.#data !== null) {
        this.give(part, this.#data);
        return;
      }
      this.give(part, null);
      const session = this.closest<HTMLElement & SessionElement>("lsfm-session");
      if (session !== null) {
        this.stop = session.watch((link) => this.bound(part, link));
      }
    }

    protected bound(part: P, link: SessionLink | null): void {
      part.bind(link);
    }
  }

  class LinesElement extends ViewElement<LinesPart, LinesData> {
    static readonly observedAttributes = ["layer", "arrows"];

    protected make(): LinesPart {
      return new LinesPart(this);
    }

    protected give(part: LinesPart, data: LinesData | null): void {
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

    protected override bound(part: LinesPart, link: SessionLink | null): void {
      part.bind(link);
      this.apply();
    }

    attributeChangedCallback(): void {
      this.apply();
    }

    private apply(): void {
      this.view?.drawArrows(this.hasAttribute("arrows"));
      this.view?.show(this.getAttribute("layer") ?? "image");
    }
  }

  class SurfaceElement extends ViewElement<SurfacePart, SurfaceData> {
    protected make(): SurfacePart {
      return new SurfacePart(this);
    }

    protected give(part: SurfacePart, data: SurfaceData | null): void {
      part.give(data);
      if (data !== null) {
        part.bind(null);
      }
    }
  }

  class ProfileElement extends ViewElement<ProfilePart, ProfileData> {
    static readonly observedAttributes = ["full"];

    protected make(): ProfilePart {
      return new ProfilePart(this);
    }

    protected give(part: ProfilePart, data: ProfileData | null): void {
      if (data !== null) {
        part.bind(null);
      }
      part.drawFull(this.hasAttribute("full"));
      part.give(data);
    }

    attributeChangedCallback(): void {
      this.view?.drawFull(this.hasAttribute("full"));
    }
  }

  class TableElement extends ViewElement<TablePart, { lines: ArrayLike<number> }> {
    protected make(): TablePart {
      return new TablePart(this);
    }

    protected give(part: TablePart, data: { lines: ArrayLike<number> } | null): void {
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

  /** A panel that changes a session, and so takes no numbers. */
  abstract class PanelElement<P extends Part> extends ViewElement<P, never> {
    protected give(): void {}
  }

  class DetectorElement extends PanelElement<DetectorPart> {
    protected make(): DetectorPart {
      return new DetectorPart(this);
    }
  }

  class ToolsElement extends PanelElement<ToolsPart> {
    static readonly observedAttributes = ["tools"];

    protected make(): ToolsPart {
      return new ToolsPart(this);
    }

    protected override bound(part: ToolsPart, link: SessionLink | null): void {
      this.apply();
      part.bind(link);
    }

    attributeChangedCallback(): void {
      this.apply();
    }

    private apply(): void {
      const named = this.getAttribute("tools");
      this.view?.choose(named === null ? null : toolNames(named));
    }
  }

  class EvaluationElement extends PanelElement<EvaluationPart> {
    protected make(): EvaluationPart {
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
}

/** The names of tools that are written with commas between them. */
function toolNames(text: string): string[] {
  return text
    .split(",")
    .map((name) => name.trim())
    .filter((name) => name !== "");
}

/** An overlay as the widget holds it, or null for none. */
function asOverlay(held: Record<string, unknown>): Overlay | null {
  if (held.truth === undefined) {
    return null;
  }
  const bytes = (value: unknown) =>
    value === null ? null : new Uint8Array(bytesOf(value as Binary));
  return {
    truth: new Float32Array(bytesOf(held.truth as Binary)),
    missed: bytes(held.missed),
    unmatched: bytes(held.unmatched),
    chosen: held.chosen as Overlay["chosen"],
    alone: held.alone === true,
  };
}

/** Tell a widget what an evaluation draws over the picture, for its followers. */
function shareOverlay(model: Model, link: SessionLink): void {
  const overlay = link.overlay;
  model.set(
    "overlay",
    overlay === null ? {} : { ...overlay, coloredBy: link.coloredBy },
  );
  model.save_changes();
}

/** Tell a widget what the tools of its panel draw, for its followers. */
function shareMarks(model: Model, link: SessionLink): void {
  const items = link.marks.map(({ color, points, segments, labels }) => ({
    color,
    points,
    segments,
    labels,
  }));
  model.set("marks", items.length === 0 ? {} : { items });
  model.save_changes();
}

/** The marks as the widget holds them. */
function asMarks(held: Record<string, unknown>): Marks[] {
  const items = (held.items ?? []) as Record<string, unknown>[];
  return items.map((one) => ({
    type: "marks",
    title: "",
    color: String(one.color),
    points: floats(one.points as Binary),
    segments: floats(one.segments as Binary),
    labels: one.labels as Marks["labels"],
  }));
}

/** A value of a widget that holds bytes, as floats. */
function floats(buffer: Binary): Float64Array {
  return new Float64Array(bytesOf(buffer));
}

/** A profile of numbers as the widget holds them. */
function asProfile(data: Record<string, unknown>): ProfileData {
  const along = data.along as { values: Binary; step: number; length: number } | undefined;
  return {
    offsets: floats(data.offsets as Binary),
    mean: floats(data.mean as Binary),
    deviation: floats(data.deviation as Binary),
    along: along && { ...along, values: floats(along.values) },
  };
}

/** Keep a profile's view in full as the widget says; returns what stops that. */
function linkFull(model: Model, part: ProfilePart): () => void {
  const full = () => part.drawFull(model.get("full") === true);
  model.on("change:full", full);
  full();
  return () => model.off("change:full", full);
}

/**
 * Show one view of a widget: of its session in the kernel, or of the numbers it
 * holds.
 *
 * @returns What removes the view again.
 */
export function renderPart({ model, el }: { model: Model; el: HTMLElement }): () => void {
  const box = document.createElement("div");
  box.style.height = `${Number(model.get("height"))}px`;
  el.append(box);
  const kinds = {
    lines: LinesPart,
    surface: SurfacePart,
    profile: ProfilePart,
    table: TablePart,
    detector: DetectorPart,
    tools: ToolsPart,
    evaluation: EvaluationPart,
  };
  const part: Part = new kinds[model.get("_part") as keyof typeof kinds](box);
  const given = () => (model.get("data") ?? {}) as Record<string, unknown>;
  const remove: (() => void)[] = [() => box.remove(), () => part.dispose()];

  if (Object.keys(given()).length > 0) {
    const give = () => {
      const data = given();
      if (part instanceof SurfacePart) {
        part.give({ ...(data as unknown as SurfaceData), values: floats(data.values as Binary) });
        return;
      }
      if (part instanceof ProfilePart) {
        part.give(asProfile(data));
        return;
      }
      const link = new SessionLink(null);
      link.listener = { selected: (line) => select(line) };
      const image = data.image as
        | { pixels: Binary; width: number; height: number }
        | undefined;
      const gray: Gray | null =
        image === undefined
          ? null
          : {
              pixels: new Uint8Array(bytesOf(image.pixels)),
              width: image.width,
              height: image.height,
            };
      link.give(gray, floats(data.lines as Binary));
      link.select(Number(model.get("selected")), false);
      (part as LinesPart | TablePart).bind(link);
      current = link;
    };
    let current: SessionLink | null = null;
    const select = (line: number) => {
      model.set("selected", line);
      model.save_changes();
    };
    const follow = () => current?.select(Number(model.get("selected")), false);
    give();
    if (part instanceof ProfilePart) {
      remove.push(linkFull(model, part));
    }
    model.on("change:data", give);
    model.on("change:selected", follow);
    remove.push(
      () => model.off("change:data", give),
      () => model.off("change:selected", follow),
    );
  } else {
    const transport = widgetTransport(model);
    const link = new SessionLink(transport);
    link.listener = {
      selected: (line) => {
        model.set("selected", line);
        model.save_changes();
      },
    };
    // the lines are read after the widget's selection is known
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
    const follow = () => link.select(Number(model.get("selected")), false);
    const layer = () => link.show(String(model.get("layer")));
    const reload = (content: Header) => {
      if (content.refresh === true) {
        link.sync(false, true);
      } else if ("changed" in content && !transport.sent(content.changed)) {
        link.sync(content.edited === true);
      }
    };
    model.on("change:selected", follow);
    model.on("change:layer", layer);
    model.on("msg:custom", reload);
    if (part instanceof ToolsPart) {
      const chosen = () => {
        const names = (model.get("tools") ?? []) as string[];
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
      // what an evaluation in another widget draws over the picture
      const overlay = () => {
        const held = (model.get("overlay") ?? {}) as Record<string, unknown>;
        link.setOverlay(asOverlay(held));
        link.setColoredBy((held.coloredBy as string | null) ?? null);
      };
      model.on("change:overlay", overlay);
      overlay();
      remove.push(() => model.off("change:overlay", overlay));
      // what the tools of a panel in another widget draw over the picture
      const marks = () => {
        const held = (model.get("marks") ?? {}) as Record<string, unknown>;
        link.setMarks(model, asMarks(held));
      };
      model.on("change:marks", marks);
      marks();
      remove.push(() => model.off("change:marks", marks));
      // where the profile's view of another widget has its cross-section
      const mark = () => {
        const ends = (model.get("mark") ?? []) as number[];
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
      () => model.off("change:selected", follow),
      () => model.off("change:layer", layer),
      () => model.off("msg:custom", reload),
      () => transport.close(),
    );
  }
  return () => remove.reverse().forEach((step) => step());
}
