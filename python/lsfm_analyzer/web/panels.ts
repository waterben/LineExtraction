/**
 * The panels of the analyzer on their own: the line table, the detector's
 * settings, the tools and the evaluation against ground truth. Like the views
 * of `parts.ts` each is bound to the `SessionLink` that the parts of one
 * session share.
 */

import { VALUES_STYLE, control, show } from "./controls";
import {
  FIRST_SLIDERS,
  PREPROCESSING,
  type Parameter,
  type Preprocessing,
  type Sliders,
  buildSliderRows,
  propertyItems,
  showParameters,
  showSliderValues,
  suggestedSliders,
} from "./detector";
import { EVALUATION_HTML, EVALUATION_STYLE, Evaluation } from "./evaluation";
import { sameNumbers } from "./geometry";
import { guideButton } from "./guides";
import type { Changed, SessionLink } from "./link";
import { Part } from "./parts";
import { RESULTS_STYLE, ToolResults } from "./results";
import { TABLE_HEAD_HTML, TABLE_STYLE, Table } from "./table";
import { type ToolInfo, fillTool, place, takeOver } from "./tools";
import type { Header, Reply } from "./transport";

/** The styles of a panel's forms. */
const FORM_STYLE = `
  .part { overflow: auto; }
  .body { padding: 8px 12px; }
  .body > * { margin: 0 0 8px; }
  fieldset { border: 1px solid #ddd; border-radius: 4px; padding: 4px 8px; min-width: 0; }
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
  details { border: 1px solid #ddd; border-radius: 4px; padding: 4px 8px; margin: 0 0 4px; }
  summary { cursor: pointer; }
  .buttons { display: flex; flex-wrap: wrap; gap: 6px; margin: 6px 0 2px; }
  .description { margin: 2px 0 6px; white-space: pre-line; color: #555; }
  .hint { color: #555; }
  .properties { display: grid; grid-template-columns: auto 1fr; }
  .properties { gap: 0 8px; margin: 4px 0; font-variant-numeric: tabular-nums; }
  .properties dt { color: #555; }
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

const TABLE_PART_STYLE = `
  :host { height: 300px; }
  .table { flex: 1; overflow: auto; min-height: 0; }
`;

/** The lines as a table, whose rows select them. */
export class TablePart extends Part {
  private readonly table: Table;

  constructor(element: HTMLElement) {
    super(
      element,
      TABLE_PART_STYLE + TABLE_STYLE,
      `${TABLE_HEAD_HTML}<div class="table" data-testid="table"></div>`,
    );
    this.table = new Table(this.find("table"));
    this.table.clicked = (line) => this.link?.select(line, true);
  }

  protected changed(what: Changed): void {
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
}

/** A part whose controls change the session, and that needs one. */
abstract class Panel extends Part {
  /** Whether a read of the session's state is due. */
  private due = false;
  /** Counts the reads, so that a late answer is dropped. */
  private asked = 0;

  /** Whether the panel can change the session. */
  protected get live(): boolean {
    return this.link?.live ?? false;
  }

  /** Read what the panel shows of the session, once for changes told together. */
  protected readSoon(): void {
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
  private async readNow(): Promise<void> {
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

  /** The requests that state what the panel shows. */
  protected abstract questions(): Header[];

  /** Show the answers, in the order of the questions. */
  protected abstract answered(replies: Reply[]): void;
}

const DETECTOR_STYLE = `
  :host { height: 560px; }
`;

const DETECTOR_HTML = `<div class="body">
  <button type="button" data-testid="detect">Detect</button>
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

/**
 * The preprocessing, the detector with its preset, profile and parameters. A
 * change detects again, and every part of the session shows the new lines.
 */
export class DetectorPart extends Panel {
  private built = "";
  private presets = "";
  private sliders: Sliders = { ...FIRST_SLIDERS };
  private suggested: Sliders | null = null;
  /** The image whose properties are stated, -1 for none. */
  private analyzed = -1;

  constructor(element: HTMLElement) {
    super(element, DETECTOR_STYLE + FORM_STYLE, DETECTOR_HTML);
    const preprocessing = this.find("preprocessing");
    for (const [name, step] of Object.entries(PREPROCESSING)) {
      const input = control(preprocessing, name, name, "number", (value) => {
        this.change({ op: "set_preprocessing", [name]: value });
      });
      input.step = String(step);
    }
    const detector = this.find<HTMLSelectElement>("detector");
    detector.addEventListener("change", () => {
      this.find<HTMLSelectElement>("preset").value = "";
      this.change({ op: "set_detector", detector: detector.value });
    });
    const preset = this.find<HTMLSelectElement>("preset");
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
      this.sliders = { ...(this.suggested ?? this.sliders) };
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

  protected changed(what: Changed): void {
    if (what === "status") {
      this.showStatus();
      this.holdControls();
    } else if (what === "image") {
      this.readSoon();
      void this.analyze();
    }
  }

  protected questions(): Header[] {
    return [{ op: "detector" }, { op: "preprocessing" }, { op: "parameters" }];
  }

  protected answered([detector, preprocessing, parameters]: Reply[]): void {
    const names = detector.header.detectors as string[];
    const select = this.find<HTMLSelectElement>("detector");
    select.replaceChildren(...names.map((name) => new Option(name)));
    select.value = String(detector.header.detector);
    const presets = detector.header.presets as string[];
    const preset = this.find<HTMLSelectElement>("preset");
    const offered = JSON.stringify([detector.header.detector, presets]);
    if (offered !== this.presets) {
      this.presets = offered;
      preset.replaceChildren(
        new Option("choose a preset", ""),
        ...presets.map((name) => new Option(name)),
      );
    }
    preset.dataset.offered = String(presets.length > 0);
    this.find("tune").dataset.offered = String(detector.header.profile === true);
    const values = preprocessing.header.preprocessing as Preprocessing;
    for (const name of Object.keys(PREPROCESSING) as (keyof Preprocessing)[]) {
      show(this.find(name), values[name]);
    }
    this.built = showParameters(
      this.find("parameters"),
      parameters.header.parameters as Parameter[],
      this.built,
      (name, value) => this.change({ op: "set_parameters", values: { [name]: value } }),
    );
    this.holdControls();
  }

  /**
   * Change the session's settings; the preset shown stays only where the change
   * is the preset.
   */
  private change(header: Header, preset = false): void {
    if (!this.live) {
      return;
    }
    if (!preset) {
      this.find<HTMLSelectElement>("preset").value = "";
    }
    this.find("error").textContent = "";
    void this.link!.change([header]);
  }

  private holdControls(): void {
    const live = this.live;
    const preset = this.find<HTMLSelectElement>("preset");
    preset.disabled = !live || preset.dataset.offered !== "true";
    this.find<HTMLFieldSetElement>("tune-controls").disabled =
      !live || this.find("tune").dataset.offered !== "true";
    this.find<HTMLButtonElement>("detect").disabled =
      !live || this.link?.image === null;
    this.find("detect").textContent = this.link?.busy() ? "Detecting..." : "Detect";
  }

  private showSliders(): void {
    showSliderValues((name) => this.find(name), this.sliders);
  }

  /** State the image's properties where the profile is open. */
  private async analyze(): Promise<void> {
    const link = this.link;
    const open = this.find<HTMLDetailsElement>("tune").open;
    if (!open || !link?.live || link.image === null || link.version === this.analyzed) {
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

  private showAnalysis(found: Header | null): void {
    this.suggested = found && suggestedSliders(found);
    this.find<HTMLButtonElement>("tune-auto").disabled = found === null;
    this.find("tune-properties").replaceChildren(...propertyItems(found));
  }

  override bind(link: SessionLink | null): void {
    if (link !== this.link) {
      this.analyzed = -1;
    }
    super.bind(link);
  }
}

const TOOLS_STYLE = `
  :host { height: 360px; }
  .tools fieldset { margin: 0 0 8px; }
`;

const TOOLS_HTML = `<div class="body">
  <div class="buttons">
    <button type="button" data-testid="undo">Undo</button>
    <span data-testid="steps"></span>
  </div>
  <div class="tools" data-testid="tools"></div>
</div>`;

/**
 * The forms of the session's tools, of all of them or of the named ones. A run
 * works on the selected line where the tool asks for it, and is a step that
 * **Undo** takes back.
 */
export class ToolsPart extends Panel {
  /** The names of the tools to show, null for all. */
  private names: string[] | null = null;
  private tools: ToolInfo[] = [];
  private boxes = new Map<string, { built: string; box: HTMLElement }>();
  /** What the tools show besides lines; its marks go to the views of the link. */
  private readonly results: ToolResults;
  /** The lines last seen, to tell others from the same ones read again. */
  private lines: Float64Array = new Float64Array();
  private running = 0;

  constructor(element: HTMLElement) {
    super(element, TOOLS_STYLE + FORM_STYLE + RESULTS_STYLE, TOOLS_HTML);
    this.results = new ToolResults(
      {
        ask: (header) => this.link!.ask(header),
        busy: (change) => {
          this.running += change;
          this.showStatus();
        },
        settled: () => this.live && this.link!.detected && !this.link!.busy(),
        selected: () => this.link?.selected ?? -1,
      },
      { show: (marks) => this.link?.setMarks(this, marks) },
    );
    this.find("undo").addEventListener("click", () => {
      void this.link?.apply({ op: "undo" });
    });
    this.holdControls();
  }

  override bind(link: SessionLink | null): void {
    if (link !== this.link) {
      this.forget();
    }
    super.bind(link);
  }

  /** Drop what was built and shown for the session before. */
  private forget(): void {
    this.results.offer([]);
    this.tools = [];
    this.boxes.clear();
    this.lines = new Float64Array();
    this.find("tools").replaceChildren();
  }

  /** Show only these tools, or with null all of them. */
  choose(names: string[] | null): void {
    this.names = names;
    this.showTools();
  }

  protected changed(what: Changed): void {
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

  protected override showStatus(): void {
    super.showStatus();
    if (this.running > 0) {
      this.root.host.setAttribute("data-busy", "true");
    }
  }

  protected questions(): Header[] {
    return [{ op: "tools" }, { op: "tool_results" }];
  }

  protected answered([tools, kept]: Reply[]): void {
    this.tools = tools.header.tools as ToolInfo[];
    this.showTools();
    this.results.read(kept);
  }

  private showTools(): void {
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
        if (old !== undefined) {
          takeOver(old.box, box);
        }
        return [tool.name, { built, box }];
      }),
    );
    this.results.offer(offered.map((tool) => tool.name));
    place(
      this.find("tools"),
      [...this.boxes.values()].map(({ box }) => box),
    );
    this.holdControls();
  }

  /** The tools of these names, in their order; unknown names are reported. */
  private named(names: string[]): ToolInfo[] {
    const known = new Map(this.tools.map((tool) => [tool.name, tool]));
    const unknown = names.filter((name) => !known.has(name));
    if (this.tools.length > 0 && unknown.length > 0) {
      this.report(new Error(`there is no tool ${unknown.join(", ")}`));
    }
    return names.flatMap((name) => known.get(name) ?? []);
  }

  private build(tool: ToolInfo): HTMLElement {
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
        // it changes no lines, so nothing waits for it
        this.results.follow(tool.name, values);
        return;
      }
      const selected = link.selected;
      void link.apply({ op: "run_tool", name: tool.name, values, selected });
    });
    box.append(this.results.area(tool.name));
    return box;
  }

  private holdControls(): void {
    const link = this.link;
    const ready = this.live && link!.detected && !link!.busy();
    for (const run of this.root.querySelectorAll<HTMLButtonElement>('[data-testid="run"]')) {
      run.disabled = !ready;
    }
    const steps = link?.steps.length ?? 0;
    this.find<HTMLButtonElement>("undo").disabled = !ready || steps === 0;
    this.find("steps").textContent = steps === 0 ? "" : `${steps} step(s)`;
  }
}

const EVALUATION_PART_STYLE = `
  :host { height: 560px; }
`;

/**
 * The ground truth of the session, the scores and the inspector. The truth
 * lines and the colors are drawn by the views of the lines of the same session.
 */
export class EvaluationPart extends Part {
  private evaluation: Evaluation | null = null;
  /** The link the evaluation was made for, and the lines it has seen. */
  private of: SessionLink | null = null;
  private lines: Float64Array = new Float64Array();
  private busyCount = 0;

  constructor(element: HTMLElement) {
    super(
      element,
      EVALUATION_PART_STYLE + FORM_STYLE + VALUES_STYLE + TABLE_STYLE + EVALUATION_STYLE,
      `<div class="body" data-testid="body"></div>`,
    );
  }

  override bind(link: SessionLink | null): void {
    if (link !== this.link) {
      this.drop();
    }
    super.bind(link);
  }

  override dispose(): void {
    this.drop();
    super.dispose();
  }

  protected override showStatus(): void {
    super.showStatus();
    if (this.busyCount > 0) {
      this.root.host.setAttribute("data-busy", "true");
    }
  }

  protected changed(what: Changed): void {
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
      evaluation.outdate(); // another view may have changed the ground truth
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
  private make(link: SessionLink): void {
    this.of = link;
    const box = this.renew();
    box.innerHTML = EVALUATION_HTML;
    this.lines = link.lines;
    // whether a reply is still that of the evaluation that is shown
    const current = () => box.parentNode !== null;
    const evaluation = new Evaluation({
      find: <T extends HTMLElement>(name: string) =>
        box.querySelector<T>(`[data-testid="${name}"]`)!,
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
        reveal: (x, y) => current() && link.reveal(x, y),
      },
      lines: () => link.lines,
      settled: () => link.detected && !link.busy(),
      selected: () => link.selected,
      select: (line) => current() && link.select(line, true),
    });
    this.evaluation = evaluation;
    link.picker = {
      pickable: (lines) => evaluation.pickable(lines),
      pick: (x, y, reach, nearest) => evaluation.pick(x, y, reach, nearest),
    };
    evaluation.open(true);
  }

  private drop(): void {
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
  private renew(): HTMLElement {
    const box = document.createElement("div");
    box.className = "body";
    box.dataset.testid = "body";
    this.find("body").replaceWith(box);
    return box;
  }
}
