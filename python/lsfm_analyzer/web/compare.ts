/**
 * The tab `Compare` of the front end: several detectors on the session's image,
 * a search for a detector's best parameters, and the graph of the connected
 * lines over the image.
 *
 * A comparison and a search run in the session's host beside the requests. The
 * view starts one, asks for its progress until it has ended and can cancel it.
 */

import type { Header, Reply } from "./viewer";

/** Segments drawn over the lines, all in one ink. */
export interface Part {
  /** x1, y1, x2, y2 of each, in image pixels. */
  ends: Float32Array;
  ink: readonly [number, number, number];
  /** Half the width in screen pixels; a segment without length is a square. */
  halfWidth: number;
}

/** What the tab needs of the view it is part of. */
export interface Host {
  root: ShadowRoot;
  /** Send a request; a refused one throws the core's message. */
  ask(header: Header): Promise<Reply>;
  /** Send requests that change the settings, then show the session anew. */
  apply(requests: Header[]): Promise<void>;
  /** Draw parts over the image under a name, or with null take them away. */
  draw(name: string, parts: Part[] | null): void;
  /** Whether the lines shown are the session's, and nothing is about to change them. */
  settled(): boolean;
}

/** A parameter of the chosen detector, as far as the search needs it. */
export interface Searchable {
  name: string;
  type: "float" | "int" | "bool" | "str";
  value: number | boolean | string;
  description: string;
}

/** The scores of an entry: shares, or a text where JSON has no number. */
type Shares = Record<string, number | string>;

/** One detector's run in a comparison. */
interface Entry {
  detector: string;
  preset: string | null;
  count: number;
  length: number;
  seconds: number;
  evaluation: Shares | null;
  coverage: Shares | null;
  error: string | null;
}

/** One configuration of a search and what it scored. */
interface Trial {
  values: Record<string, number | boolean | string>;
  score: number | string;
  precision: number | string;
  recall: number | string;
  f1: number | string;
  lines: number | string;
}

/** What a search has found. */
interface Outcome {
  detector: string;
  failed: number;
  refused: string | null;
  baseline: Trial | null;
  trials: Trial[];
}

/** The job that runs, or the last one, as this view started it. */
interface Running {
  id: number;
  kind: "comparison" | "search";
  total: number;
  ended: boolean;
}

/** The colors of a comparison's entries, in turn, none near the lines' orange. */
const INKS: readonly (readonly [number, number, number])[] = [
  [0, 0.85, 1],
  [1, 0.2, 0.9],
  [0.2, 0.9, 0.3],
  [0.65, 0.35, 1],
  [0.35, 0.5, 1],
  [1, 0.3, 0.3],
];

/** The ink of the graph's nodes on one edge, and of those that join edges. */
const CHAIN_INK = [1, 1, 1] as const;
const JUNCTION_INK = [1, 0.1, 0.9] as const;
const CHAIN_NODES = ["Bend", "Corner"];

/** How long the view waits before it asks a running job for progress again. */
const POLL = 250;

const STYLE = `
<style>
  .app.comparing { grid-template-columns: minmax(0, 1fr) 420px; }
  .compare .detectors { max-height: 120px; overflow: auto; }
  .compare .detectors { display: grid; grid-template-columns: 1fr 1fr; }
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
  .compare th { border-bottom: 1px solid #ddd; }
  .compare td.text { text-align: left; overflow-wrap: anywhere; }
  .controls .compare table input[type="number"] { width: 56px; }
  .compare table button { font: inherit; }
  .compare .swatch { display: inline-block; width: 10px; margin: 0 3px; }
  .graph-legend i { display: inline-block; width: 8px; height: 8px; }
  .graph-legend i { border: 1px solid #222; margin: 0 4px 0 8px; }
</style>
`;

const PANEL = `
<fieldset>
  <legend>Detectors</legend>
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
    <button type="button" data-testid="compare-start">Compare</button>
    <button type="button" data-testid="compare-cancel" disabled>Cancel</button>
  </div>
</fieldset>
<progress data-testid="compare-progress" hidden></progress>
<div data-testid="compare-status"></div>
<div class="error" role="alert" data-testid="compare-error"></div>
<div class="scroll">
  <table data-testid="compare-results" hidden></table>
</div>
<p class="hint">
  F1 counts whole lines, cov. F1 the length they cover. Both need ground truth,
  which the Evaluate tab loads.
</p>
<fieldset>
  <legend>Parameter search</legend>
  <div>detector <b data-testid="search-detector"></b></div>
  <div class="scroll">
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
    <button type="button" data-testid="search-start">Search</button>
    <button type="button" data-testid="search-cancel" disabled>Cancel</button>
  </div>
</fieldset>
<progress data-testid="search-progress" hidden></progress>
<div data-testid="search-status"></div>
<div class="error" role="alert" data-testid="search-error"></div>
<div class="scroll">
  <table data-testid="search-results" hidden></table>
</div>
`;

/** A number of an answer, with as many decimals; a dash for none. */
function fixed(value: number | string | undefined, decimals: number): string {
  if (value === undefined) {
    return "\u2013";
  }
  return typeof value === "number" ? value.toFixed(decimals) : value;
}

/** A value of a parameter as a table states it. */
function stated(value: number | boolean | string): string {
  return typeof value === "number" && !Number.isInteger(value)
    ? String(Number(value.toPrecision(4)))
    : String(value);
}

/** A cell of a table with a text, or with an element. */
function cell(row: HTMLTableRowElement, content: string | Node): HTMLTableCellElement {
  const made = row.insertCell();
  made.append(content);
  return made;
}

/** A header row of a table. */
function head(table: HTMLTableElement, names: readonly string[]): void {
  const row = table.createTHead().insertRow();
  for (const name of names) {
    const made = document.createElement("th");
    made.textContent = name;
    row.append(made);
  }
}

/** A row of the search space: whether a parameter is searched, and its range. */
interface Ranged {
  parameter: Searchable;
  on: HTMLInputElement;
  inputs: Partial<Record<"low" | "high" | "step", HTMLInputElement>>;
}

/** The tab `Compare` of one view, and the switch of the line graph. */
export class Compare {
  private readonly panel: HTMLElement;
  private shown = false;
  private disposed = false;
  private detector = "";
  private parameters: Searchable[] = [];
  /** The detectors offered, as they were listed last. */
  private listed = "";
  /** The detector the search space is of, "" while there is none. */
  private spaceOf = "";
  private ranged: Ranged[] = [];
  private running: Running | null = null;
  private entries: Entry[] = [];
  private lines: Float32Array[] = [];
  /** The entries whose lines are drawn. */
  private readonly drawn = new Set<number>();
  /** Whether the comparison shown is of an image shown before. */
  private stale = false;
  private readonly graph: HTMLInputElement;
  private readonly legend: HTMLElement;
  /** Counts the times the lines have become others. */
  private stamp = 0;
  /** The stamp the graph is drawn or asked for, -1 for none. */
  private graphed = -1;

  constructor(private readonly host: Host) {
    const { root } = host;
    root.append(document.createRange().createContextualFragment(STYLE));
    const tabs = root.querySelector('[role="tablist"][aria-label="What to do"]')!;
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
    this.panel.id = "panel-compare";
    this.panel.setAttribute("aria-labelledby", "tab-compare");
    this.panel.dataset.testid = "panel-compare";
    this.panel.hidden = true;
    this.panel.innerHTML = PANEL;
    root.querySelector(".controls")!.append(this.panel);

    const display = root.querySelector('[data-testid="display"]')!;
    const label = document.createElement("label");
    label.className = "check";
    this.graph = document.createElement("input");
    this.graph.type = "checkbox";
    this.graph.dataset.testid = "show-graph";
    label.append(this.graph, " line graph");
    display.querySelector(".switches")!.append(label);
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

  /** The tab is opened or closed. */
  open(shown: boolean): void {
    this.shown = shown;
    this.host.root.querySelector(".app")!.classList.toggle("comparing", shown);
    if (shown) {
      void this.showSpace();
    }
  }

  /** The detectors of the session, the chosen one and its parameters. */
  offer(detectors: string[], chosen: string, parameters: Searchable[]): void {
    const names = JSON.stringify(detectors);
    if (names !== this.listed) {
      this.listed = names;
      this.find("compare-detectors").replaceChildren(
        ...detectors.map((name) => {
          const box = document.createElement("input");
          box.type = "checkbox";
          box.value = name;
          // the variants of a detector, which have a space, are left to the user
          box.checked = !name.includes(" ");
          const label = document.createElement("label");
          label.className = "check";
          label.append(box, name);
          return label;
        }),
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
  follow(): void {
    this.stamp += 1;
    this.host.draw("graph", null);
    this.legend.textContent = "";
  }

  /** Nothing that changes the lines is unanswered: draw what waited for that. */
  update(): void {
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
  imageChanged(): void {
    this.follow();
    if (this.entries.length > 0 || this.running !== null) {
      this.outdate();
    }
  }

  dispose(): void {
    this.disposed = true;
    if (this.running !== null && !this.running.ended) {
      this.host.ask({ op: "cancel_job" }).catch(() => {});
    }
  }

  private find<T extends HTMLElement>(name: string): T {
    return this.host.root.querySelector<T>(`[data-testid="${name}"]`)!;
  }

  private report(kind: "compare" | "search", error: unknown): void {
    this.find(`${kind}-error`).textContent =
      error instanceof Error ? error.message : String(error);
  }

  private async showGraph(stamp: number): Promise<void> {
    let reply: Reply;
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
    const types = reply.header.types as string[];
    const positions = new Float64Array(reply.buffers[0]);
    const links = new Float64Array(reply.buffers[1]);
    const chain: number[] = [];
    const junctions: number[] = [];
    types.forEach((type, node) => {
      if (type !== "Endpoint") {
        const [x, y] = [positions[2 * node], positions[2 * node + 1]];
        (CHAIN_NODES.includes(type) ? chain : junctions).push(x, y, x, y);
      }
    });
    this.host.draw("graph", [
      { ends: new Float32Array(links), ink: JUNCTION_INK, halfWidth: 0.75 },
      { ends: new Float32Array(chain), ink: CHAIN_INK, halfWidth: 3 },
      { ends: new Float32Array(junctions), ink: JUNCTION_INK, halfWidth: 4 },
    ]);
    const swatch = (color: string, text: string) => {
      const mark = document.createElement("i");
      mark.style.background = color;
      return [mark, text];
    };
    this.legend.replaceChildren(
      ...swatch("#fff", `${chain.length / 4} on one edge`),
      ...swatch("#ff1ae6", `${junctions.length / 4} between edges`),
    );
  }

  private tick(on: boolean): void {
    for (const box of this.find("compare-detectors").querySelectorAll("input")) {
      box.checked = on;
    }
  }

  private async compare(): Promise<void> {
    const boxes = this.find("compare-detectors").querySelectorAll("input");
    const preset = this.find<HTMLSelectElement>("compare-preset").value;
    const candidates = [...boxes]
      .filter((box) => box.checked)
      .map((box) => ({ detector: box.value, preset: preset === "" ? null : preset }));
    const repeats = Number(this.find<HTMLInputElement>("compare-repeats").value);
    this.find("compare-error").textContent = "";
    if (candidates.length === 0) {
      this.report("compare", "Choose at least one detector.");
      return;
    }
    await this.start("comparison", { op: "start_comparison", candidates, repeats });
  }

  private async search(): Promise<void> {
    this.find("search-error").textContent = "";
    const space: Record<string, Record<string, number>> = {};
    for (const { parameter, on, inputs } of this.ranged) {
      if (on.checked) {
        const range: Record<string, number> = {};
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
    const value = (name: string) => this.find<HTMLInputElement>(`search-${name}`).value;
    await this.start("search", {
      op: "start_search",
      space,
      strategy: value("strategy"),
      samples: Number(value("samples")),
      seed: Number(value("seed")),
      metric: value("metric"),
      measure: value("measure"),
      threshold: Number(value("threshold")),
    });
  }

  private async start(kind: Running["kind"], request: Header): Promise<void> {
    const short = kind === "search" ? "search" : "compare";
    this.holdStarts(true);
    let reply: Reply;
    try {
      reply = await this.host.ask(request);
    } catch (error) {
      this.holdStarts(false);
      this.report(short, error);
      return;
    }
    const job: Running = {
      id: reply.header.job as number,
      kind,
      total: reply.header.total as number,
      ended: false,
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
    this.find<HTMLButtonElement>(`${short}-cancel`).disabled = false;
    const progress = this.find<HTMLProgressElement>(`${short}-progress`);
    progress.max = job.total;
    progress.value = 0;
    progress.hidden = false;
    this.find(`${short}-status`).textContent = `0 of ${job.total}`;
    await this.poll(job);
  }

  /** Ask for the progress of a job until it has ended. */
  private async poll(job: Running): Promise<void> {
    const short = job.kind === "search" ? "search" : "compare";
    const status = this.find(`${short}-status`);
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
      this.report(short, error);
    }
    job.ended = true;
    this.find<HTMLButtonElement>(`${short}-cancel`).disabled = true;
    this.find(`${short}-progress`).hidden = true;
    this.holdStarts(false);
  }

  /** Show what an answer about a job holds. */
  private take(job: Running, reply: Reply): void {
    const header = reply.header;
    const short = job.kind === "search" ? "search" : "compare";
    const done = header.done as number;
    const state = String(header.state);
    this.find<HTMLProgressElement>(`${short}-progress`).value = done;
    let text = `${done} of ${job.total}`;
    if (state !== "running") {
      text = state === "cancelled" ? `Cancelled after ${text}.` : `Ran ${text}.`;
    }
    if (header.current_image === false) {
      this.outdate();
      text += " Of an image shown before.";
    }
    if (state === "failed") {
      this.report(short, header.failure);
    }
    if (job.kind === "comparison") {
      const entries = header.entries as Entry[];
      const first = header.first as number;
      reply.buffers.forEach((buffer, at) => {
        const rows = new Float64Array(buffer);
        const ends = new Float32Array((rows.length / 6) * 4);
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
      const found = header.result as Outcome | null;
      if (state === "running") {
        text += `, best ${fixed(header.best as number, 3)}`;
      }
      if (found !== null) {
        if (found.failed > 0) {
          text += ` ${found.failed} refused: ${found.refused}`;
        }
        this.showTrials(found);
      }
    }
    this.find(`${short}-status`).textContent = text;
  }

  private async cancel(): Promise<void> {
    try {
      await this.host.ask({ op: "cancel_job" });
    } catch (error) {
      this.report(this.running?.kind === "search" ? "search" : "compare", error);
    }
  }

  /** One job runs at a time, so none can be started beside it. */
  private holdStarts(held: boolean): void {
    this.find<HTMLButtonElement>("compare-start").disabled = held;
    this.find<HTMLButtonElement>("search-start").disabled = held;
  }

  private outdate(): void {
    if (!this.stale) {
      this.stale = true;
      this.drawn.clear();
      this.showEntries();
      if (this.entries.length > 0) {
        this.find("compare-status").textContent = "Of an image shown before.";
      }
    }
  }

  private showEntries(): void {
    const table = this.find<HTMLTableElement>("compare-results");
    table.hidden = this.entries.length === 0;
    table.replaceChildren();
    head(table, ["detector", "lines", "ms", "F1", "cov. F1", ""]);
    const body = table.createTBody();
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
      const [red, green, blue] = INKS[at % INKS.length].map((share) => 255 * share);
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
      const share = (scores: Shares | null) =>
        scores === null
          ? "no ground truth"
          : `precision ${fixed(scores.precision, 3)}, recall ${fixed(scores.recall, 3)}`;
      row.title =
        `length ${length} px\nwhole lines: ${share(entry.evaluation)}` +
        `\ncovered length: ${share(entry.coverage)}`;
      cell(row, String(entry.count));
      cell(row, fixed(1000 * entry.seconds, 1));
      cell(row, fixed(entry.evaluation?.f1, 3));
      cell(row, fixed(entry.coverage?.f1, 3));
      const use = document.createElement("button");
      use.type = "button";
      use.textContent = "Use";
      use.title = "choose this detector and preset";
      use.addEventListener("click", () => {
        const requests: Header[] = [{ op: "set_detector", detector: entry.detector }];
        if (entry.preset !== null) {
          requests.push({ op: "apply_preset", preset: entry.preset });
        }
        void this.host.apply(requests);
      });
      cell(row, use);
    });
    this.drawEntries();
  }

  private drawEntries(): void {
    const parts = [...this.drawn].map((at) => ({
      ends: this.lines[at],
      ink: INKS[at % INKS.length],
      halfWidth: 1,
    }));
    this.host.draw("comparison", parts.length === 0 ? null : parts);
  }

  private showTrials(found: Outcome): void {
    const table = this.find<HTMLTableElement>("search-results");
    table.hidden = false;
    table.replaceChildren();
    head(table, ["values", "P", "R", "F1", "lines", ""]);
    const body = table.createTBody();
    const add = (trial: Trial, label: string, id: string) => {
      const row = body.insertRow();
      row.dataset.testid = id;
      const values = Object.entries(trial.values)
        .map(([name, value]) => `${name} ${stated(value)}`)
        .join(", ");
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
          { op: "set_parameters", values: trial.values },
        ]);
      });
      cell(row, apply);
    });
  }

  /** List the chosen detector's parameters with their default ranges. */
  private async showSpace(): Promise<void> {
    const detector = this.detector;
    if (detector === "" || detector === this.spaceOf) {
      return;
    }
    this.spaceOf = detector;
    // the ranges of the detector before must not be searched under this one's name
    const table = this.find<HTMLTableElement>("search-space");
    table.replaceChildren();
    this.ranged = [];
    let reply: Reply;
    let parameters: Reply;
    try {
      [reply, parameters] = await Promise.all([
        this.host.ask({ op: "search_space" }),
        this.host.ask({ op: "parameters" }),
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
    this.parameters = parameters.header.parameters as Searchable[];
    const space = (reply.header.space ?? {}) as Record<
      string,
      Record<"low" | "high" | "step", number | null>
    >;
    head(table, ["parameter", "low", "high", "step"]);
    const body = table.createTBody();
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
      const inputs: Ranged["inputs"] = {};
      for (const end of ["low", "high", "step"] as const) {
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
}
