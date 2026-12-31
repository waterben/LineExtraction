/**
 * What the lines are measured to be against the ground truth of the session:
 * the scores, the inspector's matches and the comparison with before a change.
 * The page shows it in its tab `Evaluate`, and `lsfm-evaluation` on its own.
 */

import type { Canvas } from "./canvas";
import { control, save, show } from "./controls";
import { distanceSquared, sameNumbers } from "./geometry";
import { guideButton } from "./guides";
import { Latest, type Wanted } from "./latest";
import { Rows } from "./table";
import { textOf, type Header, type Reply } from "./transport";

export interface Workbench {
  find<T extends HTMLElement>(name: string): T;
  /** Send a request; a refused one throws the core's message. */
  ask(header: Header, buffers?: readonly ArrayBuffer[]): Promise<Reply>;
  report(error: unknown): void;
  clearError(): void;
  /** Count a request that is unanswered, with 1, and -1 once it is. */
  busy(change: number): void;
  canvas: Pick<Canvas, "setOverlay" | "coloredBy" | "reveal">;
  /** The lines that are shown. */
  lines(): Float64Array;
  /** Whether they are the session's, and nothing is about to change them. */
  settled(): boolean;
  /** The selected line, or -1. */
  selected(): number;
  /** Select a line and bring it into view. */
  select(line: number): void;
}

/** The checks of the inspector's matching, with where they start. */
const CHECKS = {
  distance: { label: "distance (px)", start: 1.5, unit: " px" },
  angle: { label: "angle (\u00b0)", start: 4, unit: "\u00b0" },
  error: { label: "error (px)", start: 1, unit: " px" },
} as const;

type CheckName = keyof typeof CHECKS;

const CHECK_NAMES = Object.keys(CHECKS) as CheckName[];

/** The values of the checks; null leaves one out. */
type Checks = Record<CheckName, number | null>;

/** The inspector's matches, in the order of the truth lines. */
interface Matches {
  checks: Checks;
  /** The truth line and the line of each match. */
  pairs: Int32Array;
  /** Error, angle, length difference and both end distances of each match. */
  values: Float64Array;
  /** The lines the page showed, whose rows the pairs name. */
  lines: Float64Array;
  /** The line of each match as the session had it, one row of six each. */
  matched: Float64Array;
}

/** A truth line and a line compared, matched or not. */
interface Pair {
  truth: number;
  line: number;
  values: Float64Array;
}

/** The values of a comparison, as the elements that state them are named. */
const PAIR_VALUES = {
  error: "error",
  angle: "angle (\u00b0)",
  length: "length difference",
  start: "start distance",
  end: "end distance",
};

/** The scores of an evaluation, as the session states them, and the partners. */
interface Scores {
  header: Header;
  threshold: number;
  /** The truth line of each line, or -1. */
  lineTruth: Int32Array;
  /** The line of each truth line, or -1. */
  truthLine: Int32Array;
}

/** The scores that are shares, and those that are counts, with their labels. */
const SHARES = { precision: "precision", recall: "recall", f1: "F1", sap: "sAP" };
const COUNTS = {
  true_positives: "true positives",
  false_positives: "false positives",
  false_negatives: "false negatives",
  truth_count: "truth lines",
};

/** The ground truth of the session, as far as the page shows it. */
interface Truth {
  /** The image names of the file, in its order. */
  images: string[];
  /** The chosen one, or null while none is. */
  image: string | null;
  /** x1, y1, x2, y2 of each line of the chosen image, or null without one. */
  rows: Float64Array | null;
}

/** The largest ground truth file the library reads. */
const MAX_TRUTH_BYTES = 32 * 1024 * 1024;

/** The values of normalized coordinates, as the library starts with them. */
const NORMALIZED = {
  image_width: 16384,
  image_height: 16384,
  reduced_scale: 16,
  offset: 0.5,
};

/**
 * The tab `Evaluate`: the ground truth of the session and what the lines are
 * measured to be against it. It asks for nothing while the tab is closed.
 */
export class Evaluation {
  private shown = false;
  private truth: Truth = { images: [], image: null, rows: null };
  /** Counts the times the session may have been changed by another host. */
  private reads = 0;
  /** The count of `reads` at which the ground truth shown was stated. */
  private readAt = 0;
  private normalized = { ...NORMALIZED };
  private readonly held: Latest<Wanted>;
  /** Counts the times the lines or the ground truth have become others. */
  private stamp = 0;
  private threshold = 5;
  private scores: Scores | null = null;
  /** The threshold a person has asked for scores with, while they are due. */
  private scoresWanted: number | null = null;
  /**
   * Whether a person has asked for scores, or for matches, of these lines and
   * this ground truth, refused or not: another value then measures again.
   */
  private scoresAsked = false;
  private matchesAsked = false;
  private readonly scored: Latest<Wanted>;
  private readonly checked = {} as Record<
    CheckName,
    { on: HTMLInputElement; value: HTMLInputElement }
  >;
  private matches: Matches | null = null;
  /** The matches of the lines as they were before, where those are kept. */
  private before: Matches | null = null;
  /** The changes of the errors, and the two sets they were worked out from. */
  private gained: { before: Matches; matches: Matches; values: number[] } | null =
    null;
  /** The checks a person has asked for matches with, while they are due. */
  private matchWanted: Checks | null = null;
  private readonly matched: Latest<Wanted>;
  /** What was measured last, whose pairs color the lines. */
  private last: "scores" | "matches" = "scores";
  /** The chosen truth line, or -1. */
  private chosen = -1;
  private pair: Pair | null = null;
  private readonly compared: Latest<Wanted & { truth: number; line: number }>;
  private truthList!: Rows;
  private matchList!: Rows;
  private oldList!: Rows;
  private newList!: Rows;

  constructor(private readonly bench: Workbench) {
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

  /** The tab is opened or closed. */
  open(shown: boolean): void {
    this.shown = shown;
    this.draw();
    this.update();
  }

  /** What is known of the ground truth may not be the session's any more. */
  outdate(): void {
    this.reads += 1;
  }

  /** Ask for what is shown here and is not known. */
  update(): void {
    void this.held.update();
    void this.scored.update();
    void this.matched.update();
    void this.compared.update();
  }

  selectionChanged(): void {
    this.showPair();
    void this.compared.update();
  }

  /** The lines a click in the image can hit: those that are drawn. */
  pickable(lines: Float64Array): Float64Array {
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
  pick(x: number, y: number, reach: number, nearest: number): boolean {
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
  follow(other: boolean): void {
    if (other) {
      this.forget();
    }
    this.draw(); // the canvas has dropped what it knew of each line
  }

  /** Enable what can measure now. */
  holdControls(): void {
    for (const name of ["evaluate", "match"]) {
      this.bench.find<HTMLButtonElement>(name).disabled = !this.measurable();
    }
  }

  private measurable(): boolean {
    const known = this.readAt === this.reads && this.truth.rows !== null;
    return known && this.bench.settled();
  }

  /**
   * Drop what was measured. While comparing, the matches are kept as those
   * before, and matching is due again with their checks.
   */
  private forget(): void {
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

  private alone(): boolean {
    const only = this.bench.find<HTMLInputElement>("alone").checked;
    return this.shown && only && this.chosen >= 0;
  }

  /** Choose a truth line, or none with -1. */
  private choose(truth: number): void {
    this.chosen = truth;
    this.showChosen();
    this.draw();
    void this.compared.update();
  }

  /** The matches of the chosen truth line: from which to before which. */
  private range(truth: number): [number, number] {
    const pairs = this.matches?.pairs ?? new Int32Array();
    // the matches are in the order of the truth lines
    const first = (wanted: number) => {
      let [low, high] = [0, pairs.length / 2];
      while (low < high) {
        const middle = (low + high) >> 1;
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
  private partners(): number[] {
    if (this.chosen < 0) {
      return [];
    }
    // the partners the colors and the legend speak of
    if (this.matches !== null && this.last === "matches") {
      const [from, to] = this.range(this.chosen);
      return Array.from(
        { length: to - from },
        (_, at) => this.matches!.pairs[2 * (from + at) + 1],
      );
    }
    const line = this.scores?.truthLine[this.chosen] ?? -1;
    return line < 0 ? [] : [line];
  }

  private followTruth(): Latest<Wanted> {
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
        this.update(); // what waited for the ground truth is due now
      },
      clear: () => {},
      fail: (error) => this.bench.report(error),
      busy: (change) => this.bench.busy(change),
    });
  }

  private buildScores(): void {
    const { find } = this.bench;
    const box = find("threshold-value");
    const input = control(box, "threshold", "match threshold (px)", "number", (value) => {
      this.threshold = Number(value);
      show(input, this.threshold);
      if (this.scoresAsked) {
        this.evaluate();
      }
    });
    input.step = "any";
    show(input, this.threshold);
    find("evaluate").addEventListener("click", () => this.evaluate());
    find("scores").replaceChildren(
      ...Object.entries({ ...SHARES, ...COUNTS }).flatMap(([name, label]) => {
        const term = document.createElement("dt");
        term.textContent = label;
        const value = document.createElement("dd");
        value.dataset.testid = `score-${name}`;
        return [term, value];
      }),
    );
  }

  private buildInspector(): void {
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
        show(value, entered);
        this.matchAgain();
      });
      value.step = "any";
      show(value, start);
      on.addEventListener("change", () => {
        value.disabled = !on.checked;
        this.matchAgain();
      });
      box.append(row);
      this.checked[name] = { on, value };
    }
    find("match").addEventListener("click", () => this.match());
    find("alone").addEventListener("change", () => this.draw());
    const fixed = (values: ArrayLike<number>, digits: number) =>
      Array.from(values, (value) => value.toFixed(digits));
    this.truthList = new Rows(
      find("truth-list"),
      "truth-row",
      ["#", "x1", "y1", "x2", "y2", "length", "angle", "matches"],
      (at) => {
        const [x1, y1, x2, y2] = this.truth.rows!.subarray(4 * at, 4 * at + 4);
        const angle = (Math.atan2(y2 - y1, x2 - x1) * 180) / Math.PI;
        const [from, to] = this.range(at);
        const count = this.matches === null ? "\u2013" : String(to - from);
        const length = Math.hypot(x2 - x1, y2 - y1);
        return [String(at), ...fixed([x1, y1, x2, y2, length, angle], 1), count];
      },
      (at) => {
        this.choose(at);
        const [x1, y1, x2, y2] = this.truth.rows!.subarray(4 * at, 4 * at + 4);
        this.bench.canvas.reveal((x1 + x2) / 2, (y1 + y2) / 2);
      },
    );
    this.matchList = new Rows(
      find("match-list"),
      "match-row",
      ["line", "error", "angle", "length", "start", "end"],
      (at) => {
        const match = this.range(this.chosen)[0] + at;
        const { pairs, values } = this.matches!;
        const line = String(pairs[2 * match + 1]);
        return [line, ...fixed(values.subarray(5 * match, 5 * match + 5), 2)];
      },
      (at) => {
        const match = this.range(this.chosen)[0] + at;
        this.bench.select(this.matches!.pairs[2 * match + 1]);
      },
    );
    find("pair").replaceChildren(
      ...Object.entries(PAIR_VALUES).flatMap(([name, label]) => {
        const term = document.createElement("dt");
        term.textContent = label;
        const value = document.createElement("dd");
        value.dataset.testid = `pair-${name}`;
        return [term, value];
      }),
    );
  }

  private comparing(): boolean {
    return this.bench.find<HTMLInputElement>("compare").checked;
  }

  private buildComparison(): void {
    const { find } = this.bench;
    const compare = find<HTMLInputElement>("compare");
    compare.addEventListener("change", () => {
      if (!compare.checked) {
        this.before = null;
      }
      this.showComparison();
    });
    const titles = ["truth", "line", "error", "angle", "length", "start", "end"];
    const cells = (matches: Matches, at: number) => [
      String(matches.pairs[2 * at]),
      String(matches.pairs[2 * at + 1]),
      ...Array.from(matches.values.subarray(5 * at, 5 * at + 5), (value) =>
        value.toFixed(2),
      ),
    ];
    this.oldList = new Rows(
      find("old-list"),
      "old-row",
      titles,
      (at) => cells(this.before!, at),
      // the line may have another number by now
      (at) => this.choose(this.before!.pairs[2 * at]),
    );
    this.newList = new Rows(
      find("new-list"),
      "new-row",
      [...titles, "gain %"],
      (at) => {
        const gain = this.gains()?.[at];
        const stated =
          gain === undefined ? "" : Number.isFinite(gain) ? gain.toFixed(1) : "\u2013";
        return [...cells(this.matches!, at), stated];
      },
      (at) => {
        const [truth, line] = this.matches!.pairs.subarray(2 * at, 2 * at + 2);
        this.choose(truth);
        this.bench.select(line);
      },
    );
    find("save-latex").addEventListener("click", () => void this.saveLatex());
  }

  /** Save the two sets of matches as the session writes them. */
  private async saveLatex(): Promise<void> {
    const { before, matches } = this;
    if (before === null || matches === null) {
      return;
    }
    try {
      const buffers = [before, matches].flatMap((set) => [
        set.values.slice().buffer as ArrayBuffer,
        set.matched.slice().buffer as ArrayBuffer,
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
  private gains(): number[] | null {
    const { before, matches } = this;
    if (before === null || matches?.pairs.length !== before.pairs.length) {
      return null;
    }
    // every row in view asks, so they are worked out once for two sets
    if (this.gained?.before !== before || this.gained.matches !== matches) {
      const values = Array.from({ length: matches.pairs.length / 2 }, (_, at) => {
        const [old, now] = [before.values[5 * at], matches.values[5 * at]];
        return ((old - now) / old) * 100;
      });
      this.gained = { before, matches, values };
    }
    return this.gained.values;
  }

  private showComparison(): void {
    const { find } = this.bench;
    const { before, matches } = this;
    find("comparison").hidden = !this.comparing();
    this.oldList.show((before?.pairs.length ?? 0) / 2);
    this.newList.show((matches?.pairs.length ?? 0) / 2);
    find<HTMLButtonElement>("save-latex").disabled =
      before === null || matches === null;
    find("comparison-note").textContent =
      before === null
        ? "Match, then change the lines: what matched before is kept here."
        : matches !== null && this.gains() === null
          ? "The two sets differ in size, so no percentage is given."
          : "";
  }

  /** The checks as the controls state them. */
  private checks(): Checks {
    return Object.fromEntries(
      CHECK_NAMES.map((name) => {
        const { on, value } = this.checked[name];
        return [name, on.checked ? Number(value.dataset.value) : null];
      }),
    ) as Checks;
  }

  private match(): void {
    this.bench.clearError();
    this.matches = null;
    this.matchWanted = this.checks();
    this.matchesAsked = true;
    this.last = "matches";
    this.matched.forget(); // what has been refused is asked for again
    this.showResults();
    this.showChosen();
    this.draw();
    this.update();
  }

  /** Match again with other checks, where matches have been asked for. */
  private matchAgain(): void {
    if (this.matchesAsked) {
      this.match();
    }
  }

  private followMatches(): Latest<Wanted> {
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
          checks: this.matchWanted!,
          pairs: new Int32Array(buffers[0]),
          values: new Float64Array(buffers[1]),
          lines: this.bench.lines(),
          matched: new Float64Array(buffers[2]),
        };
        this.last = "matches";
        this.showResults();
        this.showChosen();
        this.draw();
      },
      clear: () => {},
      fail: (error) => {
        this.matchWanted = null;
        this.bench.report(error);
      },
      busy: (change) => this.bench.busy(change),
    });
  }

  private followPair(): Latest<Wanted & { truth: number; line: number }> {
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
      busy: (change) => this.bench.busy(change),
    });
  }

  /** State the matches, and which truth line is chosen. */
  private showChosen(): void {
    const { find } = this.bench;
    const count = (this.truth.rows?.length ?? 0) / 4;
    this.truthList.show(count, this.chosen);
    const [from, to] = this.chosen < 0 ? [0, 0] : this.range(this.chosen);
    this.matchList.show(to - from);
    find("match-count").textContent =
      this.matches === null ? "" : `${this.matches.pairs.length / 2} matches`;
    find("matched-caption").textContent =
      this.chosen < 0
        ? "Choose a truth line in the list or in the image."
        : `Matches of truth line ${this.chosen}`;
    this.showPair();
    this.showComparison();
  }

  private showPair(): void {
    const { find } = this.bench;
    const line = this.bench.selected();
    const pair = this.pair;
    const current = pair !== null && pair.truth === this.chosen && pair.line === line;
    find("pair").hidden = !current;
    find("pair-caption").textContent = current
      ? `Truth line ${pair.truth} and line ${pair.line}`
      : "Choose a truth line and a line to compare them.";
    if (current) {
      Object.keys(PAIR_VALUES).forEach((name, at) => {
        find(`pair-${name}`).textContent = pair.values[at].toFixed(3);
      });
    }
  }

  private evaluate(): void {
    this.bench.clearError();
    this.scores = null;
    this.scoresWanted = this.threshold;
    this.scoresAsked = true;
    this.last = "scores";
    this.scored.forget(); // what has been refused is asked for again
    this.showResults();
    this.draw();
    this.update();
  }

  private followScores(): Latest<Wanted> {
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
          truthLine: new Int32Array(buffers[1]),
        };
        this.last = "scores";
        this.showResults();
        this.showChosen();
        this.draw();
      },
      clear: () => {},
      fail: (error) => {
        this.scoresWanted = null;
        this.bench.report(error);
      },
      busy: (change) => this.bench.busy(change),
    });
  }

  /** State the scores and what the colors in the image mean. */
  private showResults(): void {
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
  private colors() {
    const { last, scores, matches } = this;
    if (last === "scores" && scores !== null) {
      const truthLine = scores.truthLine;
      return {
        from: last,
        missed: Uint8Array.from(truthLine, (line) => (line < 0 ? 1 : 0)),
        unmatched: Uint8Array.from(scores.lineTruth, (truth) => (truth < 0 ? 1 : 0)),
        legend:
          "Colors: the pairs of the scores, one to one, " +
          `within ${scores.threshold} px mean distance of the end points.`,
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
        (name) => `${name} ${matches.checks[name]}${CHECKS[name].unit}`,
      );
      return {
        from: last,
        missed,
        unmatched,
        legend: `Colors: the inspector's matches, within ${set.join(", ")}.`,
      };
    }
    return null;
  }

  private buildTruth(): void {
    const { find } = this.bench;
    const normalized = find<HTMLInputElement>("truth-normalized");
    const values = find("truth-normalized-values");
    normalized.addEventListener("change", () => (values.hidden = !normalized.checked));
    for (const name of Object.keys(NORMALIZED) as (keyof typeof NORMALIZED)[]) {
      const input = control(values, `truth-${name}`, name, "number", (value) => {
        this.normalized[name] = Number(value);
        show(input, this.normalized[name]);
      });
      input.step = "any";
      show(input, this.normalized[name]);
    }
    const file = find<HTMLInputElement>("truth-file");
    file.addEventListener("change", () => {
      const chosen = file.files?.[0];
      file.value = ""; // the same file can be chosen again
      if (chosen !== undefined) {
        void this.load(chosen);
      }
    });
    const image = find<HTMLSelectElement>("truth-image");
    image.addEventListener("change", () => {
      const name = this.truth.images[Number(image.value)];
      if (image.value !== "" && name !== undefined) {
        void this.change({ op: "select_ground_truth", name });
      }
    });
    find("truth-clear").addEventListener("click", () => {
      void this.change({ op: "clear_ground_truth" });
    });
  }

  private async load(file: File): Promise<void> {
    // a server closes the connection on a message far larger than this
    if (file.size > MAX_TRUTH_BYTES) {
      this.bench.clearError();
      const most = `${MAX_TRUTH_BYTES / 1024 / 1024} MiB`;
      this.bench.report(
        new Error(`the ground truth file is larger than ${most}, the most that is read`),
      );
      return;
    }
    const header: Header = { op: "load_ground_truth" };
    if (this.bench.find<HTMLInputElement>("truth-normalized").checked) {
      header.normalized = { ...this.normalized };
    }
    await this.change(header, file);
  }

  /** Change the session's ground truth and show what it is then. */
  private async change(header: Header, file?: File): Promise<void> {
    this.bench.clearError();
    this.bench.busy(1);
    try {
      const buffers = file === undefined ? [] : [await file.arrayBuffer()];
      this.take(await this.bench.ask(header, buffers));
    } catch (error) {
      this.bench.report(error);
      this.showTruth(); // the choice is still the one in use
    } finally {
      this.bench.busy(-1);
      this.update();
    }
  }

  /** Show the ground truth that an answer about it states. */
  private take({ header, buffers }: Reply): void {
    this.readAt = this.reads;
    const truth: Truth = {
      images: header.images as string[],
      image: header.image as string | null,
      rows: header.truth_count === null ? null : new Float64Array(buffers[0]),
    };
    if (!sameTruth(truth, this.truth)) {
      this.truth = truth;
      this.chosen = -1;
      // matches of other truth lines are nothing to compare with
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
  private showTruth(): void {
    const { find } = this.bench;
    const { images, image, rows } = this.truth;
    const select = find<HTMLSelectElement>("truth-image");
    // a file without names has the one name ""
    const options = images.map(
      (name, at) => new Option(name === "" ? "(no name)" : name, String(at)),
    );
    if (image === null) {
      options.unshift(new Option("choose an image", ""));
    }
    select.replaceChildren(...options);
    select.value = image === null ? "" : String(images.indexOf(image));
    find("truth-image-row").hidden = images.length === 0;
    find<HTMLButtonElement>("truth-clear").disabled = images.length === 0;
    const count = rows === null ? 0 : rows.length / 4;
    find("truth-count").textContent =
      images.length === 0
        ? "No ground truth is loaded."
        : rows === null
          ? "Choose the image of the ground truth."
          : `${count} truth ${count === 1 ? "line" : "lines"}`;
  }

  /** Give the canvas what it draws of the ground truth. */
  private draw(): void {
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
      chosen:
        this.chosen < 0 ? null : { truth: this.chosen, partners: this.partners() },
      alone: this.alone(),
    });
    canvas.coloredBy(colors?.from ?? null);
  }
}

/** Whether two answers about the ground truth state the same. */
function sameTruth(first: Truth, second: Truth): boolean {
  return (
    first.image === second.image &&
    JSON.stringify(first.images) === JSON.stringify(second.images) &&
    (first.rows === null) === (second.rows === null) &&
    sameNumbers(first.rows ?? [], second.rows ?? [])
  );
}

/** The markup of the evaluation: ground truth, scores and inspector. */
export const EVALUATION_HTML = `      <fieldset>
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

/** The styles that the evaluation's lists and legend need. */
export const EVALUATION_STYLE = `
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
