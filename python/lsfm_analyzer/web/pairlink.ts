/**
 * What the views of a pair of pictures share: a `SessionLink` for each picture,
 * which every other part can be bound to as well, and what lies between the
 * two, the matches, the calibration and the 3D lines. The selection is that of
 * the two links, so that the parts of one picture follow it.
 */

import { SessionLink, type Changed } from "./link";
import type { ToolValue } from "./tools";
import { textOf, type Header, type Reply, type Transport } from "./transport";

/** A picture of a pair. */
export type Side = "left" | "right";

export const SIDES: readonly Side[] = ["left", "right"];

export function otherSide(side: Side): Side {
  return side === "left" ? "right" : "left";
}

/** One matcher of the pair with its values. */
export interface Matcher {
  name: string;
  description: string;
  parameters: ToolValue[];
}

/** The two cameras, as the session states them. */
export interface Calibration {
  rectified: boolean;
  focal: [number, number];
  center: [number, number];
  center_right: [number, number];
  baseline: number;
  width: number;
  height: number;
  origins: [number[], number[]];
}

/** What of the shared data has changed. */
export type PairChanged = "lines" | "image" | "selected" | "state" | "status";

/** Ask for one side only: every request names it, and its changes are its. */
function sideTransport(base: Transport, side: Side): Transport {
  return {
    request: (header, buffers) => base.request({ ...header, side }, buffers),
    follow: (changed) =>
      base.follow?.((notice) => {
        if (notice.side === side) {
          changed({ ...notice, side: undefined });
        }
      }),
  };
}

export class PairLink {
  readonly left: SessionLink;
  readonly right: SessionLink;
  /** The matches, a left and a right line each. */
  pairs = new Int32Array();
  /** The descriptor distance of each match, NaN for one set by hand. */
  distances = new Float64Array();
  /** The matcher that made the matches, or null where there are none. */
  matcher: string | null = null;
  /** The 3D lines, six numbers each. */
  segments = new Float64Array();
  /** The match each 3D line was made of. */
  segmentMatches = new Int32Array();
  /** Whether there are 3D lines, even none. */
  reconstructed = false;
  /** Why a match has no 3D line, by the match. */
  skipped = new Map<number, string>();
  calibration: Calibration | null = null;
  /** Width and height of the left picture as loaded, before any scaling. */
  size: [number, number] | null = null;
  matchers: Matcher[] = [];
  error = "";
  private readonly partners: Record<Side, Map<number, number>> = {
    left: new Map(),
    right: new Map(),
  };
  private readonly views = new Set<(what: PairChanged) => void>();
  private pending = 0;
  private queue: Promise<void> = Promise.resolve();
  private opened: Promise<void> | null = null;
  private readDue = false;

  /** @param transport - Reaches the pair, or null for views without one. */
  constructor(private readonly transport: Transport | null) {
    this.left = new SessionLink(transport && sideTransport(transport, "left"));
    this.right = new SessionLink(transport && sideTransport(transport, "right"));
    for (const side of SIDES) {
      this.side(side).subscribe((what) => this.sideChanged(what));
    }
    transport?.follow?.((notice) => {
      if (notice.pair === true) {
        this.readSoon();
      }
    });
  }

  get live(): boolean {
    return this.transport !== null;
  }

  side(side: Side): SessionLink {
    return side === "left" ? this.left : this.right;
  }

  subscribe(view: (what: PairChanged) => void): () => void {
    this.views.add(view);
    return () => this.views.delete(view);
  }

  busy(): boolean {
    return this.pending > 0 || this.readDue || this.left.busy() || this.right.busy();
  }

  /** What went wrong last, of the pair or of a picture. */
  problem(): string {
    if (this.error !== "") {
      return this.error;
    }
    for (const side of SIDES) {
      const error = this.side(side).error;
      if (error !== "") {
        return `${side} picture: ${error}`;
      }
    }
    return "";
  }

  /** Read both pictures for the first view, and detect where one lacks lines. */
  open(): Promise<void> {
    this.opened ??= (async () => {
      await Promise.all([this.left.open(), this.right.open()]);
      await this.queued(() => this.read());
    })();
    return this.opened;
  }

  /** Read the two pictures and what lies between them anew. */
  sync(): void {
    this.left.sync(true, true);
    this.right.sync(true, true);
    this.readSoon();
  }

  load(side: Side, data: ArrayBuffer): Promise<void> {
    return this.side(side).load(data);
  }

  match(matcher: string, values: Record<string, unknown>): Promise<void> {
    return this.act({ op: "match", matcher, values });
  }

  join(left: number, right: number): Promise<void> {
    return this.act({ op: "set_matches", add: [left, right] });
  }

  unjoin(left: number): Promise<void> {
    return this.act({ op: "set_matches", remove: left });
  }

  calibrate(header: Header): Promise<void> {
    return this.act({ op: "set_calibration", ...header });
  }

  reconstruct(): Promise<void> {
    return this.act({ op: "reconstruct" });
  }

  /** The content of a file the session writes, or null where it refuses. */
  async export(what: string): Promise<string | null> {
    let text: string | null = null;
    await this.queued(async () => {
      text = textOf(await this.ask({ op: "export", what }));
    });
    return text;
  }

  /** The line of the other picture that `line` is matched with, or -1. */
  partner(side: Side, line: number): number {
    return this.partners[side].get(line) ?? -1;
  }

  /** The row of the match of a left line, or -1. */
  matchRow(left: number): number {
    for (let row = 0; 2 * row < this.pairs.length; row++) {
      if (this.pairs[2 * row] === left) {
        return row;
      }
    }
    return -1;
  }

  /**
   * Take what a person has clicked in one picture: the line with its partner,
   * or with `alone` the line only, which keeps the other picture's selection so
   * that the two can be joined.
   */
  choose(side: Side, line: number, alone = false): void {
    const link = this.side(side);
    const other = this.side(otherSide(side));
    link.select(line, true);
    if (alone) {
      return;
    }
    const partner = this.partner(side, line);
    if (partner >= 0) {
      other.select(partner, true);
      return;
    }
    // two lines without a partner stay selected together, to be joined
    const kept =
      line >= 0 && other.selected >= 0 && this.partner(otherSide(side), other.selected) < 0;
    if (!kept) {
      other.select(-1, true);
    }
  }

  private async ask(header: Header): Promise<Reply> {
    if (this.transport === null) {
      throw new Error("these views have no session");
    }
    const reply = await this.transport.request(header);
    if (reply.header.status === "error") {
      throw new Error(String(reply.header.error));
    }
    return reply;
  }

  private act(header: Header): Promise<void> {
    return this.queued(async () => this.take(await this.ask(header)));
  }

  private async read(): Promise<void> {
    this.take(await this.ask({ op: "matches" }));
  }

  private take(reply: Reply): void {
    const { header, buffers } = reply;
    const arrays = header.arrays as { name: string }[];
    const at = (name: string) => arrays.findIndex((one) => one.name === name);
    const found = (name: string) => (at(name) < 0 ? null : buffers[at(name)]);
    this.pairs = new Int32Array(found("pairs") ?? new ArrayBuffer(0));
    this.distances = new Float64Array(found("distances") ?? new ArrayBuffer(0));
    this.matcher = header.matcher as string | null;
    this.reconstructed = found("segments") !== null;
    this.segments = new Float64Array(found("segments") ?? new ArrayBuffer(0));
    this.segmentMatches = new Int32Array(found("segment_matches") ?? new ArrayBuffer(0));
    this.skipped = new Map(header.skipped as [number, string][]);
    this.calibration = header.calibration as Calibration | null;
    this.size = header.size as [number, number] | null;
    this.matchers = header.matchers as Matcher[];
    this.partners.left.clear();
    this.partners.right.clear();
    for (let at = 0; at < this.pairs.length; at += 2) {
      this.partners.left.set(this.pairs[at], this.pairs[at + 1]);
      this.partners.right.set(this.pairs[at + 1], this.pairs[at]);
    }
    this.tell("state");
  }

  private sideChanged(what: Changed): void {
    if (what === "lines") {
      this.tell("lines");
      // a change of a picture's lines can drop matches and 3D lines
      this.readSoon();
    } else if (what === "image" || what === "selected" || what === "status") {
      this.tell(what);
    }
  }

  /** Read what lies between the pictures anew, once a view has read it. */
  readSoon(): void {
    if (this.readDue || this.opened === null || !this.live) {
      return;
    }
    this.readDue = true;
    void this.queued(() => {
      this.readDue = false;
      return this.read();
    });
  }

  private tell(what: PairChanged): void {
    for (const view of this.views) {
      view(what);
    }
  }

  /** Run `work` after the work before it, busy until then, and report. */
  private queued(work: () => Promise<void>): Promise<void> {
    this.pending += 1;
    this.tell("status");
    const done = this.queue.then(async () => {
      this.error = "";
      try {
        await work();
      } catch (error) {
        this.error = error instanceof Error ? error.message : String(error);
      }
    });
    this.queue = done.then(() => {
      this.pending -= 1;
      this.tell("status");
    });
    return this.queue;
  }
}
