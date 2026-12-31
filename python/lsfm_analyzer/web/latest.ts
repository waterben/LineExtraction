/** Keeping one thing that is asked for up to date, one request at a time. */

import type { Header, Reply } from "./transport";

/** A request whose answer is shown, and what tells it apart from others. */
export interface Wanted {
  key: string;
  header: Header;
  /**
   * What an answer may lag behind in: one to a request with the same `near` as
   * what is wanted by then is shown, though the wanted one is asked for next.
   */
  near?: string;
}

/** What a `Latest` asks, and what it does with the answers. */
export interface Follows<T extends Wanted> {
  /** What is to be shown now, or null where nothing is. */
  want(): T | null;
  ask(header: Header): Promise<Reply>;
  show(reply: Reply, wanted: T): void;
  /** Take away what is shown, as nothing is wanted. */
  clear(): void;
  /**
   * A request that is still wanted has failed. It is not sent again.
   *
   * @returns The key of what stays shown, or nothing where nothing does.
   */
  fail(error: unknown, wanted: T): string | void;
  /** A run of requests begins with 1 and ends with -1. */
  busy(change: number): void;
}

/**
 * Keeps one thing that is asked for up to date, with one request at a time:
 * what has become wanted meanwhile is asked for next, and the answer to what
 * is not wanted any more is dropped.
 */
export class Latest<T extends Wanted> {
  private asking = false;
  /** The key of what is shown. */
  private done = "";
  /** The key of the request that has just failed. */
  private refused = "";

  constructor(private readonly follows: Follows<T>) {}

  /** Ask for what is wanted, unless it is shown or a request is unanswered. */
  async update(): Promise<void> {
    const follows = this.follows;
    let wanted = follows.want();
    if (wanted === null) {
      this.forget();
      follows.clear();
      return;
    }
    if (this.asking || this.settled(wanted.key)) {
      return;
    }
    this.asking = true;
    follows.busy(1);
    while (wanted !== null && !this.settled(wanted.key)) {
      this.refused = "";
      try {
        const reply = await follows.ask(wanted.header);
        const now = follows.want();
        const near = wanted.near !== undefined && now?.near === wanted.near;
        if (now?.key === wanted.key || near) {
          follows.show(reply, wanted);
          this.done = wanted.key;
        }
      } catch (error) {
        if (follows.want()?.key === wanted.key) {
          this.refused = wanted.key;
          this.done = follows.fail(error, wanted) ?? "";
        }
      }
      wanted = follows.want();
    }
    this.asking = false;
    follows.busy(-1);
  }

  /** What was shown is not any more, so it is asked for again. */
  forget(): void {
    this.done = "";
    this.refused = "";
  }

  private settled(key: string): boolean {
    return key === this.done || key === this.refused;
  }
}
