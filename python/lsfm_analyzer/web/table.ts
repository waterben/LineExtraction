/** Tables of numbers that have elements only for the rows in view. */

/** The height of a row of the line table, in CSS pixels, as the styles set it. */
export const ROW_HEIGHT = 20;

/** What the columns of the line table state about a line, after its number. */
export const COLUMNS = {
  ends: {
    titles: ["x1", "y1", "x2", "y2", "length", "angle"],
    cells: ([x1, y1, x2, y2]: Float64Array) =>
      [
        x1,
        y1,
        x2,
        y2,
        Math.hypot(x2 - x1, y2 - y1),
        (Math.atan2(y2 - y1, x2 - x1) * 180) / Math.PI,
      ].map((value) => value.toFixed(1)),
  },
  geometry: {
    titles: ["distance", "nx", "ny", "cx", "cy", "length"],
    // the distance of the line from the origin, along its normal
    cells: ([x1, y1, x2, y2, nx, ny]: Float64Array) => [
      (nx * x1 + ny * y1).toFixed(1),
      nx.toFixed(3),
      ny.toFixed(3),
      ((x1 + x2) / 2).toFixed(1),
      ((y1 + y2) / 2).toFixed(1),
      Math.hypot(x2 - x1, y2 - y1).toFixed(1),
    ],
  },
};

export type Columns = keyof typeof COLUMNS;

/** The line table, which has elements only for the rows in view. */
export class Table {
  private lines: Float64Array = new Float64Array();
  private selected = -1;
  private columns: Columns = "ends";
  private readonly rows: HTMLElement[] = [];
  private readonly space: HTMLElement;
  /** Called with the line of a clicked row. */
  clicked: (line: number) => void = () => {};

  constructor(
    private readonly element: HTMLElement,
    private readonly stickyHead?: HTMLElement,
  ) {
    this.space = document.createElement("div");
    this.space.className = "space";
    element.append(this.space);
    element.addEventListener("scroll", () => this.render());
    element.addEventListener("click", (event) => {
      const row = (event.target as HTMLElement).closest<HTMLElement>("[data-line]");
      if (row !== null) {
        this.clicked(Number(row.dataset.line));
      }
    });
    new ResizeObserver(() => this.render()).observe(element);
  }

  /** Show other lines: rows of x1, y1, x2, y2 and a normal. */
  setLines(lines: Float64Array): void {
    this.lines = lines;
    this.selected = -1;
    this.space.style.height = `${(lines.length / 6) * ROW_HEIGHT}px`;
    this.render();
  }

  /** State other columns, under the titles of `head`. */
  setColumns(columns: Columns, head: HTMLElement): void {
    this.columns = columns;
    COLUMNS[columns].titles.forEach((title, at) => {
      head.children[at + 1].textContent = title;
    });
    this.render();
  }

  /** Mark a line's row, or none with -1. */
  select(line: number): void {
    this.selected = line;
    this.render();
  }

  /** Scroll so that a line's row is in view. */
  reveal(line: number): void {
    const top = line * ROW_HEIGHT;
    const { scrollTop } = this.element;
    const clientHeight = this.element.clientHeight - (this.stickyHead?.offsetHeight ?? 0);
    if (top < scrollTop || top + ROW_HEIGHT > scrollTop + clientHeight) {
      this.element.scrollTop = top - (clientHeight - ROW_HEIGHT) / 2;
    }
    this.render();
  }

  private render(): void {
    const { scrollTop } = this.element;
    const clientHeight = this.element.clientHeight - (this.stickyHead?.offsetHeight ?? 0);
    const count = this.lines.length / 6;
    const first = Math.max(0, Math.floor(scrollTop / ROW_HEIGHT) - 2);
    const end = Math.min(count, Math.ceil((scrollTop + clientHeight) / ROW_HEIGHT) + 2);
    const needed = Math.max(0, end - first);
    while (this.rows.length > needed) {
      this.rows.pop()!.remove();
    }
    while (this.rows.length < needed) {
      const row = document.createElement("div");
      row.className = "row";
      row.dataset.testid = "row";
      for (let cell = 0; cell < 7; cell++) {
        row.append(document.createElement("span"));
      }
      this.rows.push(row);
      this.space.append(row);
    }
    this.rows.forEach((row, place) => {
      const line = first + place;
      const values = COLUMNS[this.columns].cells(
        this.lines.subarray(6 * line, 6 * line + 6),
      );
      row.dataset.line = String(line);
      row.style.top = `${line * ROW_HEIGHT}px`;
      row.setAttribute("aria-selected", String(line === this.selected));
      row.children[0].textContent = String(line);
      values.forEach((value, index) => {
        row.children[index + 1].textContent = value;
      });
    });
  }
}

/**
 * A list of rows of numbers under a row of titles, which has elements only for
 * the rows in view.
 */
export class Rows {
  private count = 0;
  private marked = -1;
  private readonly rows: HTMLElement[] = [];
  private readonly list = document.createElement("div");
  private readonly head = document.createElement("div");
  private readonly space = document.createElement("div");

  /**
   * @param box - Gets the titles and the list.
   * @param name - The rows' test id.
   * @param titles - One per cell.
   * @param cells - The texts of a row.
   * @param clicked - Called with the row that is clicked.
   */
  constructor(
    box: HTMLElement,
    private readonly name: string,
    private readonly titles: readonly string[],
    private readonly cells: (row: number) => string[],
    clicked: (row: number) => void = () => {},
  ) {
    this.head.className = "list-head";
    for (const title of titles) {
      const cell = document.createElement("span");
      cell.textContent = title;
      this.head.append(cell);
    }
    this.list.className = "list";
    this.list.tabIndex = 0;
    this.space.className = "space";
    this.list.append(this.head, this.space);
    box.style.setProperty("--columns", String(titles.length));
    box.append(this.list);
    this.list.addEventListener("scroll", () => this.render());
    this.list.addEventListener("click", (event) => {
      const row = (event.target as HTMLElement).closest<HTMLElement>("[data-row]");
      if (row !== null) {
        clicked(Number(row.dataset.row));
      }
    });
    new ResizeObserver(() => this.render()).observe(this.list);
  }

  /**
   * Show this many rows, one of them marked or none with -1. A marked row is
   * brought into view when it becomes the marked one.
   */
  show(count: number, marked = -1): void {
    this.count = count;
    this.space.style.height = `${count * ROW_HEIGHT}px`;
    if (marked !== this.marked && marked >= 0) {
      const top = marked * ROW_HEIGHT;
      const { scrollTop } = this.list;
      const clientHeight = this.list.clientHeight - this.head.offsetHeight;
      if (top < scrollTop || top + ROW_HEIGHT > scrollTop + clientHeight) {
        this.list.scrollTop = top - (clientHeight - ROW_HEIGHT) / 2;
      }
    }
    this.marked = marked;
    this.render();
  }

  private render(): void {
    const { scrollTop } = this.list;
    const clientHeight = this.list.clientHeight - this.head.offsetHeight;
    const first = Math.max(0, Math.floor(scrollTop / ROW_HEIGHT) - 2);
    const inView = Math.ceil((scrollTop + clientHeight) / ROW_HEIGHT) + 2;
    const needed = Math.max(0, Math.min(this.count, inView) - first);
    while (this.rows.length > needed) {
      this.rows.pop()!.remove();
    }
    while (this.rows.length < needed) {
      const row = document.createElement("div");
      row.className = "row";
      row.dataset.testid = this.name;
      row.append(...this.titles.map(() => document.createElement("span")));
      this.rows.push(row);
      this.space.append(row);
    }
    this.rows.forEach((row, place) => {
      const at = first + place;
      row.dataset.row = String(at);
      row.style.top = `${at * ROW_HEIGHT}px`;
      row.setAttribute("aria-selected", String(at === this.marked));
      this.cells(at).forEach((text, cell) => {
        row.children[cell].textContent = text;
      });
    });
  }
}

/** The titles of the line table. */
export const TABLE_HEAD_HTML = `      <div class="head" data-testid="table-head">
        <span>#</span><span>x1</span><span>y1</span><span>x2</span><span>y2</span>
        <span>length</span><span>angle</span>
      </div>
`;

/** The styles of the line table and of the rows of the lists. */
export const TABLE_STYLE = `
  .space { position: relative; }
  .head, .row {
    display: grid;
    grid-template-columns: 6ch repeat(6, minmax(0, 1fr));
    column-gap: 6px;
    height: 20px;
    line-height: 20px;
    padding: 0 8px;
    text-align: right;
    white-space: nowrap;
    font-variant-numeric: tabular-nums;
  }
  .head {
    font-weight: 600;
    color: var(--_muted);
    background: var(--_panel);
    border-bottom: 1px solid var(--_line);
    overflow: hidden;
  }
  .head, .table { scrollbar-gutter: stable; }
  .row { position: absolute; left: 0; right: 0; cursor: pointer; }
  .row:hover { background: var(--_panel); }
  .row[aria-selected="true"] {
    background: var(--_selected);
    box-shadow: inset 3px 0 #ff00ff;
  }
`;
