/**
 * The part of Markdown the guides are written in, as elements: headings, tables,
 * fenced blocks, flat lists, paragraphs, and in them `code`, **bold** and links
 * to other guides. Text is only ever set as text, never parsed as HTML.
 */

/** The marks inside a line of text. */
const INLINE = /(`[^`]+`|\*\*[^*]+\*\*|\[[^\]]+\]\([a-z0-9-]+\.md\))/;

/** An item of a list, with the number of an ordered one. */
const ITEM = /^(?:- |(\d+)\. )(.*)$/;

/** The title of a guide: the text of its first line. */
export function titleOf(source: string): string {
  return source.slice(2, source.indexOf("\n"));
}

/** A guide without its title, as elements. A link is a button with `data-guide`. */
export function renderGuide(source: string): DocumentFragment {
  const out = document.createDocumentFragment();
  const lines = source.split("\n").slice(1);
  let at = 0;
  /** The lines from here on that pass, joined into the text of one block. */
  const taken = (test: (line: string) => boolean): string[] => {
    const found: string[] = [];
    while (at < lines.length && test(lines[at])) {
      found.push(lines[at++]);
    }
    return found;
  };
  while (at < lines.length) {
    const line = lines[at];
    if (line.trim() === "") {
      at += 1;
    } else if (line.startsWith("```")) {
      at += 1;
      const block = document.createElement("pre");
      block.textContent = taken((text) => !text.startsWith("```")).join("\n");
      out.append(block);
      at += 1;
    } else if (line.startsWith("## ")) {
      out.append(withText("h3", line.slice(3)));
      at += 1;
    } else if (line.startsWith("|")) {
      out.append(table(taken((text) => text.startsWith("|"))));
    } else if (ITEM.test(line)) {
      out.append(list(taken((text) => ITEM.test(text) || /^ +\S/.test(text))));
    } else {
      const text = taken((next) => next.trim() !== "" && !/^(```|## |\|)/.test(next));
      out.append(withText("p", text.join(" ")));
    }
  }
  return out;
}

/** An element with the text and its marks. */
function withText<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  text: string,
): HTMLElementTagNameMap[K] {
  const element = document.createElement(tag);
  element.append(
    ...text.split(INLINE).map((piece, index) => {
      if (index % 2 === 0) {
        return piece;
      }
      if (piece.startsWith("`")) {
        return withPlain("code", piece.slice(1, -1));
      }
      if (piece.startsWith("**")) {
        return withPlain("strong", piece.slice(2, -2));
      }
      const [, label, name] = /^\[(.*)\]\((.*)\.md\)$/.exec(piece)!;
      const link = withPlain("button", label);
      link.setAttribute("type", "button");
      link.className = "guide-link";
      link.dataset.guide = name;
      return link;
    }),
  );
  return element;
}

function withPlain(tag: string, text: string): HTMLElement {
  const element = document.createElement(tag);
  element.textContent = text;
  return element;
}

/** A table of rows `| a | b |`, the second of which only separates the head. */
function table(rows: string[]): HTMLElement {
  const element = document.createElement("table");
  rows.forEach((row, index) => {
    if (index === 1) {
      return;
    }
    const cells = row.slice(1, row.lastIndexOf("|")).split("|");
    const tr = element.insertRow();
    tr.append(...cells.map((cell) => withText(index === 0 ? "th" : "td", cell.trim())));
  });
  return element;
}

/** A flat list; an indented line continues the item before it. */
function list(lines: string[]): HTMLElement {
  const first = ITEM.exec(lines[0])!;
  const element = document.createElement(first[1] === undefined ? "ul" : "ol");
  if (element instanceof HTMLOListElement) {
    element.start = Number(first[1]);
  }
  const items: string[] = [];
  for (const line of lines) {
    const item = ITEM.exec(line);
    if (item === null) {
      items[items.length - 1] += ` ${line.trim()}`;
    } else {
      items.push(item[2]);
    }
  }
  element.append(...items.map((item) => withText("li", item)));
  return element;
}
