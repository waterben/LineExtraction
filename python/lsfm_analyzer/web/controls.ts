/** The labeled inputs of the views, and how they state numbers. */

/** How the values between pixels are read. */
export const INTERPOLATIONS = ["nearest", "nearest_round", "bilinear", "bicubic"];

/**
 * Add a labeled input, which hands on the value a person has entered.
 *
 * @param parent - Gets the label with the input.
 * @param id - The input's test id.
 * @param label - What the input is for.
 * @param type - The input's type.
 * @param entered - Called with a number, a bool or a text.
 */
export function control(
  parent: HTMLElement,
  id: string,
  label: string,
  type: "number" | "checkbox" | "text",
  entered: (value: number | boolean | string) => void,
): HTMLInputElement {
  const input = document.createElement("input");
  input.type = type;
  input.dataset.testid = id;
  // what is being typed is not overwritten by an answer that arrives
  input.addEventListener("input", () => (input.dataset.editing = "true"));
  const commit = () => {
    if (input.dataset.editing === undefined) {
      return; // Enter has handed it on already
    }
    delete input.dataset.editing;
    if (type === "checkbox") {
      entered(input.checked);
    } else if (type === "text") {
      entered(input.value);
    } else if (input.value !== "") {
      entered(Number(input.value));
    } else {
      input.value = input.dataset.value ?? ""; // no number: the one in use
    }
  };
  input.addEventListener("change", commit);
  // a notebook's output takes Enter's default, which would raise the change
  input.addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      commit();
    }
  });
  // text that is typed and put back raises no change
  input.addEventListener("blur", () => {
    if (input.dataset.editing !== undefined) {
      delete input.dataset.editing;
      input.value = input.dataset.value ?? input.value;
    }
  });
  const wrapper = document.createElement("label");
  wrapper.append(label, input);
  parent.append(wrapper);
  return input;
}

/** Let an input show a value, unless a person is typing into it. */
export function show(input: HTMLElement, value: unknown): void {
  const field = input as HTMLInputElement;
  field.dataset.value = String(value);
  if (field.dataset.editing !== undefined) {
    return;
  }
  if (field.type === "checkbox") {
    field.checked = value === true;
  } else {
    field.value = String(value);
  }
}

/** Add a labeled choice of an interpolation. */
export function choice(parent: HTMLElement, id: string, label: string): HTMLSelectElement {
  const select = document.createElement("select");
  select.dataset.testid = id;
  select.append(...INTERPOLATIONS.map((name) => new Option(name)));
  const wrapper = document.createElement("label");
  wrapper.append(label, select);
  parent.append(wrapper);
  return select;
}

/** A number of three digits, without an exponent where it is short. */
export function short(value: number): string {
  return String(Number(value.toPrecision(3)));
}


/** The styles of a view's row of values. */
export const VALUES_STYLE = `
  .values label, .position { display: flex; gap: 4px; align-items: center; }
  .values input, .values select { margin: 0; font: inherit; }
  .values { display: flex; flex-wrap: wrap; gap: 4px 12px; padding: 4px 8px; }
  .values input { width: 52px; }
`;

/** Save a text as a file. */
export function save(name: string, text: string, type: string): void {
  const link = document.createElement("a");
  link.href = URL.createObjectURL(new Blob([text], { type }));
  link.download = name;
  // not in the page, so that no notebook takes the click for itself
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 10_000);
}
