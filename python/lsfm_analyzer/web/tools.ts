/** The forms of the session's tools. */

import type { Parameter } from "./detector";
import { guideButton, TOOL_GUIDES } from "./guides";

/** A tool of the session, and one of its values. */
export interface ToolInfo {
  name: string;
  tab: string;
  description: string;
  parameters: ToolValue[];
  /** Whether it is run again when the selection or the lines change. */
  follows: boolean;
}

export interface ToolValue {
  name: string;
  type: Parameter["type"];
  default: number | boolean | string;
  description: string;
  minimum: number | null;
  maximum: number | null;
  choices: string[] | null;
}

/** Let a list hold these boxes, in their order. */
export function place(list: HTMLElement, boxes: HTMLElement[]): void {
  // moving an element takes the focus out of it
  if (
    boxes.length !== list.children.length ||
    boxes.some((box, at) => box !== list.children[at])
  ) {
    list.replaceChildren(...boxes);
  }
}

/** The control of a tool's value, which starts at its default. */
export function valueControl(value: ToolValue): HTMLInputElement | HTMLSelectElement {
  let control: HTMLInputElement | HTMLSelectElement;
  if (value.choices !== null) {
    control = document.createElement("select");
    control.append(...value.choices.map((choice) => new Option(choice)));
    control.value = String(value.default);
  } else {
    control = document.createElement("input");
    if (value.type === "bool") {
      control.type = "checkbox";
      control.checked = value.default === true;
    } else {
      if (value.type !== "str") {
        control.type = "number";
        control.step = value.type === "int" ? "1" : "any";
        control.min = String(value.minimum ?? "");
        control.max = String(value.maximum ?? "");
      }
      control.value = String(value.default);
    }
  }
  control.title = value.description;
  control.dataset.testid = `value-${value.name}`;
  control.dataset.type = value.type;
  control.addEventListener("input", () => (control.dataset.entered = "true"));
  return control;
}

/** Take the values a person has entered over into controls built anew. */
export function takeOver(from: HTMLElement, to: HTMLElement): void {
  type Control = HTMLInputElement | HTMLSelectElement;
  for (const old of from.querySelectorAll<Control>("[data-entered]")) {
    const next = to.querySelector<Control>(`[data-testid="${old.dataset.testid}"]`);
    // not where the value is another kind of thing now, or no longer offered
    if (next === null || next.dataset.type !== old.dataset.type) {
      continue;
    }
    if (next instanceof HTMLSelectElement) {
      if (![...next.options].some((option) => option.value === old.value)) {
        continue;
      }
    } else if (next.type === "checkbox") {
      next.checked = (old as HTMLInputElement).checked;
    }
    next.value = old.value;
    next.dataset.entered = "true";
  }
}

/**
 * Fill a box with one tool: its name and description, a control per value and
 * a button that runs it.
 *
 * @param box - Gets them.
 * @param heading - The element the name stands in: `summary` or `legend`.
 * @param run - Called with the values that have been entered.
 */
export function fillTool(
  box: HTMLElement,
  tool: ToolInfo,
  heading: "summary" | "legend",
  run: (values: Record<string, unknown>) => void,
): void {
  const title = document.createElement(heading);
  title.textContent = tool.name;
  const description = document.createElement("p");
  description.className = "description";
  description.textContent = tool.description;
  box.append(title, description);
  const guide = TOOL_GUIDES.get(tool.name);
  if (guide !== undefined) {
    description.insertAdjacentHTML("beforeend", ` ${guideButton(guide)}`);
  }
  const inputs = tool.parameters.map((value) => {
    const input = valueControl(value);
    const label = document.createElement("label");
    label.title = value.description;
    label.append(value.name, input);
    box.append(label);
    return [value, input] as const;
  });
  const button = document.createElement("button");
  button.type = "button";
  button.textContent = "Run";
  button.dataset.testid = "run";
  button.addEventListener("click", () => {
    const values: Record<string, unknown> = {};
    for (const [{ name, type }, input] of inputs) {
      if (type === "bool") {
        values[name] = (input as HTMLInputElement).checked;
      } else if (type === "str") {
        values[name] = input.value;
      } else if (input.value !== "") {
        values[name] = Number(input.value); // an empty one takes its default
      }
    }
    run(values);
  });
  box.append(button);
}
