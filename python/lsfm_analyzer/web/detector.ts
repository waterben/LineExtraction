/** The controls of the chosen detector: its parameters and its profile. */

import { control, show } from "./controls";
import type { Header } from "./transport";

/** A parameter of the chosen detector, as the session states it. */
export interface Parameter {
  name: string;
  type: "float" | "int" | "bool" | "str";
  value: number | boolean | string;
  description: string;
}

/**
 * The values of a detector's profile: what each slider is called, what it
 * reaches and where it starts.
 */
export const PROFILE_SLIDERS = {
  detail: { label: "detail", least: 0, most: 100, start: 50 },
  gap_tolerance: { label: "gap tolerance", least: 0, most: 100, start: 50 },
  min_length: { label: "min length", least: 0, most: 100, start: 50 },
  precision: { label: "precision", least: 0, most: 100, start: 50 },
  contrast_factor: { label: "contrast factor", least: 0.1, most: 2, start: 1 },
  noise_factor: { label: "noise factor", least: 0.5, most: 2, start: 1 },
} as const;

export type SliderName = keyof typeof PROFILE_SLIDERS;

export const SLIDER_NAMES = Object.keys(PROFILE_SLIDERS) as SliderName[];

export type Sliders = Record<SliderName, number>;

/** The values of the profile's sliders, as the page starts with them. */
export const FIRST_SLIDERS = Object.fromEntries(
  SLIDER_NAMES.map((name) => [name, PROFILE_SLIDERS[name].start]),
) as Sliders;

/** The properties of an image that are stated, each from 0 to 1. */
export const PROPERTIES = {
  contrast: "contrast",
  noise_level: "noise",
  edge_density: "edge density",
  dynamic_range: "dynamic range",
} as const;

/** The session's preprocessing values. */
export interface Preprocessing {
  scale: number;
  noise: number;
  blur: number;
  interpolation: string;
}

/** The ways a scaled image is resampled. */
export const SCALINGS = ["nearest", "linear", "cubic", "area", "lanczos"];

/** The preprocessing values, and the step of each one's control. */
export const PREPROCESSING = { scale: 0.1, noise: 1, blur: 0.5 } as const;

/** An image layer the chosen detector computes besides its lines. */

/**
 * Add a slider for each value of a detector's profile to `list`.
 *
 * @param changed - Called with the value a person has moved a slider to.
 */
export function buildSliderRows(
  list: HTMLElement,
  changed: (name: SliderName, value: number) => void,
): void {
  for (const name of SLIDER_NAMES) {
    const { label, least, most } = PROFILE_SLIDERS[name];
    const row = document.createElement("div");
    row.className = "slider";
    const text = document.createElement("span");
    text.textContent = label;
    const slider = document.createElement("input");
    slider.type = "range";
    slider.min = String(least);
    slider.max = String(most);
    // a suggested value lies between the steps a person takes
    slider.step = "any";
    slider.dataset.testid = `tune-${name}`;
    slider.setAttribute("aria-label", label);
    const stated = document.createElement("output");
    stated.dataset.testid = `tune-${name}-value`;
    slider.addEventListener("input", () => {
      // whole numbers, and hundredths for a factor
      const fine = most > 10 ? 1 : 100;
      changed(name, Math.round(Number(slider.value) * fine) / fine);
    });
    row.append(text, slider, stated);
    list.append(row);
  }
}

/** Let the sliders that `buildSliderRows` made show these values. */
export function showSliderValues(
  find: <T extends HTMLElement>(name: string) => T,
  sliders: Sliders,
): void {
  for (const name of SLIDER_NAMES) {
    const value = sliders[name];
    find<HTMLInputElement>(`tune-${name}`).value = String(value);
    find(`tune-${name}-value`).textContent = String(Number(value.toFixed(2)));
  }
}

/** The values of the sliders that an answer to `suggest_profile` holds. */
export function suggestedSliders(found: Header): Sliders {
  return Object.fromEntries(SLIDER_NAMES.map((name) => [name, found[name]])) as Sliders;
}

/** The terms and values that state an image's properties, or dashes. */
export function propertyItems(found: Header | null): HTMLElement[] {
  return Object.entries(PROPERTIES).flatMap(([name, label]) => {
    const term = document.createElement("dt");
    term.textContent = label;
    const value = document.createElement("dd");
    value.dataset.testid = `property-${name}`;
    value.textContent = found === null ? "\u2013" : Number(found[name]).toFixed(3);
    return [term, value];
  });
}

/**
 * Let `list` show a control for each parameter, with its value.
 *
 * @param built - What the last call returned, or "" for an empty list: the
 *   controls are made anew only where the parameters are others.
 * @param set - Called with the value a person has entered.
 * @returns What names the controls that are built now.
 */
export function showParameters(
  list: HTMLElement,
  parameters: Parameter[],
  built: string,
  set: (name: string, value: unknown) => void,
): string {
  const names = JSON.stringify(parameters.map((p) => [p.name, p.type, p.description]));
  if (names !== built) {
    list.replaceChildren();
    for (const { name, type, description } of parameters) {
      const kind = type === "bool" ? "checkbox" : type === "str" ? "text" : "number";
      const input = control(list, `param-${name}`, name, kind, (value) => set(name, value));
      input.step = type === "int" ? "1" : "any";
      input.title = description;
      input.parentElement!.title = description;
    }
  }
  for (const { name, value } of parameters) {
    show(list.querySelector<HTMLElement>(`[data-testid="param-${name}"]`)!, value);
  }
  return names;
}
