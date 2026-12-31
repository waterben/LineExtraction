/**
 * The guides of the parts: the texts in `guides/`, a button beside each part
 * that opens its guide, and the panel that shows one. A panel stands beside the
 * part and stays open while the part is used.
 */

import sharedArrows from "../../../resources/help/arrows.md";
import sharedImageProperties from "../../../resources/help/image-properties.md";
import sharedInspector from "../../../resources/help/inspector.md";
import sharedJoinLines from "../../../resources/help/join-lines.md";
import sharedLineProfile from "../../../resources/help/line-profile.md";
import sharedOptimizePosition from "../../../resources/help/optimize-position.md";
import sharedPresets from "../../../resources/help/presets.md";
import sharedProfileSliders from "../../../resources/help/profile-sliders.md";
import sharedQualitySurface from "../../../resources/help/quality-surface.md";
import sharedScores from "../../../resources/help/scores.md";
import sharedSignificance from "../../../resources/help/significance.md";
import arrows from "./guides/arrows.md";
import compare from "./guides/compare.md";
import detector from "./guides/detector.md";
import gettingStarted from "./guides/getting-started.md";
import inspector from "./guides/inspector.md";
import joinLines from "./guides/join-lines.md";
import lineProfile from "./guides/line-profile.md";
import lines3d from "./guides/lines-3d.md";
import lines from "./guides/lines.md";
import matching from "./guides/matching.md";
import optimizePosition from "./guides/optimize-position.md";
import profileSliders from "./guides/profile-sliders.md";
import qualitySurface from "./guides/quality-surface.md";
import scores from "./guides/scores.md";
import significance from "./guides/significance.md";
import { renderGuide, titleOf } from "./markdown";

/** The texts the guides share with the Qt Line Analyzer, by their file's name. */
const SHARED: ReadonlyMap<string, string> = new Map([
  ["arrows.md", sharedArrows],
  ["image-properties.md", sharedImageProperties],
  ["inspector.md", sharedInspector],
  ["join-lines.md", sharedJoinLines],
  ["line-profile.md", sharedLineProfile],
  ["optimize-position.md", sharedOptimizePosition],
  ["presets.md", sharedPresets],
  ["profile-sliders.md", sharedProfileSliders],
  ["quality-surface.md", sharedQualitySurface],
  ["scores.md", sharedScores],
  ["significance.md", sharedSignificance],
]);

/** A guide with the shared texts it includes in their places. */
function withShared(source: string): string {
  return source.replace(/^<!-- help:include (\S+) -->$/gm, (_, path: string) => {
    const text = SHARED.get(path.slice(path.lastIndexOf("/") + 1));
    if (text === undefined) {
      throw new Error(`a guide includes ${path}, which is not a shared text`);
    }
    return text.trimEnd();
  });
}

/**
 * The guides by the name of their file, in the order the help lists them, each
 * with what it is about.
 */
const GUIDES = {
  "getting-started": [withShared(gettingStarted), "Load, look, tune and measure"],
  detector: [withShared(detector), "Preprocessing, the detector and its presets"],
  "profile-sliders": [withShared(profileSliders), "Tune with four sliders, or from the image"],
  lines: [withShared(lines), "Select, move, undo and save lines"],
  "optimize-position": [withShared(optimizePosition), "Place lines on their edges"],
  "join-lines": [withShared(joinLines), "Merge the pieces of broken lines"],
  significance: [withShared(significance), "Remove lines that noise would give"],
  "line-profile": [withShared(lineProfile), "The values across and along a line"],
  "quality-surface": [withShared(qualitySurface), "The gradient over shifts and rotations"],
  arrows: [withShared(arrows), "Arrows of the gradient or of the phase"],
  scores: [withShared(scores), "Ground truth, precision, recall and F1"],
  inspector: [withShared(inspector), "Which lines are wrong, and why"],
  compare: [withShared(compare), "Detectors side by side, and a parameter search"],
  matching: [withShared(matching), "Matched lines of two pictures"],
  "lines-3d": [withShared(lines3d), "3D lines from the matches and a calibration"],
} as const;

export type GuideName = keyof typeof GUIDES;

/**
 * The guides of the built-in tools, by the tool's name. A map, as an added tool
 * can have any name, such as `constructor`.
 */
export const TOOL_GUIDES: ReadonlyMap<string, GuideName> = new Map([
  ["Optimize position", "optimize-position"],
  ["Join broken lines", "join-lines"],
  ["Filter by significance", "significance"],
]);

/**
 * The markup of a button that opens a guide. A page can style or hide it as
 * `::part(guide)`.
 *
 * @param corner - Whether it stands in the upper right corner of its box.
 */
export function guideButton(name: GuideName, corner = false): string {
  const title = titleOf(GUIDES[name][0]);
  return (
    `<button type="button" class="guide${corner ? " corner" : ""}" part="guide" ` +
    `data-guide="${name}" data-testid="guide-${name}" ` +
    `aria-label="Guide: ${title}" title="Guide: ${title}">?</button>`
  );
}

/** The markup of the section that lists every guide. */
export const HELP_HTML = `    <details data-testid="help">
      <summary data-testid="help-summary">Help</summary>
      <ul class="help">${Object.entries(GUIDES)
        .map(
          ([name, [source, about]]) =>
            `<li><button type="button" class="guide-link" data-guide="${name}" ` +
            `data-testid="help-${name}">${titleOf(source)}</button>: ${about}</li>`,
        )
        .join("")}</ul>
    </details>
`;

export const GUIDE_STYLE = `
  .help { margin: 4px 0; padding-left: 2ch; color: var(--_muted); }
  .guide-row { margin: 4px 0; color: var(--_muted); }
  figure, .shown-view { position: relative; }
  button.guide {
    box-sizing: border-box;
    width: 16px;
    height: 16px;
    margin: 0 0 0 4px;
    padding: 0;
    border: 1px solid var(--_edge);
    border-radius: 50%;
    background: var(--_control);
    color: var(--_muted);
    font: 11px/1 system-ui, sans-serif;
    vertical-align: middle;
    cursor: pointer;
  }
  button.guide.corner { position: absolute; top: 2px; right: 4px; z-index: 1; }
  button.guide-link {
    margin: 0;
    padding: 0;
    border: 0;
    background: none;
    color: var(--_accent-strong);
    font: inherit;
    text-align: left;
    text-decoration: underline;
    cursor: pointer;
  }
  button.guide-link:hover:not(:disabled) { background: none; }
  .guide-panel {
    position: fixed;
    inset: 8px auto auto 8px;
    box-sizing: border-box;
    flex-direction: column;
    width: 440px;
    height: calc(100vh - 16px);
    margin: 0;
    padding: 0;
    border: 1px solid var(--_edge);
    border-radius: var(--_radius);
    background: var(--_bg);
    color: var(--_text);
    box-shadow: 0 4px 24px rgb(0 0 0 / 30%);
    font: var(--_font);
    line-height: 1.45;
    text-align: left;
  }
  .guide-panel:popover-open { display: flex; }
  .guide-panel header {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    padding: 6px 8px 6px 12px;
    border-bottom: 1px solid var(--_line);
  }
  .guide-panel h2 { margin: 0; font-size: 15px; }
  .guide-panel h3 { margin: 14px 0 4px; font-size: 13px; }
  .guide-panel p, .guide-panel ul, .guide-panel ol { margin: 0 0 8px; }
  .guide-panel ul, .guide-panel ol { padding-left: 3ch; }
  .guide-text { flex: 1; overflow: auto; padding: 8px 12px; }
  .guide-panel table { border-collapse: collapse; margin: 0 0 8px; }
  .guide-panel th, .guide-panel td {
    border: 1px solid var(--_line);
    padding: 2px 6px;
    text-align: left;
    vertical-align: top;
  }
  .guide-panel code { font: 12px ui-monospace, monospace; background: var(--_sunken); }
  .guide-panel pre {
    overflow: auto;
    margin: 0 0 8px;
    padding: 6px 8px;
    background: var(--_sunken);
    font: 11px/1.3 ui-monospace, monospace;
  }
`;

/** The shadow roots whose buttons open guides. */
const installed = new WeakSet<ShadowRoot>();

/** What closes the panel that is open; there is one at most on a page. */
let closeOpen: (() => void) | null = null;
let openPanel: HTMLElement | null = null;

/** Let the buttons with `data-guide` in a shadow root open their guides. */
export function installGuides(root: ShadowRoot): void {
  if (installed.has(root)) {
    return;
  }
  installed.add(root);
  root.addEventListener("click", (event) => {
    const button = (event.target as Element).closest<HTMLElement>("[data-guide]");
    if (button === null) {
      return;
    }
    const name = button.dataset.guide as GuideName;
    const panel = button.closest<HTMLElement>(".guide-panel");
    if (panel !== null) {
      show(panel, name); // a link of one guide to another
    } else if (openPanel?.isConnected && openPanel.dataset.of === name) {
      closeOpen!();
    } else {
      open(root, button, name);
    }
  });
}

/**
 * Close the panel where it is in this shadow root. Who takes a front end out of
 * the page calls this: the panel listens to the document until it is closed.
 */
export function closeGuide(root: ShadowRoot): void {
  if (openPanel !== null && openPanel.parentNode === root) {
    closeOpen!();
  }
}

/** Show a guide in the panel. */
function show(panel: HTMLElement, name: GuideName): void {
  const [source] = GUIDES[name];
  panel.dataset.of = name;
  panel.setAttribute("aria-label", titleOf(source));
  panel.querySelector("h2")!.textContent = titleOf(source);
  const text = panel.querySelector(".guide-text")!;
  text.replaceChildren(renderGuide(source));
  text.scrollTop = 0;
}

/** Open the panel beside the part the button belongs to. */
function open(root: ShadowRoot, button: HTMLElement, name: GuideName): void {
  closeOpen?.();
  const panel = document.createElement("aside");
  panel.className = "guide-panel";
  panel.setAttribute("popover", "manual");
  panel.setAttribute("role", "dialog");
  panel.dataset.testid = "guide-panel";
  panel.innerHTML =
    "<header><h2></h2>" +
    '<button type="button" data-testid="guide-close">Close</button></header>' +
    '<div class="guide-text" tabindex="0"></div>';
  show(panel, name);
  root.append(panel);
  panel.showPopover();
  const part = button.closest(".controls, figure, .stage, .part") ?? button;
  const place = () => beside(panel, part);
  // The pane and the window can both be resized.
  const resized = new ResizeObserver(place);
  resized.observe(part);
  resized.observe(document.documentElement);
  place();

  const close = () => {
    resized.disconnect();
    document.removeEventListener("keydown", escape);
    const focused = root.activeElement;
    const inside = focused !== null && panel.contains(focused);
    panel.remove();
    openPanel = null;
    closeOpen = null;
    if (inside && button.isConnected) {
      button.focus();
    }
  };
  const escape = (event: KeyboardEvent) => {
    if (event.key === "Escape") {
      close();
    }
  };
  document.addEventListener("keydown", escape);
  panel.querySelector('[data-testid="guide-close"]')!.addEventListener("click", close);
  closeOpen = close;
  openPanel = panel;
}

/**
 * Put the panel left of the button's part. Where there is no room, it goes to the
 * window's left edge on the page, which keeps the controls free, and right of
 * the part, or over it, on a part that stands on its own.
 */
function beside(panel: HTMLElement, part: Element): void {
  const box = part.getBoundingClientRect();
  if (box.width === 0) {
    return; // the part is out of view: the panel stays where it is
  }
  const window = document.documentElement.clientWidth;
  const width = Math.min(440, window - 16);
  let left = box.left - width - 8;
  if (left < 8 && part.closest(".app") === null) {
    left = box.right + 8 + width <= window - 8 ? box.right + 8 : window - width - 8;
  }
  panel.style.width = `${width}px`;
  panel.style.left = `${Math.max(8, left)}px`;
}
