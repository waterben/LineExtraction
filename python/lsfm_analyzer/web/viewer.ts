/**
 * The front end of the web Line Analyzer: one view on one session, which it
 * reaches through a transport.
 *
 * `mount(element, transport)` builds the page inside a shadow root of the
 * element. The default export is what a notebook widget renders. Importing the
 * module only registers the element `<lsfm-analyzer>`, where there is a
 * registry to take it.
 */

import {
  ARROWS,
  COLOR_MAPS,
  Canvas,
  DISPLAY,
  type ColorMap,
  type Display,
  type Gray,
  PICK_DISTANCE,
  endsOf,
  grayOf,
  sameGray,
} from "./canvas";
import { Compare } from "./compare";
import { VALUES_STYLE, control, save, show } from "./controls";
import {
  FIRST_SLIDERS,
  PREPROCESSING,
  SCALINGS,
  type Parameter,
  type Preprocessing,
  type Sliders,
  buildSliderRows,
  propertyItems,
  showParameters,
  showSliderValues,
  suggestedSliders,
} from "./detector";
import { EVALUATION_HTML, EVALUATION_STYLE, Evaluation } from "./evaluation";
import { distanceSquared, nearestLine, sameNumbers, sameRow } from "./geometry";
import { registerElements, renderPart } from "./elements";
import { Latest, type Wanted } from "./latest";
import { PROFILE_HTML, PROFILE_STYLE, ProfileView } from "./profile";
import { MarksLayer, RESULTS_STYLE, ToolResults } from "./results";
import { SURFACE_HTML, SURFACE_STYLE, SurfaceView } from "./surface";
import {
  closeGuide,
  GUIDE_STYLE,
  guideButton,
  HELP_HTML,
  installGuides,
} from "./guides";
import { STAGE, THEME_STYLE } from "./theme";
import { COLUMNS, TABLE_HEAD_HTML, TABLE_STYLE, Table, type Columns } from "./table";
import { type ToolInfo, fillTool, place, takeOver } from "./tools";
import {
  type ClosableTransport,
  type Header,
  type Model,
  type Reply,
  type Transport,
  ownNotice,
  textOf,
  webSocketTransport,
  widgetTransport,
} from "./transport";

export { webSocketTransport } from "./transport";
export type { ClosableTransport, Header, Reply, Transport } from "./transport";

/** What a host of the front end can be told. */
export interface Listener {
  /** The lines of a detection are drawn. */
  detected?(count: number): void;
  /**
   * A person has selected a line, or -1 for none. `values` are x1, y1, x2, y2
   * and the normal of the line.
   */
  selected?(line: number, values: number[]): void;
  /**
   * New lines have dropped the selection. `stale` says that a person had
   * selected among lines that are not these.
   */
  dropped?(stale: boolean): void;
  /** The selected line has been changed; `values` are those of `selected`. */
  moved?(line: number, values: number[]): void;
}

/** What `mount` returns: the view, for its host to act on. */
export interface Mounted {
  /**
   * Read the session anew, which something else has changed, and show its
   * lines; detect only where it has none.
   */
  reload(): void;
  /**
   * Show what another view has made of the session, without changing it.
   *
   * @param edited - Whether that view has changed lines, so that the selection
   *   stays while their number does.
   */
  sync(edited?: boolean): void;
  /** Mark a line, or none with -1, without telling the listener. */
  select(line: number): void;
  /** Stop drawing and telling; the element's content stays. */
  dispose(): void;
}

interface Layer {
  name: string;
  description: string;
}

/** The tools that have a button of their own among the lines' controls. */
const FLIPS = { "flip-normals": "Flip normals", "flip-direction": "Flip direction" };

/** The operations whose answer can hold other lines than those shown. */
const REPLACING = ["run_tool", "undo", "repeat_steps"];

/** The least and the most of the normals' length. */
const NORMAL_BOUNDS = [1, 99] as const;

/** The choices of the display that are ticked or not. */
const SWITCHES = [
  "image",
  "colors",
  "smooth",
  "lines",
  "normals",
  "marks",
  "grid",
  "behind",
] as const;

/** The values of a move, with what each slider reaches in either direction. */
const MOVES = {
  shift: { label: "shift (px)", reach: 2 },
  rotate: { label: "rotate (\u00b0)", reach: 5 },
  start: { label: "start (px)", reach: 10 },
  end: { label: "end (px)", reach: 10 },
} as const;

type MoveName = keyof typeof MOVES;

const MOVE_NAMES = Object.keys(MOVES) as MoveName[];

/** A move of the selected line that is shown and not kept yet. */
interface Move {
  line: number;
  values: Record<MoveName, number>;
  /** Whether the values have changed since the preview was asked for. */
  stale: boolean;
}

type ArrowValues = typeof ARROWS & { source: string };

/** What the arrows can show, by what a request names it. */
const ARROW_SOURCES = [
  ["gradient", "gradient"],
  ["phase", "phase"],
  ["phase_direction", "phase + direction"],
] as const;

const SPLIT = 8;
const CANVAS_WIDTH = 176;
const CANVAS_HEIGHT = 200;
const CONTROLS_WIDTH = 224;
const RESULTS_HEIGHT = 200;

/** Let a splitter resize the pane after it, using the same limits as the grid. */
function splitter(
  app: HTMLElement,
  handle: HTMLElement,
  axis: "width" | "height",
  minimum: number,
  canvasMinimum: number,
): () => void {
  const horizontal = axis === "width";
  const pane = app.querySelector<HTMLElement>(
    horizontal ? "#workspace-controls" : "#workspace-results",
  )!;
  const property = horizontal ? "--controls-size" : "--results-size";
  const size = () => horizontal ? pane.offsetWidth : pane.offsetHeight;
  const maximum = () => (horizontal ? app.clientWidth : app.clientHeight) - canvasMinimum - SPLIT;
  const update = () => {
    handle.setAttribute("aria-valuemin", String(minimum));
    handle.setAttribute("aria-valuemax", String(maximum()));
    handle.setAttribute("aria-valuenow", String(size()));
  };
  const set = (pixels: number) => {
    const next = Math.max(minimum, Math.min(maximum(), Math.round(pixels)));
    app.style.setProperty(property, `${next}px`);
    update();
  };
  const position = (event: PointerEvent) => horizontal ? event.clientX : event.clientY;
  let drag: { id: number; position: number; size: number } | null = null;
  handle.addEventListener("pointerdown", (event) => {
    if (event.button !== 0 || drag !== null) {
      return;
    }
    event.preventDefault();
    handle.focus({ preventScroll: true });
    handle.setPointerCapture(event.pointerId);
    drag = { id: event.pointerId, position: position(event), size: size() };
  });
  handle.addEventListener("pointermove", (event) => {
    if (drag?.id === event.pointerId) {
      set(drag.size + drag.position - position(event));
    }
  });
  handle.addEventListener("lostpointercapture", (event) => {
    if (drag?.id === event.pointerId) {
      drag = null;
    }
  });
  handle.addEventListener("keydown", (event) => {
    const increase = horizontal ? "ArrowLeft" : "ArrowUp";
    const decrease = horizontal ? "ArrowRight" : "ArrowDown";
    const keys: Record<string, number> = {
      [increase]: size() + 16,
      [decrease]: size() - 16,
      Home: minimum,
      End: maximum(),
    };
    if (Object.hasOwn(keys, event.key)) {
      event.preventDefault();
      set(keys[event.key]);
    }
  });
  update();
  return update;
}

const PAGE = `
<style>
${THEME_STYLE}  :host { display: block; height: 100%; }
  .app {
    display: grid;
    grid-template-columns: minmax(0, 1fr) ${SPLIT}px
      clamp(${CONTROLS_WIDTH}px, var(--controls-size, min(30%, 340px)), calc(100% - ${CANVAS_WIDTH + SPLIT}px));
    grid-template-rows: minmax(0, 1fr) ${SPLIT}px
      clamp(${RESULTS_HEIGHT}px, var(--results-size, 270px), calc(100% - ${CANVAS_HEIGHT + SPLIT}px));
    height: 100%;
    min-width: ${CANVAS_WIDTH + SPLIT + CONTROLS_WIDTH}px;
    min-height: 480px;
    font: var(--_font);
    color: var(--_text);
    background: var(--_bg);
  }
  .stage { grid-area: 1 / 1; position: relative; background: ${STAGE}; }
  .stage canvas {
    position: absolute;
    inset: 0;
    width: 100%;
    height: 100%;
    touch-action: none;
    cursor: crosshair;
  }
  .splitter {
    display: grid;
    place-items: center;
    background: var(--_sunken);
    touch-action: none;
    user-select: none;
  }
  .splitter[aria-orientation="vertical"] { grid-area: 1 / 2 / span 3; cursor: ew-resize; }
  .splitter[aria-orientation="horizontal"] { grid-area: 2 / 1; cursor: ns-resize; }
  .splitter::after { content: ""; width: 36px; height: 2px; background: var(--_muted); }
  .splitter[aria-orientation="vertical"]::after { width: 2px; height: 36px; }
  .splitter:is(:hover, :active, :focus-visible) { background: var(--_edge); }
  .splitter:focus-visible { outline: 2px solid var(--_accent); outline-offset: -2px; }
  .controls {
    grid-area: 1 / 3 / span 3;
    display: grid;
    grid-template-rows: auto clamp(156px, 30%, 204px) minmax(0, 1fr);
    min-width: 0;
    background: var(--_panel);
  }
  .controls > .tabs { margin: 6px 8px; flex-wrap: wrap; }
  .controls > .tabs button { flex: 1 0 59px; min-width: 0; font-size: 12px; }
  .controls-shared, .panel, .shown-view, .table {
    overflow: auto;
    scrollbar-gutter: stable;
    overscroll-behavior: contain;
    min-width: 0;
    overflow-wrap: anywhere;
  }
  :is(.controls-shared, .panel, .shown-view, .table):focus-visible {
    outline: 2px solid var(--_accent);
    outline-offset: -2px;
  }
  .controls-shared, .panel { padding: 6px 12px; }
  .controls-shared { border-bottom: 1px solid var(--_line); }
  .results { grid-area: 3 / 1; container-type: inline-size; min-width: 0; }
  .result-content {
    display: grid;
    grid-template-columns: minmax(380px, 5fr) minmax(0, 6fr);
    grid-template-rows: minmax(0, 1fr);
    height: 100%;
  }
  @container (width < 620px) {
    .result-content {
      grid-template-columns: minmax(0, 1fr);
      grid-template-rows: min(30%, 100px) minmax(0, 1fr);
    }
  }
  .table { min-height: 0; }
${TABLE_STYLE}
  .table :is(.head, .space) { box-sizing: border-box; min-width: 380px; }
  .table .head { position: sticky; top: 0; z-index: 1; scrollbar-gutter: auto; }
  figure { display: flex; flex-direction: column; margin: 0; min-height: 0; min-width: 0; }
  figcaption {
    padding: 0 8px;
    line-height: 20px;
    color: var(--_muted);
    border-bottom: 1px solid var(--_line);
  }
${VALUES_STYLE}${PROFILE_STYLE}
  .figure-head {
    display: grid;
    grid-template-columns: minmax(0, 1fr) 48px;
    align-items: center;
    gap: 4px;
    padding: 4px 8px 2px;
  }
  .figure-head .tabs button { min-width: 0; padding: 1px 2px; }
  .figure-head label { display: flex; align-items: center; gap: 4px; }
  .figure-head input { margin: 0; }
  .shown-view { display: flex; flex: 1; flex-direction: column; min-height: 0; }
  .shown-view > :not(canvas) { flex-shrink: 0; }
  .shown-view .position { display: flex; flex-wrap: wrap; gap: 4px 8px; }
  .shown-view .position input { min-width: 8ch; }
${SURFACE_STYLE}${EVALUATION_STYLE}
  .controls .list > * { min-width: calc(44px * var(--columns)); }
  /* without a set minimum, a canvas is no lower than its drawn shape */
  .shown-view canvas { width: 100%; flex: 1 0 100px; min-height: 100px; }
  .shown-view canvas { cursor: default; }
  .shown-view canvas.surface { cursor: grab; touch-action: none; }
  .pointer { min-height: 1.4em; font-variant-numeric: tabular-nums; }
  .controls-shared > * { margin: 0 0 8px; }
  .notices { display: flex; flex-direction: column; height: 3.4em; }
  .notices .error { overflow: auto; scrollbar-gutter: stable; }
  .notices .error:empty { display: none; }
  fieldset.plain { border: 0; padding: 0; margin: 0; min-width: 0; }
  .controls label {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    margin: 3px 0;
    overflow-wrap: anywhere;
  }
  .controls :is(input[type="number"], input[type="text"], select) {
    box-sizing: border-box;
    min-width: 0;
    max-width: 100%;
  }
  .controls input[type="number"], .controls input[type="text"] { width: 90px; }
  .controls select { width: min(160px, 60%); flex-shrink: 0; }
  .controls label > input[type="checkbox"] { flex: none; }
  input[type="file"] { display: block; max-width: 100%; }
  .error { color: var(--_danger); overflow-wrap: anywhere; }
  [hidden] { display: none !important; }
  .panel > * { margin: 0 0 8px; }
  .hint { color: var(--_muted); }
  .slider {
    display: grid;
    grid-template-columns: 13ch minmax(0, 1fr) 5ch;
    align-items: center;
    gap: 6px;
    margin: 3px 0;
  }
  .slider input { width: 100%; min-width: 0; margin: 0; }
  .slider output { text-align: right; font-variant-numeric: tabular-nums; }
  .buttons.narrow { gap: 4px; }
  .buttons.narrow button { padding-inline: 4px; }
  .properties { display: grid; grid-template-columns: auto minmax(0, 1fr); }
  .properties { gap: 0 8px; margin: 4px 0; font-variant-numeric: tabular-nums; }
  .properties dt { color: var(--_muted); }
  .properties dd { margin: 0; }
  .move {
    display: grid;
    grid-template-columns: 8ch minmax(0, 1fr) 62px;
    align-items: center;
    gap: 6px;
    margin: 3px 0;
  }
  .move input[type="range"] { width: 100%; min-width: 0; margin: 0; }
  .controls .move input[type="number"] { width: 100%; box-sizing: border-box; }
  .buttons { display: flex; flex-wrap: wrap; gap: 6px; margin: 6px 0 2px; }
  .steps { max-height: 8.5em; overflow: auto; margin: 2px 0; padding-left: 3ch; }
  textarea {
    box-sizing: border-box;
    width: 100%;
    font: 11px ui-monospace, monospace;
    white-space: pre;
    resize: vertical;
  }
  .description { margin: 2px 0 6px; white-space: pre-line; color: var(--_muted); }
  .tools fieldset { margin: 0 0 8px; min-width: 0; }
  .controls .tools input[type="checkbox"],
  .controls .line-tools input[type="checkbox"] { margin: 0; }
  .controls label.check { justify-content: flex-start; gap: 6px; }
  .controls label.check input { margin: 0; }
  .swatch { width: 14px; height: 3px; background: #00ccff; }
${GUIDE_STYLE}
  .switches { display: flex; flex-wrap: wrap; gap: 0 12px; }
  .view, .arrow-switch { display: flex; align-items: center; gap: 0 8px; }
  .view { flex-wrap: wrap; }
  .view > label:first-child { flex: 1 0 128px; }
  .controls .view select { flex: 1; min-width: 0; }
  .pointer { color: var(--_muted); }
  .panel > [data-testid="detect"] { width: 100%; padding: 6px; }
  [data-testid="status"] {
    display: flex;
    align-items: center;
    gap: 8px;
    font-variant-numeric: tabular-nums;
  }
  [data-testid="status"]::before {
    content: "";
    flex: none;
    width: 8px;
    height: 8px;
    background: #1a9d55;
    border-radius: 50%;
  }
  [data-testid="status"][data-generation="0"]::before { background: var(--_edge); }
  [data-testid="status"][data-busy="true"]::before {
    background: #e8930c;
    animation: busy 0.8s ease-in-out infinite alternate;
  }
  @keyframes busy { to { opacity: 0.25; } }
  @media (prefers-reduced-motion: reduce) {
    [data-testid="status"]::before { animation: none !important; }
  }
</style>
<div class="app">
  <div class="stage"><canvas data-testid="canvas"></canvas></div>
  <div class="splitter" role="separator" aria-orientation="horizontal" tabindex="0"
    aria-label="Results height" aria-controls="workspace-results" data-testid="split-results"></div>
  <div class="results" id="workspace-results">
    <div class="result-content">
      <div class="table" data-testid="table" tabindex="0" role="region" aria-label="Line table">
${TABLE_HEAD_HTML}      </div>
      <figure>
        <div class="figure-head">
          <div class="tabs" role="tablist" aria-label="Of the selected line">
            <button type="button" role="tab" id="show-profile" aria-controls="view-profile"
              aria-selected="true" data-testid="show-profile">Profile</button>
            <button type="button" role="tab" id="show-surface" aria-controls="view-surface"
              aria-selected="false" tabindex="-1" data-testid="show-surface">Surface</button>
          </div>
          <label data-testid="full-switch">
            <input type="checkbox" data-testid="full"> full
          </label>
        </div>
        <div class="shown-view" role="tabpanel" tabindex="0" id="view-profile"
          aria-labelledby="show-profile">
${PROFILE_HTML}        </div>
        <div class="shown-view" role="tabpanel" tabindex="0" id="view-surface"
          aria-labelledby="show-surface" hidden>
${SURFACE_HTML}        </div>
      </figure>
    </div>
  </div>
  <div class="splitter" role="separator" aria-orientation="vertical" tabindex="0"
    aria-label="Controls width" aria-controls="workspace-controls" data-testid="split-controls"></div>
  <div class="controls" id="workspace-controls">
    <div class="tabs" role="tablist" aria-label="What to do">
      <button type="button" role="tab" id="tab-detect" aria-controls="panel-detect"
        aria-selected="true" data-testid="tab-detect">Detect</button>
      <button type="button" role="tab" id="tab-lines" aria-controls="panel-lines"
        aria-selected="false" tabindex="-1" data-testid="tab-lines">Lines</button>
      <button type="button" role="tab" id="tab-tools" aria-controls="panel-tools"
        aria-selected="false" tabindex="-1" data-testid="tab-tools">Tools</button>
      <button type="button" role="tab" id="tab-evaluate" aria-controls="panel-evaluate"
        aria-selected="false" tabindex="-1" data-testid="tab-evaluate">Evaluate</button>
    </div>
    <div class="controls-shared" role="region" aria-label="Shared controls" tabindex="0">
      <input type="file" accept="image/*" aria-label="Image" data-testid="file">
      <label data-testid="example-label" hidden>
        example <select data-testid="example"></select>
      </label>
      <div class="view">
        <label>shown <select data-testid="layer"></select></label>
        <div class="arrow-switch">
          <label class="check"><input type="checkbox" data-testid="arrows"> arrows</label>
          ${guideButton("arrows")}
        </div>
      </div>
      <div class="notices">
        <div data-testid="status" data-busy="false" data-generation="0">
          Choose an image or drop one here.
        </div>
        <div class="error" role="alert" tabindex="0" data-testid="error"></div>
      </div>
      <fieldset data-testid="arrow-values" hidden><legend>Arrows</legend></fieldset>
      <details data-testid="display">
        <summary data-testid="display-summary">Display</summary>
        <div class="switches">
          <label class="check"><input type="checkbox" data-testid="show-image"> image</label>
          <label class="check">
            <input type="checkbox" data-testid="show-colors"> in color
          </label>
          <label class="check">
            <input type="checkbox" data-testid="show-smooth"> smooth
          </label>
          <label class="check"><input type="checkbox" data-testid="show-lines"> lines</label>
          <label class="check">
            <input type="checkbox" data-testid="show-normals"> normals
          </label>
          <label class="check"><input type="checkbox" data-testid="show-marks"> marks</label>
          <label class="check"><input type="checkbox" data-testid="show-grid"> grid</label>
          <label class="check">
            <input type="checkbox" data-testid="show-behind"> grid behind
          </label>
        </div>
        <label>colors <select data-testid="color-map"></select></label>
        <label>line color <input type="color" data-testid="line-color"></label>
        <div data-testid="display-values"></div>
        <div class="buttons">
          <button type="button" data-testid="fit-image">Fit image</button>
          <button type="button" data-testid="zoom-line" disabled>Zoom to line</button>
        </div>
      </details>
${HELP_HTML}      <div class="pointer" data-testid="pointer"></div>
    </div>
    <div class="panel" role="tabpanel" tabindex="0" id="panel-detect" aria-labelledby="tab-detect"
      data-testid="panel-detect">
      <button type="button" class="primary" data-testid="detect">Detect</button>
      <fieldset data-testid="preprocessing"><legend>Preprocessing</legend></fieldset>
      <fieldset>
        <legend>Detector ${guideButton("detector")}</legend>
        <label>detector <select data-testid="detector"></select></label>
        <label>preset <select data-testid="preset"></select></label>
        <button type="button" data-testid="reset-parameters">Reset parameters</button>
        <details data-testid="tune">
          <summary data-testid="tune-summary">Profile</summary>
          <div class="guide-row">How the sliders work ${guideButton("profile-sliders")}</div>
          <fieldset class="plain" data-testid="tune-controls">
            <div data-testid="tune-sliders"></div>
            <div class="buttons narrow">
              <button type="button" data-testid="tune-auto" disabled>Auto from image</button>
              <button type="button" data-testid="tune-apply">Apply</button>
              <button type="button" data-testid="tune-reset">Reset</button>
            </div>
          </fieldset>
          <dl class="properties" data-testid="tune-properties"></dl>
        </details>
        <fieldset class="plain" data-testid="parameters"></fieldset>
      </fieldset>
    </div>
    <div class="panel" role="tabpanel" tabindex="0" id="panel-lines" aria-labelledby="tab-lines"
      data-testid="panel-lines" hidden>
      <label>table columns <select data-testid="columns"></select></label>
      <p class="hint" data-testid="lines-hint">
        Select a line in the image or the table to change it.
      </p>
      <fieldset data-testid="move">
        <legend><span data-testid="move-legend">Selected line</span>
          ${guideButton("lines")}</legend>
        <div class="buttons">
          <button type="button" class="primary" data-testid="keep">Keep</button>
          <button type="button" data-testid="reset">Reset</button>
        </div>
      </fieldset>
      <div class="buttons">
        <button type="button" data-testid="flip-normals">Flip normals</button>
        <button type="button" data-testid="flip-direction">Flip direction</button>
      </div>
      <div class="line-tools" data-testid="line-tools"></div>
      <fieldset>
        <legend>Steps</legend>
        <ol class="steps" data-testid="steps"></ol>
        <div class="buttons">
          <button type="button" data-testid="undo">Undo</button>
          <button type="button" data-testid="repeat" hidden></button>
        </div>
        <label class="check">
          <input type="checkbox" data-testid="show-before">
          Show before <span class="swatch"></span>
        </label>
        <p class="hint">
          A new detection discards the steps. The tool steps can then be repeated.
        </p>
      </fieldset>
      <div class="buttons">
        <button type="button" data-testid="csv">Save CSV</button>
        <button type="button" data-testid="script">Python script</button>
      </div>
      <div data-testid="script-view" hidden>
        <textarea readonly rows="10" aria-label="Python script"
          data-testid="script-text"></textarea>
        <button type="button" data-testid="copy">Copy</button>
      </div>
    </div>
    <div class="panel" role="tabpanel" tabindex="0" id="panel-tools" aria-labelledby="tab-tools"
      data-testid="panel-tools" hidden>
      <p class="hint" data-testid="no-tools">
        No tool is added. In a notebook, <code>widget.session.add_tool(...)</code>
        adds one; the web server offers the tools of each installed package that
        declares some.
      </p>
      <div class="tools" data-testid="tools"></div>
    </div>
    <div class="panel" role="tabpanel" tabindex="0" id="panel-evaluate"
      aria-labelledby="tab-evaluate" data-testid="panel-evaluate" hidden>
${EVALUATION_HTML}    </div>
  </div>
</div>
`;

/** One analyzer: the elements and what is known of the session. */
class Viewer {
  private readonly canvas: Canvas;
  private readonly status: HTMLElement;
  private readonly button: HTMLButtonElement;
  private readonly error: HTMLElement;
  private hasImage = false;
  /** Whether the shown image is no longer the prepared one. */
  private imageStale = false;
  /** Whether the lines shown may not be those of the latest settings. */
  private wanted = false;
  private detecting = false;
  /** Pictures that are being fetched to be shown. */
  private fetching = 0;
  /** Changes of the detector that are not answered yet. */
  private switching = 0;
  /** Whether the chosen detector has presets. */
  private presetOffered = false;
  /** Whether the chosen detector has a profile. */
  private profileOffered = false;
  private sliders: Sliders = { ...FIRST_SLIDERS };
  /** The values suggested for the image, while it is known what they are. */
  private suggested: Sliders | null = null;
  private readonly analysis: Latest<Wanted>;
  private display: Display = { ...DISPLAY };
  /** Whether the next detection that succeeds outdates the error shown. */
  private errorPasses = false;
  /** Changes of the session that are not answered yet. */
  private pending = 0;
  private generation = 0;
  private parameters: Parameter[] = [];
  private preprocessing: Preprocessing = {
    scale: 1,
    noise: 0,
    blur: 0,
    interpolation: "linear",
  };
  /** The names the parameter controls were built for. */
  private built = "";
  private readonly detector: HTMLSelectElement;
  private readonly preset: HTMLSelectElement;
  private readonly layer: HTMLSelectElement;
  private readonly table: Table;
  private readonly workspaceSize: ResizeObserver;
  private readonly pointer: HTMLElement;
  private readonly profile: ProfileView;
  private lines: Float64Array = new Float64Array();
  private selected = -1;
  /** Whether a person has selected a line among the lines that are shown. */
  private picked = false;
  /** What a person wants to see: "image" or a layer's name. */
  private shown = "image";
  /** What the canvas shows, "" while that is out of date. */
  private drawn = "";
  /** Whether the session holds the lines of the last detection. */
  private detected = false;
  private prepared: Gray | null = null;
  /** Whether the image has colors, and whether they are on the canvas. */
  private colored = false;
  private colorsShown = -1;
  private hover: { x: number; y: number } | null = null;
  private reading = false;
  /** The move of the selected line that is not kept yet. */
  private move: Move | null = null;
  /**
   * Where the selected line is drawn, where not where it is: its end points and,
   * of a previewed move, its normal there.
   */
  private preview: number[] | null = null;
  /** Whether a preview is being asked for. */
  private previewing = false;
  /** Whether the error shown is that of a refused preview. */
  private previewFailed = false;
  /** Changes of lines that are not answered yet. */
  private editing = 0;
  /**
   * Runs and repetitions of tools and undos among them: what they answer can be
   * other lines, so until then nothing may name a line by the number it has on
   * the screen.
   */
  private replacing = 0;
  /** The names of the session's steps, the oldest first. */
  private steps: string[] = [];
  /** The names of the tool steps the session can run again. */
  private repeatable: string[] = [];
  /** Counts the earlier lines asked for, so that a late answer is dropped. */
  private earlier = 0;
  /** The controls of each tool that is shown, and what they were built from. */
  private tools = new Map<string, { built: string; box: HTMLElement }>();
  /** What the tools show besides lines. */
  private readonly results: ToolResults;
  /** Counts the prepared images, to tell what belongs to which. */
  private version = 0;
  private arrowValues: ArrowValues = { ...ARROWS, source: "gradient" };
  /** Whether a change told of is being read. */
  private syncing = false;
  /** Whether such a read is due, and if so whether it keeps the selection. */
  private syncDue: boolean | null = null;
  /** The arrows that are drawn: their key and their values. */
  private arrowsShown: { key: string; values: ArrowValues } | null = null;
  private readonly arrows: Latest<Wanted & { values: ArrowValues }>;
  private readonly evaluation: Evaluation;
  private readonly comparing: Compare;
  private readonly surface: SurfaceView;

  constructor(
    private readonly root: ShadowRoot,
    private readonly transport: Transport,
    private listener: Listener,
  ) {
    this.canvas = new Canvas(this.find("canvas"));
    this.status = this.find("status");
    this.button = this.find("detect");
    this.error = this.find("error");
    this.detector = this.find("detector");
    this.preset = this.find("preset");
    this.layer = this.find("layer");
    this.pointer = this.find("pointer");
    this.table = new Table(this.find("table"), this.find("table-head"));
    const app = root.querySelector<HTMLElement>(".app")!;
    const sizesChanged = [
      splitter(app, this.find("split-controls"), "width", CONTROLS_WIDTH, CANVAS_WIDTH),
      splitter(app, this.find("split-results"), "height", RESULTS_HEIGHT, CANVAS_HEIGHT),
    ];
    this.workspaceSize = new ResizeObserver(() => sizesChanged.forEach((update) => update()));
    this.workspaceSize.observe(app);
    const style = document.createElement("style");
    style.textContent = RESULTS_STYLE;
    root.append(style);
    const marks = new MarksLayer(root.querySelector<HTMLElement>(".stage")!);
    this.results = new ToolResults(
      {
        ask: (header) => this.ask(header),
        busy: (change) => this.countFetching(change),
        settled: () => this.changeable(),
        selected: () => this.selected,
      },
      marks,
    );
    this.canvas.drawn = (...view) => marks.place(...view);
    this.layer.addEventListener("change", () => {
      this.shown = this.layer.value;
      void this.showPicture();
    });
    this.table.clicked = (line) => this.select(line, "table");
    this.canvas.clicked = (x, y, reach, grabbed) => this.pick(x, y, reach, grabbed);
    // a line that is hidden is not to be dragged
    this.canvas.grabbable = () =>
      this.display.lines && this.editable() ? this.shownEnds() : null;
    this.canvas.dragStarted = () => this.keep();
    this.canvas.dragged = (line, ends) => this.setLine(line, ends);
    this.arrows = this.followArrows();
    this.analysis = this.followAnalysis();
    this.surface = new SurfaceView((name) => this.find(name), {
      ask: (header) => this.ask(header),
      selected: () => this.selected,
      lines: () => this.lines,
      move: () =>
        this.move !== null && this.move.line === this.selected ? this.move.values : null,
      version: () => this.version,
      generation: () => this.generation,
      open: () => this.surfaceOpen(),
      busy: () => this.busy(),
      moveRefused: () => this.moveRefused(),
      report: (error) => this.report(error, false),
      clearError: () => (this.error.textContent = ""),
      countFetching: (change) => this.countFetching(change),
    });
    this.profile = new ProfileView((name) => this.find(name), {
      ask: (header) => this.ask(header),
      selected: () => this.selected,
      lines: () => this.lines,
      ends: () => this.shownEnds(),
      layer: () => this.drawn,
      move: () =>
        this.move !== null && this.move.line === this.selected ? this.move.values : null,
      version: () => this.version,
      generation: () => this.generation,
      covered: () => this.surfaceOpen(),
      busy: () => this.busy(),
      moveRefused: () => this.moveRefused(),
      report: (error) => this.report(error, true),
      countFetching: (change) => this.countFetching(change),
      mark: (ends) => this.canvas.setMark(ends),
    });
    this.evaluation = new Evaluation({
      find: (name) => this.find(name),
      ask: (header, buffers) => this.ask(header, buffers),
      report: (error) => this.report(error, false),
      clearError: () => (this.error.textContent = ""),
      busy: (change) => this.countFetching(change),
      canvas: this.canvas,
      lines: () => this.lines,
      // the lines shown are the session's, and no request is about to change them
      settled: () => this.changeable() && this.editing === 0,
      selected: () => this.selected,
      select: (line) => this.select(line, "list"),
    });
    this.buildSliders();
    this.buildDisplay();
    this.buildArrows();
    this.comparing = new Compare({
      root,
      ask: (header) => this.ask(header),
      apply: (requests) => this.applySettings(requests),
      draw: (name, parts) => this.canvas.setExtra(name, parts),
      // the graph is of the lines as the session holds them
      settled: () => this.changeable() && this.editing === 0,
    });
    this.buildTabs();
    this.buildMove();
    this.buildActions();
    this.canvas.hovered = (pixel) => {
      this.hover = pixel;
      void this.readPointer();
    };
    this.detector.addEventListener("change", () => void this.setDetector());
    this.preset.addEventListener("change", () => void this.applyPreset());
    this.button.addEventListener("click", () => {
      this.dropMove();
      this.error.textContent = "";
      this.wanted = true;
      void this.detectWhenDue();
    });
    const preprocessing = this.find("preprocessing");
    for (const [name, step] of Object.entries(PREPROCESSING)) {
      const input = control(preprocessing, name, name, "number", (value) => {
        void this.setPreprocessing(name, value);
      });
      input.step = String(step);
    }
    const scaling = document.createElement("select");
    scaling.dataset.testid = "interpolation";
    scaling.append(...SCALINGS.map((name) => new Option(name)));
    scaling.addEventListener("change", () => {
      void this.setPreprocessing("interpolation", scaling.value);
    });
    const scalingLabel = document.createElement("label");
    scalingLabel.append("scaling", scaling);
    preprocessing.append(scalingLabel);
    const example = this.find<HTMLSelectElement>("example");
    example.addEventListener("change", () => {
      const name = example.value;
      example.value = ""; // the same one can be chosen again
      if (name !== "") {
        void this.loadExample(name);
      }
    });
    this.find("reset-parameters").addEventListener("click", () => {
      void this.resetParameters();
    });
    const columns = this.find<HTMLSelectElement>("columns");
    columns.append(
      ...(Object.keys(COLUMNS) as Columns[]).map((name) => new Option(name)),
    );
    columns.addEventListener("change", () => {
      this.table.setColumns(columns.value as Columns, this.find("table-head"));
    });

    const file = this.find<HTMLInputElement>("file");
    file.addEventListener("change", () => {
      const chosen = file.files?.[0];
      if (chosen !== undefined) {
        void this.load(chosen);
      }
      file.value = ""; // the same file can be chosen again
    });
    app.addEventListener("dragover", (event) => event.preventDefault());
    app.addEventListener("drop", (event) => {
      event.preventDefault();
      const dropped = event.dataTransfer?.files[0];
      if (dropped !== undefined) {
        void this.load(dropped);
      }
    });
    this.showEditing();
    void this.read("show");
  }

  /**
   * Read what a session offers and what it is set to, and the image it holds if
   * it holds one.
   *
   * @param how - "show" shows the session's lines and detects where it has
   *   none; "sync" shows them without ever detecting, and "edited" does so
   *   keeping the selection while their number stays.
   */
  private async read(how: "show" | "sync" | "edited"): Promise<void> {
    this.evaluation.outdate(); // another host of the session may have changed it
    const requests = async () => {
      const [
        detector,
        preprocessing,
        parameters,
        layers,
        tools,
        picture,
        found,
        kept,
        examples,
      ] =
        await Promise.all([
          this.ask({ op: "detector" }),
          this.ask({ op: "preprocessing" }),
          this.ask({ op: "parameters" }),
          this.ask({ op: "layers" }),
          this.ask({ op: "tools" }),
          // refused where no image is loaded, which is no error here
          this.transport.request({ op: "prepared_image" }),
          this.ask({ op: "lines" }),
          this.ask({ op: "tool_results" }),
          this.ask({ op: "examples" }),
        ]);
      this.offerExamples(examples.header.examples as { name: string; truth: boolean }[]);
      if (picture.header.status === "ok") {
        this.hasImage = true;
        this.colored = picture.header.colored === true;
        const prepared = grayOf(picture, 0);
        // where the image is not shown, the one held can be older than what the
        // arrows were computed from
        if (this.imageStale || !sameGray(this.prepared, prepared)) {
          this.imageChanged();
        }
        this.prepared = prepared;
        this.imageStale = false;
        this.drawn = "";
        // the colors can differ where the gray values do not
        this.colorsShown = -1;
        if (!this.colored) {
          this.canvas.setColors(null);
        }
      }
      this.offer(layers.header.layers as Layer[]);
      this.showTools(tools.header.tools as ToolInfo[]);
      const names = detector.header.detectors as string[];
      this.detector.replaceChildren(...names.map((name) => new Option(name)));
      this.detector.value = String(detector.header.detector);
      this.offerChosen(detector.header);
      this.preprocessing = preprocessing.header.preprocessing as Preprocessing;
      this.parameters = parameters.header.parameters as Parameter[];
      if (!this.hasImage) {
        return;
      }
      if (how === "show" && found.header.lines === null) {
        this.wanted = true;
      } else {
        this.showFound(found, how === "edited");
        this.results.read(kept);
      }
    };
    await this.change(requests, false);
  }

  /** Show the lines the session holds, of an answer to `lines`. */
  private showFound(found: Reply, edited: boolean): void {
    this.detected = found.header.lines !== null;
    this.showHistory(found.header);
    // a layer is fetched once nothing is unanswered
    if (this.shown === "image" || !this.detected) {
      this.canvas.setImage(this.prepared!, "image");
      this.drawn = "image";
    }
    const lines = this.detected
      ? new Float64Array(found.buffers[0])
      : new Float64Array();
    if (edited && this.detected) {
      // another view has changed the line the move was for, or its number
      if (this.move !== null && !sameRow(this.lines, lines, this.move.line)) {
        this.dropMove();
      }
      this.showEdited(lines);
    } else {
      this.showLines(lines);
    }
    this.showCount(this.detected ? "" : "No lines yet.");
    if (this.detected && !edited) {
      this.listener.detected?.(this.lines.length / 6);
    }
  }

  reload(): void {
    this.dropMove();
    void this.read("show");
  }

  sync(edited: boolean): void {
    // a selection is kept only where every change since the last read lets it
    this.syncDue = edited && (this.syncDue ?? true);
    if (!this.syncing) {
      void this.follow();
    }
  }

  /** Read the session until no change has been told of during the last read. */
  private async follow(): Promise<void> {
    this.syncing = true;
    while (this.syncDue !== null) {
      const edited = this.syncDue;
      this.syncDue = null;
      try {
        await this.read(edited ? "edited" : "sync");
      } catch (error) {
        this.report(error, false);
      }
    }
    this.syncing = false;
  }

  /** Mark a line for the host, which is not told of it. */
  choose(line: number): void {
    const known = Number.isInteger(line) && line >= 0 && line < this.lines.length / 6;
    // another line that the host names replaces what a person has selected
    if (line >= 0 && line !== this.selected) {
      this.picked = false;
    }
    // without a selection the lines are others, or about to be
    if (!known && this.selected >= 0) {
      this.dropMove();
    }
    if ((known ? line : -1) !== this.selected) {
      this.mark(known ? line : -1, "host");
    }
  }

  dispose(): void {
    this.listener = {};
    this.workspaceSize.disconnect();
    this.comparing.dispose();
    this.canvas.dispose();
  }

  /** Change the settings as the tab `Compare` asks, then show them anew. */
  private async applySettings(requests: Header[]): Promise<void> {
    this.dropMove();
    this.preset.value = "";
    let failure: unknown;
    try {
      for (const request of requests) {
        await this.ask(request);
      }
    } catch (error) {
      failure = error;
    }
    // reads the settings and detects where the change has dropped the lines
    await this.read("show");
    if (failure !== undefined) {
      this.report(failure, false);
    }
  }

  private async setDetector(): Promise<void> {
    this.dropMove();
    const name = this.detector.value;
    this.preset.value = "";
    // the controls are the old detector's until the new one has answered
    this.switching += 1;
    this.holdControls();
    await this.change(async () => {
      try {
        const [chosen, parameters, layers] = await Promise.all([
          this.ask({ op: "set_detector", detector: name }),
          this.ask({ op: "parameters" }),
          this.ask({ op: "layers" }),
        ]);
        this.offerChosen(chosen.header);
        this.offer(layers.header.layers as Layer[]);
        this.parameters = parameters.header.parameters as Parameter[];
      } finally {
        this.switching -= 1;
        if (this.switching === 0) {
          this.showValues();
        }
        this.holdControls();
      }
    });
  }

  /**
   * Offer what the chosen detector has, as an answer about the detector states.
   *
   * @param header - Holds `presets` and `profile`.
   */
  private offerChosen(header: Header): void {
    const presets = header.presets as string[];
    this.preset.replaceChildren(
      new Option("choose a preset", ""),
      ...presets.map((name) => new Option(name)),
    );
    this.presetOffered = presets.length > 0;
    this.profileOffered = header.profile === true;
    this.holdControls();
  }

  /**
   * Disable what the detector lacks, and what sets its values while the
   * detector changes.
   */
  private holdControls(): void {
    const held = this.switching > 0;
    this.preset.disabled = held || !this.presetOffered;
    this.find<HTMLFieldSetElement>("parameters").disabled = held;
    this.find<HTMLButtonElement>("reset-parameters").disabled = held;
    this.find<HTMLFieldSetElement>("tune-controls").disabled =
      held || !this.profileOffered;
  }

  /** Add the sliders of the detector's profile and wire its buttons. */
  private buildSliders(): void {
    buildSliderRows(this.find("tune-sliders"), (name, value) => {
      this.sliders[name] = value;
      this.showSliders();
    });
    this.showSliders();
    this.showAnalysis(null);
    this.find("tune-auto").addEventListener("click", () => {
      this.sliders = { ...(this.suggested ?? this.sliders) };
      this.showSliders();
    });
    this.find("tune-reset").addEventListener("click", () => {
      this.sliders = { ...FIRST_SLIDERS };
      this.showSliders();
    });
    this.find("tune-apply").addEventListener("click", () => void this.applyProfile());
    this.find("tune").addEventListener("toggle", () => this.showProperties());
  }

  private showSliders(): void {
    showSliderValues((name) => this.find(name), this.sliders);
  }

  private async applyProfile(): Promise<void> {
    this.dropMove();
    this.preset.value = "";
    await this.change(async () => {
      const reply = await this.ask({ op: "apply_profile", ...this.sliders });
      this.parameters = reply.header.parameters as Parameter[];
    });
  }

  /**
   * State the image's properties where the profile is open. While a change or a
   * detection is unanswered, what follows it does so.
   */
  private showProperties(): void {
    if (!this.busy() || !this.find<HTMLDetailsElement>("tune").open) {
      void this.analysis.update();
    }
  }

  private followAnalysis(): Latest<Wanted> {
    return new Latest({
      want: () => {
        if (!this.find<HTMLDetailsElement>("tune").open || !this.hasImage) {
          return null;
        }
        return { header: { op: "suggest_profile" }, key: String(this.version) };
      },
      ask: (header) => this.ask(header),
      show: (reply) => this.showAnalysis(reply.header),
      clear: () => this.showAnalysis(null),
      fail: (error) => {
        this.showAnalysis(null);
        this.report(error, false);
      },
      busy: (change) => this.countFetching(change),
    });
  }

  /** State the properties of an answer to `suggest_profile`, or none. */
  private showAnalysis(found: Header | null): void {
    this.suggested = found && suggestedSliders(found);
    this.find<HTMLButtonElement>("tune-auto").disabled = found === null;
    this.find("tune-properties").replaceChildren(...propertyItems(found));
  }

  /** Offer the image and the detector's layers to be shown. */
  private offer(layers: Layer[]): void {
    const options = layers.map(({ name, description }) => {
      const option = new Option(name);
      option.title = description;
      return option;
    });
    this.layer.replaceChildren(new Option("image"), ...options);
    if (!layers.some((layer) => layer.name === this.shown)) {
      this.shown = "image";
    }
    this.layer.value = this.shown;
  }

  private async applyPreset(): Promise<void> {
    const preset = this.preset.value;
    if (preset === "") {
      return;
    }
    this.dropMove();
    await this.change(async () => {
      try {
        const reply = await this.ask({ op: "apply_preset", preset });
        this.parameters = reply.header.parameters as Parameter[];
      } catch (error) {
        this.preset.value = "";
        throw error;
      }
    });
  }

  private async resetParameters(): Promise<void> {
    this.dropMove();
    this.preset.value = "";
    await this.change(async () => {
      const reply = await this.ask({ op: "reset_parameters" });
      this.parameters = reply.header.parameters as Parameter[];
    });
  }

  private async setParameter(name: string, value: unknown): Promise<void> {
    this.dropMove();
    this.preset.value = "";
    await this.change(async () => {
      try {
        const reply = await this.ask({ op: "set_parameters", values: { [name]: value } });
        this.parameters = reply.header.parameters as Parameter[];
      } catch (error) {
        // the control has to show the value that is still in use
        const reply = await this.ask({ op: "parameters" });
        this.parameters = reply.header.parameters as Parameter[];
        throw error;
      }
    });
  }

  private async setPreprocessing(name: string, value: unknown): Promise<void> {
    this.dropMove();
    await this.change(async () => {
      try {
        const reply = await this.ask({ op: "set_preprocessing", [name]: value });
        this.preprocessing = reply.header.preprocessing as Preprocessing;
        this.imageStale = true;
        this.drawn = "";
        this.imageChanged();
      } catch (error) {
        const reply = await this.ask({ op: "preprocessing" });
        this.preprocessing = reply.header.preprocessing as Preprocessing;
        throw error;
      }
    });
  }

  /** Let the controls show the values the session last stated. */
  private showValues(): void {
    for (const name of Object.keys(PREPROCESSING) as (keyof Preprocessing)[]) {
      show(this.find(name), this.preprocessing[name]);
    }
    show(this.find("interpolation"), this.preprocessing.interpolation);
    this.built = showParameters(
      this.find("parameters"),
      this.parameters,
      this.built,
      (name, value) => void this.setParameter(name, value),
    );
    const detectors = [...this.detector.options].map((option) => option.value);
    this.comparing.offer(detectors, this.detector.value, this.parameters);
  }

  private find<T extends HTMLElement>(name: string): T {
    return this.root.querySelector<T>(`[data-testid="${name}"]`)!;
  }

  /** Send a request; a refused one throws the core's message. */
  private async ask(header: Header, buffers?: readonly ArrayBuffer[]): Promise<Reply> {
    const reply = await this.transport.request(header, buffers);
    if (reply.header.status === "error") {
      throw new Error(String(reply.header.error));
    }
    return reply;
  }

  /**
   * Show an error.
   *
   * @param error - What went wrong.
   * @param passes - Whether a detection that succeeds later outdates it, as it
   *   does not for a refused change.
   */
  private report(error: unknown, passes: boolean): void {
    this.error.textContent = error instanceof Error ? error.message : String(error);
    this.errorPasses = passes;
    this.previewFailed = false; // a preview's caller sets it again
  }

  /** Save the lines as the session writes them. */
  private async saveCsv(): Promise<void> {
    try {
      const reply = await this.ask({ op: "csv" });
      save("lines.csv", textOf(reply), "text/csv");
    } catch (error) {
      this.report(error, false);
    }
  }

  private async load(file: File): Promise<void> {
    this.dropMove();
    await this.change(async () => {
      await this.ask({ op: "load_image" }, [await file.arrayBuffer()]);
      this.showLoaded();
    });
  }

  /** Load an example image, and the ground truth it comes with. */
  private async loadExample(name: string): Promise<void> {
    this.dropMove();
    await this.change(async () => {
      await this.ask({ op: "load_example", name });
      this.evaluation.outdate(); // an example can come with ground truth
      this.showLoaded();
    });
  }

  /** Take over that the session holds another image. */
  private showLoaded(): void {
    this.hasImage = true;
    this.canvas.loaded();
    this.imageStale = true;
    this.drawn = "";
    this.imageChanged();
  }

  /** Offer the examples there are, those with ground truth marked so. */
  private offerExamples(examples: { name: string; truth: boolean }[]): void {
    const select = this.find<HTMLSelectElement>("example");
    select.replaceChildren(
      new Option("choose an example", ""),
      ...examples.map(
        ({ name, truth }) =>
          new Option(truth ? `${name} (with ground truth)` : name, name),
      ),
    );
    this.find("example-label").hidden = examples.length === 0;
  }

  /**
   * Change the session, then detect with what has become of it.
   *
   * @param requests - Sends the change and reads its answers.
   * @param detects - Whether a detection follows; not where nothing changed.
   */
  private async change(
    requests: () => Promise<void>,
    detects = true,
  ): Promise<void> {
    this.error.textContent = "";
    this.pending += 1;
    this.showBusy();
    try {
      await requests();
      this.wanted ||= detects;
    } catch (error) {
      this.report(error, false);
    } finally {
      this.pending -= 1;
      if (this.pending === 0) {
        this.showValues();
      }
      void this.detectWhenDue();
    }
  }

  /** Detect, unless a detection or a change is unanswered: they call again. */
  private async detectWhenDue(): Promise<void> {
    if (!this.detecting && this.pending === 0 && this.wanted) {
      this.wanted = false;
      if (this.hasImage) {
        this.detecting = true;
        this.showBusy();
        try {
          await this.detect();
        } catch (error) {
          this.report(error, true);
        }
        this.detecting = false;
        void this.detectWhenDue();
        return;
      }
    }
    this.showBusy();
    void this.showPicture();
    void this.showColors();
    this.showArrows();
    this.showProperties();
    this.evaluation.update();
    this.results.update();
    this.comparing.update();
  }

  private busy(): boolean {
    return this.detecting || this.pending > 0 || this.wanted;
  }

  private showBusy(): void {
    this.status.dataset.busy = String(
      this.busy() || this.fetching > 0 || this.editing > 0 || this.previewing,
    );
    this.button.textContent = this.detecting ? "Detecting..." : "Detect";
    this.showEditing();
  }

  /** Detect once and draw the lines together with the image they belong to. */
  private async detect(): Promise<void> {
    const started = performance.now();
    const name = this.shown;
    const layers = name === "image" ? [] : [name];
    const picture = name === "image" && this.imageStale ? this.preparedImage() : null;
    const [image, detection, history] = await Promise.allSettled([
      picture,
      this.ask({ op: "detect", layers }),
      // what a detection answers does not say which steps can be repeated
      this.ask({ op: "steps" }),
    ]);
    this.detected = detection.status === "fulfilled";
    if (this.detected && this.errorPasses) {
      this.error.textContent = "";
    }
    const lines =
      detection.status === "fulfilled"
        ? new Float64Array(detection.value.buffers[0])
        : new Float64Array();
    if (detection.status === "fulfilled" && name !== "image") {
      this.canvas.setImage(grayOf(detection.value, 1), name);
      this.drawn = name;
    } else if (name === "image" && image.status === "fulfilled" && this.prepared) {
      this.canvas.setImage(this.prepared, name);
      this.drawn = name;
    } else {
      this.drawn = "";
    }
    // a detection starts over
    this.showHistory(
      history.status === "fulfilled"
        ? history.value.header
        : { steps: [], repeatable: [] },
    );
    this.showLines(lines);
    const time = Math.round(performance.now() - started);
    this.showCount(this.detected ? ` in ${time} ms` : "Detection failed.");
    if (this.detected) {
      this.listener.detected?.(lines.length / 6);
    }
    if (image.status === "rejected") {
      throw image.reason;
    }
    if (detection.status === "rejected") {
      throw detection.reason;
    }
  }

  /** Draw other lines and list them; the selection is of the old ones. */
  private showLines(lines: Float64Array): void {
    const same = sameNumbers(lines, this.lines);
    const stale = this.picked && !same;
    this.picked &&= same;
    const dropped = this.selected >= 0 || stale;
    this.lines = lines;
    const other = !same || !this.detected;
    this.move = null;
    this.preview = null;
    this.showMove();
    this.canvas.setLines(lines);
    this.canvas.select(-1);
    this.table.setLines(lines);
    this.hideScript();
    this.selected = -1;
    this.results.dropLines(this.detected);
    this.evaluation.follow(other);
    if (other) {
      this.comparing.follow();
    }
    this.showEditing();
    if (dropped) {
      this.listener.dropped?.(stale);
    }
    void this.showBefore();
    void this.showViews();
    void this.readPointer();
    this.canvas.draw();
  }

  /**
   * Draw and list lines that a change has made of the shown ones. The selected
   * line stays selected while their number is the same.
   */
  private showEdited(lines: Float64Array): void {
    const kept = lines.length === this.lines.length;
    const line = this.selected;
    const changed = line >= 0 && kept && !sameRow(this.lines, lines, line);
    const other = !sameNumbers(lines, this.lines);
    this.lines = lines;
    if (this.move === null) {
      this.preview = null;
    }
    this.canvas.setLines(lines);
    this.table.setLines(lines);
    this.hideScript(); // it repeats other lines
    if (line >= 0 && !kept) {
      const stale = this.picked;
      this.picked = false;
      this.selected = -1;
      this.dropMove();
      this.listener.dropped?.(stale);
    }
    this.canvas.select(this.selected);
    this.canvas.place(this.preview);
    this.table.select(this.selected);
    if (other) {
      this.results.dropLines(true);
    }
    this.evaluation.follow(other);
    if (other) {
      this.comparing.follow();
    }
    if (changed) {
      const values = lines.subarray(6 * line, 6 * line + 6);
      this.listener.moved?.(line, Array.from(values));
    }
    this.showEditing();
    void this.showBefore();
    void this.showViews();
    void this.readPointer();
    this.canvas.draw();
  }

  /** Change lines in the session and show what has become of them. */
  private async edit(header: Header): Promise<void> {
    const replaces = REPLACING.includes(String(header.op)) ? 1 : 0;
    this.editing += 1;
    this.replacing += replaces;
    this.error.textContent = "";
    this.showBusy();
    try {
      const reply = await this.ask(header);
      const count = this.lines.length;
      this.showHistory(reply.header);
      this.showEdited(new Float64Array(reply.buffers[0]));
      if (this.lines.length !== count) {
        this.showCount("");
      }
      if (header.op === "run_tool") {
        this.results.answered(String(header.name), reply);
      } else if (header.op === "repeat_steps" || header.op === "undo") {
        // the answer does not say what the session keeps of the tools' results
        this.results.read(await this.ask({ op: "tool_results" }));
      }
    } catch (error) {
      this.preview = null;
      this.canvas.place(null);
      void this.showViews();
      if (header.op === "repeat_steps") {
        // the steps made before the one that failed have changed the lines
        await this.showAnew();
      }
      this.report(error, false);
    } finally {
      this.editing -= 1;
      this.replacing -= replaces;
      this.showBusy();
      this.evaluation.update();
      this.results.update();
      this.comparing.update();
    }
  }

  /** Read the lines again after a change that an error has cut short. */
  private async showAnew(): Promise<void> {
    try {
      this.showFound(await this.ask({ op: "lines" }), true);
      this.results.read(await this.ask({ op: "tool_results" }));
    } catch {
      // the error that cut the change short is the one to report
    }
  }

  /** Whether lines can be changed now: not while they are being replaced. */
  private changeable(): boolean {
    return this.detected && !this.busy() && this.replacing === 0;
  }

  /** Whether the selected line may be changed. */
  private editable(): boolean {
    return this.selected >= 0 && this.changeable();
  }

  /** The end points the selected line is shown at. */
  private shownEnds(): number[] {
    const own = 6 * this.selected;
    return this.preview ?? Array.from(this.lines.subarray(own, own + 4));
  }

  /** Wire the choices of how the lines are drawn. */
  private buildDisplay(): void {
    const choose = (change: Partial<Display>) => {
      this.display = { ...this.display, ...change };
      this.canvas.show(this.display);
    };
    for (const name of SWITCHES) {
      const input = this.find<HTMLInputElement>(`show-${name}`);
      input.checked = this.display[name];
      input.addEventListener("change", () => {
        choose({ [name]: input.checked });
        if (name === "colors") {
          void this.showColors();
        }
      });
    }
    const map = this.find<HTMLSelectElement>("color-map");
    map.append(...COLOR_MAPS.map((name) => new Option(name)));
    map.value = this.display.map;
    map.addEventListener("change", () => choose({ map: map.value as ColorMap }));
    this.find("fit-image").addEventListener("click", () => this.canvas.fit());
    this.find("zoom-line").addEventListener("click", () => {
      if (this.selected >= 0) {
        this.canvas.zoomTo(this.shownEnds());
      }
    });
    const color = this.find<HTMLInputElement>("line-color");
    color.value = this.display.color;
    color.addEventListener("input", () => choose({ color: color.value }));
    const [least, most] = NORMAL_BOUNDS;
    const box = this.find("display-values");
    const length = control(box, "normal-length", "normal length", "number", (value) => {
      choose({ length: Math.min(most, Math.max(least, Number(value))) });
      show(length, this.display.length);
    });
    length.min = String(least);
    length.max = String(most);
    show(length, this.display.length);
  }

  /** Select what a click in the image hits. */
  private pick(x: number, y: number, reach: number, grabbed: boolean): void {
    // nothing is hit where the lines are hidden
    let lines = this.display.lines ? this.lines : new Float64Array();
    if (this.preview !== null && this.display.lines) {
      lines = lines.slice();
      lines.set(this.preview, 6 * this.selected);
    }
    lines = this.evaluation.pickable(lines);
    const line = nearestLine(lines, x, y, reach);
    const away = (index: number) =>
      Math.sqrt(distanceSquared(lines, 6 * index, x, y));
    const lineAway = line < 0 ? Infinity : away(line);
    // a truth line can be chosen too; where it alone is hit, the line stays
    const onTruth = this.evaluation.pick(x, y, reach, lineAway + reach / 2);
    if (onTruth && line < 0) {
      return;
    }
    // a click on the selected line, or on its handle, changes nothing
    if (grabbed) {
      if (line < 0 || away(this.selected) <= away(line) + reach / PICK_DISTANCE) {
        return;
      }
    }
    this.select(line, "image");
  }

  /** Set the selected line to where it has been dragged. */
  private setLine(line: number, ends: number[]): void {
    if (!this.editable() || line !== this.selected) {
      this.canvas.place(this.preview);
      return;
    }
    this.preview = ends;
    this.canvas.place(ends);
    this.profile.showMark();
    void this.edit({ op: "set_line", line, endpoints: ends });
  }

  /** Let each list of tabs show the panel of the one that is chosen. */
  private buildTabs(): void {
    for (const list of this.root.querySelectorAll('[role="tablist"]')) {
      const tabs = [...list.querySelectorAll<HTMLButtonElement>('[role="tab"]')];
      const open = (chosen: HTMLButtonElement) => {
        for (const tab of tabs) {
          const selected = tab === chosen;
          tab.setAttribute("aria-selected", String(selected));
          tab.tabIndex = selected ? 0 : -1;
          const panel = tab.getAttribute("aria-controls")!;
          this.root.getElementById(panel)!.hidden = !selected;
        }
        if (chosen.id.startsWith("tab-")) {
          const evaluating = chosen.id === "tab-evaluate";
          this.evaluation.open(evaluating);
          this.comparing.open(chosen.id === "tab-compare");
        }
        if (chosen.id.startsWith("show-")) {
          this.find("full-switch").hidden = this.surfaceOpen();
          void this.showViews();
        }
      };
      tabs.forEach((tab, at) => {
        tab.addEventListener("click", () => open(tab));
        tab.addEventListener("keydown", (event) => {
          const to = {
            ArrowLeft: at + tabs.length - 1,
            ArrowRight: at + 1,
            Home: 0,
            End: tabs.length - 1,
          }[event.key];
          if (to === undefined) {
            return;
          }
          // a notebook would take these keys for itself
          event.preventDefault();
          event.stopPropagation();
          const next = tabs[to % tabs.length];
          open(next);
          next.focus();
        });
      });
    }
  }

  /** Add a slider and a number field for each value of a move. */
  private buildMove(): void {
    const fieldset = this.find("move");
    const buttons = fieldset.querySelector(".buttons")!;
    for (const name of MOVE_NAMES) {
      const { label, reach } = MOVES[name];
      const row = document.createElement("div");
      row.className = "move";
      const text = document.createElement("span");
      text.textContent = label;
      const slider = document.createElement("input");
      slider.type = "range";
      slider.min = String(-reach);
      slider.max = String(reach);
      slider.step = "0.1";
      slider.value = "0";
      slider.dataset.testid = `move-${name}`;
      slider.setAttribute("aria-label", `${label}, slider`);
      const field = document.createElement("input");
      field.type = "number";
      field.step = "any";
      field.value = "0";
      field.dataset.testid = `move-${name}-value`;
      field.setAttribute("aria-label", label);
      slider.addEventListener("input", () => {
        field.value = slider.value;
        this.setMove(name, Number(slider.value));
      });
      field.addEventListener("input", () => {
        const value = Number(field.value);
        // empty while a sign or a point is being typed
        if (field.value !== "" && Number.isFinite(value)) {
          slider.value = field.value;
          this.setMove(name, value);
        }
      });
      field.addEventListener("change", () => {
        field.value = String(this.move?.values[name] ?? 0);
      });
      row.append(text, slider, field);
      fieldset.insertBefore(row, buttons);
    }
    this.find("keep").addEventListener("click", () => this.keep());
    this.find("reset").addEventListener("click", () => this.dropMove());
  }

  private setMove(name: MoveName, value: number): void {
    if (!this.editable()) {
      return;
    }
    this.move ??= {
      line: this.selected,
      values: { shift: 0, rotate: 0, start: 0, end: 0 },
      stale: false,
    };
    this.move.values[name] = value;
    this.move.stale = true;
    if (MOVE_NAMES.every((other) => this.move!.values[other] === 0)) {
      // back where the line is, so there is nothing to keep
      this.move = null;
      this.preview = null;
      this.canvas.place(null);
      void this.showViews();
    } else {
      void this.previewMove();
    }
    this.showEditing();
  }

  /**
   * Show where the pending move puts the line, asking for one preview at a time:
   * the latest values are asked for next.
   */
  private async previewMove(): Promise<void> {
    if (this.previewing) {
      return;
    }
    this.previewing = true;
    this.showBusy();
    for (let move = this.move; move !== null && move.stale; move = this.move) {
      move.stale = false;
      // both are waited for, so that the profile's error is not the last word
      const [preview] = await Promise.allSettled([
        this.ask({ op: "preview_line", line: move.line, ...move.values }),
        this.showViews(),
      ]);
      if (this.move !== move) {
        continue; // it is kept or dropped meanwhile
      }
      if (preview.status === "fulfilled") {
        // the end points and the normal there
        this.preview = Array.from(new Float64Array(preview.value.buffers[0]));
        this.canvas.place(this.preview);
        if (this.previewFailed) {
          this.previewFailed = false;
          this.error.textContent = "";
        }
      } else {
        this.preview = null;
        this.canvas.place(null);
        this.report(preview.reason, false);
        this.previewFailed = true;
      }
      this.profile.showMark();
    }
    this.previewing = false;
    this.showBusy();
  }

  /** Make the pending move a step. */
  private keep(): void {
    const move = this.move;
    if (move === null) {
      return;
    }
    this.move = null;
    this.showMove();
    // the line stays drawn where it was previewed until the answer is there
    void this.edit({ op: "move_line", line: move.line, ...move.values });
  }

  /** Forget the pending move. */
  private dropMove(): void {
    if (this.move === null) {
      return;
    }
    this.move = null;
    this.preview = null;
    this.canvas.place(null);
    this.showMove();
    void this.showViews();
  }

  /** Let the move's controls show the pending values. */
  private showMove(): void {
    for (const name of MOVE_NAMES) {
      const value = String(this.move?.values[name] ?? 0);
      this.find<HTMLInputElement>(`move-${name}`).value = value;
      this.find<HTMLInputElement>(`move-${name}-value`).value = value;
    }
    this.showEditing();
  }

  /** Enable what can change lines now. */
  private showEditing(): void {
    const editable = this.editable();
    this.find<HTMLButtonElement>("zoom-line").disabled = this.selected < 0;
    this.find("lines-hint").hidden = this.selected >= 0;
    this.find("move-legend").textContent =
      this.selected < 0 ? "Selected line" : `Line ${this.selected}`;
    this.find<HTMLFieldSetElement>("move").disabled = !editable;
    const pending = editable && this.move !== null;
    this.find<HTMLButtonElement>("keep").disabled = !pending;
    this.find<HTMLButtonElement>("reset").disabled = !pending;
    const changeable = this.changeable();
    for (const name of Object.keys(FLIPS)) {
      this.find<HTMLButtonElement>(name).disabled = !changeable;
    }
    // the session writes the file, which an unanswered edit is about to change
    this.find<HTMLButtonElement>("csv").disabled =
      !this.detected || this.busy() || this.editing > 0;
    this.find<HTMLButtonElement>("script").disabled = !this.hasImage || this.busy();
    this.find<HTMLButtonElement>("undo").disabled =
      !changeable || (this.steps.length === 0 && this.move === null);
    const repeat = this.find<HTMLButtonElement>("repeat");
    repeat.hidden = !this.detected || this.repeatable.length === 0;
    repeat.disabled = !changeable;
    const runs = this.root.querySelectorAll<HTMLButtonElement>(
      '.tools [data-testid="run"], .line-tools [data-testid="run"]',
    );
    for (const run of runs) {
      run.disabled = !changeable;
    }
    this.evaluation.holdControls();
  }

  /** Wire the buttons that work on all lines. */
  private buildActions(): void {
    for (const [button, name] of Object.entries(FLIPS)) {
      this.find(button).addEventListener("click", () => {
        this.keep();
        void this.edit({ op: "run_tool", name });
      });
    }
    this.find("undo").addEventListener("click", () => {
      // a move that is no step yet is what Undo takes back: kept first, a
      // refused one would take the step before it along
      if (this.move !== null) {
        this.dropMove();
        return;
      }
      void this.edit({ op: "undo" });
    });
    this.find("repeat").addEventListener("click", () => {
      this.keep();
      void this.edit({ op: "repeat_steps" });
    });
    this.find("show-before").addEventListener("change", () => void this.showBefore());
    this.find("csv").addEventListener("click", () => void this.saveCsv());
    this.find("script").addEventListener("click", () => void this.showScript());
    this.find("copy").addEventListener("click", () => void this.copyScript());
  }

  /**
   * List the steps and offer to repeat, as an answer about the lines states.
   *
   * @param header - Holds `steps` and `repeatable`.
   */
  private showHistory(header: Header): void {
    const steps = header.steps as string[];
    this.steps = steps;
    this.repeatable = header.repeatable as string[];
    const count = this.repeatable.length;
    const repeat = this.find("repeat");
    repeat.textContent = `Repeat ${count} ${count === 1 ? "step" : "steps"}`;
    repeat.title = this.repeatable.join(", ");
    const list = this.find("steps");
    list.replaceChildren(
      ...steps.map((name) => {
        const item = document.createElement("li");
        item.textContent = name;
        return item;
      }),
    );
    list.scrollTop = list.scrollHeight;
  }

  /**
   * Draw the lines as they were before the last step, while a person asks for
   * them and there is a step.
   */
  private async showBefore(): Promise<void> {
    const asked = ++this.earlier;
    const wanted = this.find<HTMLInputElement>("show-before").checked;
    if (!wanted || !this.detected || this.steps.length === 0) {
      this.canvas.setBefore(null);
      return;
    }
    this.fetching += 1;
    this.showBusy();
    try {
      const reply = await this.ask({ op: "before" });
      if (asked === this.earlier) {
        this.canvas.setBefore(
          reply.header.lines === null
            ? null
            : endsOf(new Float64Array(reply.buffers[0])),
        );
      }
    } catch (error) {
      if (asked === this.earlier) {
        this.canvas.setBefore(null);
        if (!this.busy()) {
          this.report(error, true);
        }
      }
    } finally {
      this.fetching -= 1;
      this.showBusy();
    }
  }

  private async showScript(): Promise<void> {
    this.editing += 1; // busy until the script is there
    this.showBusy();
    try {
      const reply = await this.ask({ op: "script" });
      this.find<HTMLTextAreaElement>("script-text").value = String(reply.header.script);
      this.find("copy").textContent = "Copy";
      this.find("script-view").hidden = false;
    } catch (error) {
      this.report(error, false);
    } finally {
      this.editing -= 1;
      this.showBusy();
    }
  }

  private hideScript(): void {
    this.find("script-view").hidden = true;
  }

  private async copyScript(): Promise<void> {
    const text = this.find<HTMLTextAreaElement>("script-text");
    let done = "Copied";
    try {
      await navigator.clipboard.writeText(text.value);
    } catch {
      // none, or not allowed to this page: the person copies the selection
      text.focus();
      text.select();
      done = "Selected, now copy it";
    }
    this.find("copy").textContent = done;
  }

  /**
   * Show the controls of the tools, those of the tab `lines` beside the lines.
   * Those of a tool that is as it was stay, and a value a person has entered is
   * taken over into new ones.
   */
  private showTools(tools: ToolInfo[]): void {
    const flips: string[] = Object.values(FLIPS);
    const offered = tools.filter((tool) => !flips.includes(tool.name));
    const before = this.tools;
    this.tools = new Map(
      offered.map((tool) => {
        const built = JSON.stringify(tool);
        const old = before.get(tool.name);
        if (old?.built === built) {
          return [tool.name, old];
        }
        const box = this.buildTool(tool);
        if (old !== undefined) {
          takeOver(old.box, box);
        }
        return [tool.name, { built, box }];
      }),
    );
    this.results.offer(offered.map((tool) => tool.name));
    const boxes = [...this.tools.values()].map(({ box }) => box);
    const others = boxes.filter((box) => !(box instanceof HTMLDetailsElement));
    this.find("no-tools").hidden = others.length > 0;
    place(this.find("tools"), others);
    place(
      this.find("line-tools"),
      boxes.filter((box) => box instanceof HTMLDetailsElement),
    );
    this.showEditing();
  }

  /**
   * The controls of one tool: one per value and a button that runs it. Beside
   * the lines they open on request, so that the tab stays short.
   */
  private buildTool(tool: ToolInfo): HTMLElement {
    const folded = tool.tab === "lines";
    const box = document.createElement(folded ? "details" : "fieldset");
    box.dataset.testid = folded ? "line-tool" : "tool";
    box.dataset.tool = tool.name;
    fillTool(box, tool, folded ? "summary" : "legend", (values) => {
      this.keep();
      if (tool.follows) {
        // it changes no lines, so nothing waits for it
        this.results.follow(tool.name, values);
        return;
      }
      const request = { op: "run_tool", name: tool.name, values };
      void this.edit({ ...request, selected: this.selected });
    });
    box.append(this.results.area(tool.name));
    return box;
  }

  /** Drop what was computed from the prepared image before this one. */
  private imageChanged(): void {
    this.version += 1;
    this.arrowsShown = null;
    this.arrows.forget();
    this.canvas.setArrows(null);
    this.colorsShown = -1;
    this.canvas.setColors(null);
    this.analysis.forget();
    this.showAnalysis(null);
    this.surface.forget();
    this.results.dropLines(false);
    this.comparing.imageChanged();
  }

  /**
   * Bring the image's colors to the canvas where they are asked for. While a
   * change or a detection is unanswered, what follows it does so.
   */
  private async showColors(): Promise<void> {
    const version = this.version;
    const wanted = this.display.colors && this.hasImage && this.colored;
    this.find<HTMLInputElement>("show-colors").disabled = this.hasImage && !this.colored;
    if (!wanted || this.busy() || this.colorsShown === version) {
      return;
    }
    this.colorsShown = version;
    this.countFetching(1);
    try {
      const reply = await this.ask({ op: "color_image" });
      if (this.version === version) {
        this.canvas.setColors(grayOf(reply, 0));
      }
    } catch (error) {
      this.colorsShown = -1;
      if (!this.busy()) {
        this.report(error, true);
      }
    } finally {
      this.countFetching(-1);
    }
  }

  /** Add the switch of the gradient arrows and the controls of their values. */
  private buildArrows(): void {
    const box = this.find("arrow-values");
    const entered = (name: keyof ArrowValues) => (value: unknown) => {
      this.arrowValues = { ...this.arrowValues, [name]: value };
      this.showArrowValues();
      this.error.textContent = "";
      this.showArrows();
    };
    const source = document.createElement("select");
    source.dataset.testid = "arrow-source";
    source.title = "Phase arrows need a detector with a quadrature filter.";
    source.append(...ARROW_SOURCES.map(([name, label]) => new Option(label, name)));
    source.addEventListener("change", () => entered("source")(source.value));
    const sourceLabel = document.createElement("label");
    sourceLabel.append("source", source);
    box.append(sourceLabel);
    for (const name of ["cell", "threshold"] as const) {
      control(box, `arrow-${name}`, name, "number", entered(name));
    }
    control(box, "arrow-scaled", "scaled", "checkbox", entered("scaled"));
    // how the arrows are drawn, which asks the session for nothing
    const color = document.createElement("input");
    color.type = "color";
    color.dataset.testid = "arrow-color";
    color.value = this.display.arrowColor;
    color.addEventListener("input", () => {
      this.display = { ...this.display, arrowColor: color.value };
      this.canvas.show(this.display);
    });
    const colorLabel = document.createElement("label");
    colorLabel.append("color", color);
    box.append(colorLabel);
    this.showArrowValues();
    const switched = this.find<HTMLInputElement>("arrows");
    switched.addEventListener("change", () => {
      box.hidden = !switched.checked;
      this.showArrows();
    });
  }

  private showArrowValues(): void {
    for (const [name, value] of Object.entries(this.arrowValues)) {
      show(this.find(`arrow-${name}`), value);
    }
  }

  /**
   * Bring the arrows up to date. While a change or a detection is unanswered,
   * what follows it does so.
   */
  private showArrows(): void {
    if (!this.busy() || !this.find<HTMLInputElement>("arrows").checked) {
      void this.arrows.update();
    }
  }

  private followArrows(): Latest<Wanted & { values: ArrowValues }> {
    return new Latest({
      want: () => {
        if (!this.find<HTMLInputElement>("arrows").checked || !this.hasImage) {
          return null;
        }
        const values = this.arrowValues;
        const header = { op: "arrows", ...values };
        // the gradient's are those of the image, the others of a detection
        const detection = values.source === "gradient" ? null : this.generation;
        if (detection !== null && !this.detected) {
          return null;
        }
        return { header, values, key: JSON.stringify([this.version, detection, header]) };
      },
      ask: (header) => this.ask(header),
      show: (reply, { key, values }) => {
        this.arrowsShown = { key, values };
        this.canvas.setArrows(new Float32Array(reply.buffers[0]));
      },
      clear: () => {
        this.arrowsShown = null;
        this.canvas.setArrows(null);
      },
      fail: (error) => {
        this.report(error, false);
        const shown = this.arrowsShown;
        // those of an earlier detection would pass for those of this one
        if (shown === null || shown.values.source !== "gradient") {
          this.arrowsShown = null;
          this.canvas.setArrows(null);
          return;
        }
        // the controls have to state the values of what is drawn
        this.arrowValues = shown.values;
        this.showArrowValues();
        return shown.key;
      },
      busy: (change) => this.countFetching(change),
    });
  }

  /** Count a picture or a result that is being fetched to be shown. */
  private countFetching(change: number): void {
    this.fetching += change;
    this.showBusy();
  }

  /**
   * State how many lines there are, or why there are none.
   *
   * @param note - What follows the count, or what stands in its place.
   */
  private showCount(note: string): void {
    const count = this.lines.length / 6;
    this.status.textContent = this.detected ? `${count} lines${note}` : note;
    if (this.detected) {
      this.status.dataset.count = String(count);
    } else {
      delete this.status.dataset.count;
    }
    this.status.dataset.generation = String(++this.generation);
  }

  /** Fetch the image a detection reads. */
  private async preparedImage(): Promise<void> {
    this.imageStale = false; // a change from now on makes it stale again
    try {
      const reply = await this.ask({ op: "prepared_image" });
      this.colored = reply.header.colored === true;
      this.prepared = grayOf(reply, 0);
    } catch (error) {
      this.imageStale = true;
      throw error;
    }
  }

  /**
   * Bring the canvas to what a person wants to see. While a change or a
   * detection is unanswered, the detection that follows does it.
   */
  private async showPicture(): Promise<void> {
    // without lines the session has no layer to give
    const name = this.detected ? this.shown : "image";
    if (!this.hasImage || this.busy() || this.drawn === name) {
      return;
    }
    this.fetching += 1;
    this.showBusy();
    try {
      let image: Gray;
      if (name === "image") {
        if (this.imageStale) {
          await this.preparedImage();
          void this.showColors(); // only now is it known whether it has any
        }
        image = this.prepared!;
      } else {
        image = grayOf(await this.ask({ op: "layer_image", layer: name }), 0);
      }
      if (name !== (this.detected ? this.shown : "image")) {
        return; // another one was chosen meanwhile
      }
      this.canvas.setImage(image, name);
      this.drawn = name;
      this.canvas.draw();
      void this.showViews();
      void this.readPointer();
    } catch (error) {
      if (!this.busy()) {
        this.report(error, true);
      }
    } finally {
      this.fetching -= 1;
      this.showBusy();
    }
  }

  /** Select a line, or none with -1, as a person did in image or table. */
  private select(line: number, where: "image" | "table" | "list"): void {
    this.picked = line >= 0;
    this.mark(line, where);
    const values = line < 0 ? [] : this.lines.subarray(6 * line, 6 * line + 6);
    this.listener.selected?.(line, Array.from(values));
  }

  /** Mark a line everywhere and bring it into view where it was not chosen. */
  private mark(line: number, where: "image" | "table" | "list" | "host"): void {
    if (line !== this.selected) {
      this.keep(); // another line is selected, so the move is not lost
      this.preview = null;
    }
    this.selected = line;
    this.canvas.select(line);
    this.table.select(line);
    if (line >= 0 && where !== "table") {
      this.table.reveal(line);
    }
    if (line >= 0 && where !== "image") {
      const [x1, y1, x2, y2] = this.lines.subarray(6 * line, 6 * line + 4);
      this.canvas.reveal((x1 + x2) / 2, (y1 + y2) / 2);
    }
    this.showEditing();
    void this.showViews();
    this.evaluation.selectionChanged();
  }

  /**
   * Bring the view of the selected line that is shown up to date; the other one
   * asks for nothing.
   *
   * @returns Settles with the profile's answer.
   */
  private showViews(): Promise<void> {
    this.results.update();
    this.surface.show();
    return this.profile.show();
  }

  private surfaceOpen(): boolean {
    return !this.root.getElementById("view-surface")!.hidden;
  }

  /** Whether the pending move has been refused, which its preview reports. */
  private moveRefused(): boolean {
    return this.previewFailed && this.move !== null;
  }

  /**
   * State the pixel under the pointer and its value. A layer's value is asked
   * for, one at a time: the pointer's last place is asked for next.
   */
  private async readPointer(): Promise<void> {
    const at = this.hover;
    const name = this.drawn;
    if (at === null || name === "") {
      this.state(null);
      return;
    }
    if (name === "image") {
      const { pixels, width, height } = this.prepared!;
      if (at.x >= width || at.y >= height) {
        this.state(null); // the image has become smaller under the pointer
        return;
      }
      this.state({ ...at, name, value: pixels[at.y * width + at.x] });
      return;
    }
    if (this.reading) {
      return;
    }
    this.reading = true;
    let value: unknown;
    try {
      const reply = await this.ask({ op: "layer_value", layer: name, ...at });
      value = reply.header.value;
    } catch {
      value = undefined; // the layer is gone: a change is under way
    }
    this.reading = false;
    if (this.hover === at && this.drawn === name) {
      this.state(value === undefined ? null : { ...at, name, value });
    } else {
      void this.readPointer();
    }
  }

  private state(
    read: { x: number; y: number; name: string; value: unknown } | null,
  ): void {
    this.pointer.textContent =
      read === null ? "" : `x ${read.x}  y ${read.y}  ${read.name} ${read.value}`;
    this.pointer.dataset.value = read === null ? "" : String(read.value);
  }
}

/** What the evaluation needs of the view it is part of. */
/**
 * Show the analyzer in an element of a page.
 *
 * @param element - Gets a shadow root with the whole front end.
 * @param transport - Reaches the session to work on.
 * @param listener - Told of detections and selections.
 */
export function mount(
  element: HTMLElement,
  transport: Transport,
  listener: Listener = {},
): Mounted {
  const root = element.attachShadow({ mode: "open" });
  root.innerHTML = PAGE;
  installGuides(root);
  let viewer: Viewer | null = null;
  try {
    viewer = new Viewer(root, transport, listener);
  } catch (error) {
    root.querySelector('[data-testid="error"]')!.textContent = String(error);
  }
  transport.follow?.((notice) => {
    if (ownNotice(notice)) {
      viewer?.sync(notice.edited === true);
    }
  });
  return {
    reload: () => viewer?.reload(),
    sync: (edited = false) => viewer?.sync(edited),
    select: (line) => viewer?.choose(line),
    dispose: () => {
      closeGuide(root);
      viewer?.dispose();
    },
  };
}

/** The height the front end gets where its place gives it none. */
const HEIGHT = "640px";

/**
 * Show a view of a notebook widget.
 *
 * @param widget - The widget's model and the element of this view.
 * @returns What removes the view again.
 */
function render({ model, el }: { model: Model; el: HTMLElement }): () => void {
  if (model.get("_part") !== undefined) {
    return renderPart({ model, el });
  }
  const box = document.createElement("div");
  box.style.height = HEIGHT;
  box.style.cssText += "border: 1px solid rgba(128, 138, 157, 0.35); border-radius: 8px; overflow: hidden";
  el.append(box);
  const transport = widgetTransport(model);
  const view: Mounted = mount(box, transport, {
    // show the line that is selected in Python, which drops the selection
    // itself once the lines are others
    detected: () => view.select(Number(model.get("selected"))),
    selected: (line) => select(line),
    // the kernel may have taken it for one of the new lines
    dropped: (stale) => {
      if (stale) {
        select(-1);
      }
    },
  });
  const select = (line: number) => {
    model.set("selected", line);
    model.save_changes();
  };
  const follow = () => view.select(Number(model.get("selected")));
  const reload = (content: Header) => {
    if (content.refresh === true) {
      view.reload();
    } else if ("changed" in content && !transport.sent(content.changed)) {
      view.sync(content.edited === true);
    }
  };
  model.on("change:selected", follow);
  model.on("msg:custom", reload);
  return () => {
    model.off("change:selected", follow);
    model.off("msg:custom", reload);
    transport.close();
    view.dispose();
    box.remove();
  };
}

export default { render };

/**
 * Register `<lsfm-analyzer url="ws://127.0.0.1:PORT/ws?token=...">`, the front
 * end on the server at that address. It sends the events `lsfm-detect`, with
 * the `count` of lines, and `lsfm-select`, with the line's `index` and its
 * numbers as `line`, or the index -1 alone.
 */
function register(): void {
  class AnalyzerElement extends HTMLElement {
    static readonly observedAttributes = ["url"];
    /** The address the element shows now. */
    #url: string | null = null;
    private shown: { box: HTMLElement; view: Mounted; close(): void } | null = null;

    constructor() {
      super();
      const style = document.createElement("style");
      style.textContent = `:host { display: block; height: ${HEIGHT}; }`;
      this.attachShadow({ mode: "open" }).append(style);
    }

    get url(): string | null {
      return this.getAttribute("url");
    }

    set url(value: string | null) {
      if (value === null) {
        this.removeAttribute("url");
      } else {
        this.setAttribute("url", value);
      }
    }

    connectedCallback(): void {
      // a `url` set before the element was defined hides the property
      if (Object.prototype.hasOwnProperty.call(this, "url")) {
        const early = this.url;
        delete (this as { url?: string | null }).url;
        this.url = early;
      }
      this.update();
    }

    disconnectedCallback(): void {
      this.update();
    }

    attributeChangedCallback(): void {
      this.update();
    }

    /** Show the server at the element's address, if it is in a page. */
    private update(): void {
      // an element that was only moved is connected and keeps its session
      const url = this.isConnected ? this.getAttribute("url") : null;
      if (url === this.#url) {
        return;
      }
      this.#url = url;
      this.shown?.view.dispose();
      this.shown?.close();
      this.shown?.box.remove();
      this.shown = null;
      if (url === null) {
        return;
      }
      const box = document.createElement("div");
      box.style.height = "100%";
      this.shadowRoot!.append(box);
      let transport: ClosableTransport;
      try {
        transport = webSocketTransport(url);
      } catch (error) {
        transport = { request: () => Promise.reject(error), close: () => {} };
      }
      const view = mount(box, transport, {
        detected: (count) => this.tell("lsfm-detect", { count }),
        selected: (index, line) =>
          this.tell("lsfm-select", index < 0 ? { index } : { index, line }),
        dropped: () => this.tell("lsfm-select", { index: -1 }),
        moved: (index, line) => this.tell("lsfm-select", { index, line }),
      });
      this.shown = { box, view, close: () => transport.close() };
    }

    private tell(name: string, detail: object): void {
      this.dispatchEvent(
        new CustomEvent(name, { detail, bubbles: true, composed: true }),
      );
    }
  }
  customElements.define("lsfm-analyzer", AnalyzerElement);
}

if (typeof customElements !== "undefined" && !customElements.get("lsfm-analyzer")) {
  register();
}

registerElements();
