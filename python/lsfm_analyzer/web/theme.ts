/**
 * The look every part of the front end shares: its colors, type and controls.
 *
 * A style that shows something in a shadow root starts with {@link THEME_STYLE},
 * so that the rules of its own come later and win. The colors are custom
 * properties with a fallback: a page that embeds the analyzer sets the
 * `--lsfm-*` ones on any ancestor of an element to fit it to itself.
 */

/** Behind an image and behind the 3D lines, for CSS and for WebGL alike. */
export const STAGE = "#15181e";

/** The colors of the plots, which are drawn on canvases. */
export const PLOT = {
  grid: "#e2e5ea",
  text: "#5b6472",
  curve: "#2563eb",
  band: "rgba(37, 99, 235, 0.16)",
} as const;

export const THEME_STYLE = `
  :host {
    --_bg: var(--lsfm-bg, #ffffff);
    --_panel: var(--lsfm-panel, #f6f7f9);
    --_sunken: var(--lsfm-sunken, #eaecf0);
    --_line: var(--lsfm-border, #e2e5ea);
    --_edge: var(--lsfm-control-border, #cbd1da);
    --_text: var(--lsfm-text, #1a1f29);
    --_muted: var(--lsfm-muted, #5b6472);
    --_accent: var(--lsfm-accent, #2563eb);
    --_accent-strong: var(--lsfm-accent-strong, #1d4ed8);
    --_danger: var(--lsfm-danger, #b42318);
    --_selected: var(--lsfm-selected, #fbe4fb);
    --_radius: var(--lsfm-radius, 6px);
    --_font: var(--lsfm-font, 13px system-ui, -apple-system, "Segoe UI", Roboto, sans-serif);
    accent-color: var(--_accent);
    color-scheme: light;
  }
  * { scrollbar-width: thin; scrollbar-color: var(--_edge) transparent; }

  button, input::file-selector-button {
    padding: 3px 10px;
    font: inherit;
    color: var(--_text);
    background: var(--_bg);
    border: 1px solid var(--_edge);
    border-radius: var(--_radius);
    cursor: pointer;
  }
  input::file-selector-button { margin-right: 8px; }
  button:hover:not(:disabled), input::file-selector-button:hover {
    background: var(--_sunken);
  }
  button:disabled { opacity: 0.45; cursor: default; }
  button.primary {
    font-weight: 600;
    color: #fff;
    background: var(--_accent);
    border-color: var(--_accent);
  }
  button.primary:hover:not(:disabled) {
    background: var(--_accent-strong);
    border-color: var(--_accent-strong);
  }

  input[type="number"], input[type="text"], select, textarea {
    font: inherit;
    color: var(--_text);
    background-color: var(--_bg);
    border: 1px solid var(--_edge);
    border-radius: var(--_radius);
  }
  input[type="number"], input[type="text"] { padding: 3px 4px 3px 6px; }
  select {
    appearance: none;
    padding: 3px 22px 3px 8px;
    background-image:
      linear-gradient(45deg, transparent 50%, var(--_muted) 50%),
      linear-gradient(135deg, var(--_muted) 50%, transparent 50%);
    background-position: calc(100% - 11px) 55%, calc(100% - 7px) 55%;
    background-size: 4px 4px;
    background-repeat: no-repeat;
    text-overflow: ellipsis;
    cursor: pointer;
  }
  select:disabled, input:disabled { opacity: 0.5; cursor: default; }
  input[type="file"] { color: var(--_muted); }
  input[type="checkbox"] { width: 14px; height: 14px; }
  :is(button, input, select, textarea, summary):focus-visible {
    outline: 2px solid var(--_accent);
    outline-offset: 1px;
  }

  fieldset {
    min-width: 0;
    margin: 0;
    padding: 6px 0 2px;
    border: 0;
    border-top: 1px solid var(--_line);
  }
  legend {
    padding: 0 8px 0 0;
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.06em;
    text-transform: uppercase;
    color: var(--_muted);
  }
  details {
    margin: 0 0 4px;
    padding: 0 10px;
    background: var(--_bg);
    border: 1px solid var(--_line);
    border-radius: var(--_radius);
  }
  details[open] { padding-bottom: 6px; }
  summary { padding: 5px 0; font-weight: 600; cursor: pointer; }

  .tabs {
    display: flex;
    gap: 2px;
    padding: 2px;
    background: var(--_sunken);
    border-radius: calc(var(--_radius) + 2px);
  }
  .tabs button {
    flex: 1;
    padding: 3px 0;
    color: var(--_muted);
    background: transparent;
    border: 0;
  }
  .tabs button:hover:not(:disabled) { color: var(--_text); background: transparent; }
  .tabs button[aria-selected="true"] {
    font-weight: 600;
    color: var(--_text);
    background: var(--_bg);
    box-shadow: 0 1px 2px rgba(16, 24, 40, 0.16);
  }
`;
