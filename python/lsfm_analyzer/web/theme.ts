/**
 * The look every part of the front end shares: its colors, type and controls.
 *
 * A style that shows something in a shadow root starts with {@link THEME_STYLE},
 * so that the rules of its own come later and win. There is a light and a dark
 * theme, and the system's setting picks one. The colors are custom properties
 * with a fallback: a page that embeds the analyzer sets the `--lsfm-*` ones on
 * any ancestor of an element to fit it to itself, and
 * `--lsfm-color-scheme: light` or `dark` to choose the theme itself.
 */

/** Behind an image and behind the 3D lines, for CSS and for WebGL alike. */
export const STAGE = "#15181e";

/**
 * The colors of the plots, which are drawn on canvases without a background of
 * their own: each reads on the light theme and on the dark one alike, so a
 * change of the theme needs no plot drawn again.
 */
export const PLOT = {
  grid: "rgba(128, 138, 157, 0.3)",
  axis: "rgba(128, 138, 157, 0.8)",
  text: "#747e90",
  curve: "#3b82f6",
  band: "rgba(59, 130, 246, 0.2)",
  second: "#e5484d",
} as const;

export const THEME_STYLE = `
  :host {
    --_bg: var(--lsfm-bg, light-dark(#ffffff, #1b1f27));
    --_panel: var(--lsfm-panel, light-dark(#f6f7f9, #222732));
    --_sunken: var(--lsfm-sunken, light-dark(#eaecf0, #12151c));
    --_control: var(--lsfm-control, light-dark(#ffffff, #2b3240));
    --_hover: var(--lsfm-hover, light-dark(#eaecf0, #394253));
    --_line: var(--lsfm-border, light-dark(#e2e5ea, #323947));
    --_edge: var(--lsfm-control-border, light-dark(#cbd1da, #465064));
    --_text: var(--lsfm-text, light-dark(#1a1f29, #e6e9ef));
    --_muted: var(--lsfm-muted, light-dark(#5b6472, #a0aabb));
    --_accent: var(--lsfm-accent, light-dark(#2563eb, #2f6fed));
    --_accent-strong: var(--lsfm-accent-strong, light-dark(#1d4ed8, #4a84f5));
    --_danger: var(--lsfm-danger, light-dark(#b42318, #ff8a80));
    --_selected: var(--lsfm-selected, light-dark(#fbe4fb, #4b2352));
    --_radius: var(--lsfm-radius, 6px);
    --_font: var(--lsfm-font, 13px system-ui, -apple-system, "Segoe UI", Roboto, sans-serif);
    accent-color: var(--_accent);
    color-scheme: var(--lsfm-color-scheme, light dark);
  }
  * { scrollbar-width: thin; scrollbar-color: var(--_edge) transparent; }

  button, input::file-selector-button {
    padding: 3px 10px;
    font: inherit;
    color: var(--_text);
    background: var(--_control);
    border: 1px solid var(--_edge);
    border-radius: var(--_radius);
    cursor: pointer;
  }
  input::file-selector-button { margin-right: 8px; }
  button:hover:not(:disabled), input::file-selector-button:hover {
    background: var(--_hover);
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
    background: var(--_control);
    box-shadow: 0 1px 2px rgba(16, 24, 40, 0.16);
  }
`;
