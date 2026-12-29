/** What the parts of the page do, in a section that is closed at first. */

/** The parts, and a short text on each. */
const HELP: [string, string][] = [
  [
    "Image",
    "Choose a file, drop one onto the page or load an example. The wheel zooms " +
      "about the pointer, dragging pans.",
  ],
  [
    "Detect",
    "The preprocessing of the image, the detector and its parameters. A preset " +
      "or the profile's sliders set several at once; Reset parameters goes " +
      "back to the detector's own values.",
  ],
  [
    "Display",
    "What is drawn: the image in color or through a color map, the lines with " +
      "their normals and marks, a grid over or behind the image. Fit image and " +
      "Zoom to line move the view.",
  ],
  [
    "Arrows",
    "Arrows of the image gradient, or of the phase of a quadrature detector's " +
      "filter, one per block of cell pixels.",
  ],
  [
    "Profile",
    "The mean and deviation across the selected line, and in full the values " +
      "along it and at one position.",
  ],
  [
    "Surface",
    "The mean gradient of the selected line over shifts and rotations, with " +
      "where it is and where Optimize position would move it.",
  ],
  [
    "Lines",
    "Move the selected line by the sliders or in the image, keep or reset it, " +
      "and run Optimize position, Join broken lines and Filter by significance.",
  ],
  ["Tools", "The tools that are added to the session, each with its own values."],
  [
    "Evaluate",
    "Ground truth from a file or an example, scores of the lines against it and " +
      "the lines matching each truth line.",
  ],
];

/** The markup of the section. */
export const HELP_HTML = `    <details data-testid="help">
      <summary data-testid="help-summary">Help</summary>
      <dl class="help">${HELP.map(([term, text]) => `<dt>${term}</dt><dd>${text}</dd>`).join(
        "",
      )}</dl>
    </details>
`;

export const HELP_STYLE = `
  .help { margin: 0; padding: 0 8px 4px; color: var(--_muted); }
  .help dt { font-weight: 600; color: var(--_text); }
  .help dd { margin: 0 0 4px; }
`;
