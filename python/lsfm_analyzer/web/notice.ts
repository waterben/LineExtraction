/**
 * A message over a canvas that cannot draw, so that its area does not stay
 * blank without a word.
 */

import { STAGE } from "./theme";

/** Why a canvas has nothing to show. */
export const DRAWING = {
  lost: "The browser has taken this view's drawing context away. Point at the view to draw it again.",
  refused:
    "The browser gives this view no drawing context. Close other views or reload the page, then point at the view.",
  unsupported: "This browser offers no WebGL2, which this view needs.",
} as const;

export class Notice {
  private box: HTMLElement | null = null;

  /** Say `text` over `canvas`, in the element that holds it. */
  show(canvas: HTMLCanvasElement, text: string): void {
    const holder = canvas.parentElement;
    if (holder === null) {
      return;
    }
    if (this.box === null) {
      this.box = document.createElement("div");
      this.box.dataset.testid = "drawing-notice";
      this.box.setAttribute("role", "status");
      // the pointer passes through to the canvas, which takes a new context then
      this.box.style.cssText =
        "position: absolute; inset: 0; display: flex; align-items: center; " +
        "justify-content: center; padding: 16px; text-align: center; " +
        `background: ${STAGE}; color: #e6e9ef; pointer-events: none;`;
    }
    this.box.textContent = text;
    holder.append(this.box);
  }

  hide(): void {
    this.box?.remove();
  }
}
