/**
 * The picture view: an image, the lines over it and what is drawn with them, on
 * a WebGL2 canvas with zoom, pan, selection and dragging. A context that the
 * browser takes away is made again with what was on the canvas.
 */

import type { ArrayInfo, Reply } from "./transport";
import { distanceSquared } from "./geometry";
import { DRAWING, Notice } from "./notice";
import { STAGE } from "./theme";

/** The stage's color as WebGL takes it. */
function stageColor(): [number, number, number] {
  const channel = (at: number) => parseInt(STAGE.slice(at, at + 2), 16) / 255;
  return [channel(1), channel(3), channel(5)];
}

/** A gray image of 8 bit, one byte per pixel. */
export interface Gray {
  pixels: Uint8Array;
  width: number;
  height: number;
}

/** A color image of 8 bit, red, green and blue of each pixel. */
export type Rgb = Gray;

/** Where the image lies on the canvas, in CSS pixels. */
interface View {
  /** Screen pixels per image pixel. */
  scale: number;
  left: number;
  top: number;
}

/** The least distance between two lines of the grid, in screen pixels. */
const GRID_SPACING = 50;

/** How near to a line a click has to be to select it, in screen pixels. */
export const PICK_DISTANCE = 6;

/** How near to an end of the selected line a press drags that end. */
const GRAB_DISTANCE = 8;

/** What a press on the selected line takes hold of. */
interface Grab {
  line: number;
  part: "start" | "end" | "line";
  /** The end points the line was shown at. */
  ends: number[];
}

/**
 * The color maps a layer or the image can be drawn with, by the number the
 * shader knows each as. "auto" draws the image gray and a layer in "jet".
 */
export const COLOR_MAPS = ["auto", "gray", "jet", "hot", "cold", "hues"] as const;

export type ColorMap = (typeof COLOR_MAPS)[number];

/**
 * How the image, the lines and what goes with them are drawn, as the page starts
 * with it. The normals' length is in image pixels.
 */
export const DISPLAY = {
  image: true,
  colors: false,
  smooth: false,
  map: "auto" as ColorMap,
  arrowColor: "#00e659",
  lines: true,
  normals: false,
  marks: false,
  color: "#ffb000",
  length: 10,
  grid: false,
  /** Whether the grid lies behind the image and reaches over the whole view. */
  behind: false,
};

export type Display = typeof DISPLAY;

const IMAGE_VERTEX = `#version 300 es
uniform vec4 rect;
uniform vec2 canvas;
out vec2 uv;
void main() {
  uv = vec2(gl_VertexID & 1, gl_VertexID >> 1);
  vec2 p = (rect.xy + uv * rect.zw) / canvas;
  gl_Position = vec4(p.x * 2.0 - 1.0, 1.0 - p.y * 2.0, 0.0, 1.0);
}`;

const IMAGE_FRAGMENT = `#version 300 es
precision highp float;
uniform sampler2D pixels;
// a number of COLOR_MAPS, or 0 for the texture's own colors
uniform int map;
in vec2 uv;
out vec4 color;
vec3 ramp(float v) {
  return clamp(3.0 * v - vec3(0.0, 1.0, 2.0), 0.0, 1.0);
}
void main() {
  vec3 own = texture(pixels, uv).rgb;
  float v = own.r;
  vec3 shown = own;
  if (map == 1) {
    shown = vec3(v);
  } else if (map == 2) {
    shown = clamp(1.5 - abs(4.0 * v - vec3(3.0, 2.0, 1.0)), 0.0, 1.0);
  } else if (map == 3) {
    shown = ramp(v);
  } else if (map == 4) {
    shown = ramp(v).bgr;
  } else if (map == 5) {
    // round the circle of hues, for a layer of angles
    shown = clamp(abs(mod(6.0 * v + vec3(0.0, 4.0, 2.0), 6.0) - 3.0) - 1.0, 0.0, 1.0);
  }
  color = vec4(shown, 1.0);
}`;

// a quad of constant width on the screen along each line; pixel (x, y) of the
// image has its middle at (x + 0.5, y + 0.5)
const LINE_VERTEX = `#version 300 es
uniform vec3 view;
uniform vec2 canvas;
uniform float halfWidth;
uniform float reach;
layout(location = 0) in vec4 ends;
layout(location = 1) in vec2 normal;
// lines of one buffer are drawn in two inks: each call draws the lines of one
// group, and without a group per line all are of the first
layout(location = 2) in float group;
uniform float only;
void main() {
  vec2 first = ends.xy;
  vec2 second = ends.zw;
  // with a reach, the line's normal of that length from its middle instead
  if (reach > 0.0) {
    first = (ends.xy + ends.zw) * 0.5;
    second = first + reach * normal;
  }
  vec2 a = (first + 0.5) * view.x + view.yz;
  vec2 b = (second + 0.5) * view.x + view.yz;
  float size = length(b - a);
  vec2 along = size > 0.0 ? (b - a) / size : vec2(1.0, 0.0);
  vec2 across = vec2(-along.y, along.x);
  vec2 p = (gl_VertexID >> 1) == 0 ? a - along * halfWidth : b + along * halfWidth;
  p += across * ((gl_VertexID & 1) == 0 ? -halfWidth : halfWidth);
  p /= canvas;
  gl_Position = group == only
    ? vec4(p.x * 2.0 - 1.0, 1.0 - p.y * 2.0, 0.0, 1.0)
    : vec4(2.0, 2.0, 2.0, 1.0); // outside, so not drawn
}`;

// a square at the start of each line, or an arrowhead with its tip at the end,
// both of a constant size on the screen
const MARK_VERTEX = `#version 300 es
uniform vec3 view;
uniform vec2 canvas;
uniform float size;
uniform bool head;
layout(location = 0) in vec4 ends;
void main() {
  vec2 a = (ends.xy + 0.5) * view.x + view.yz;
  vec2 b = (ends.zw + 0.5) * view.x + view.yz;
  vec2 p;
  if (head) {
    float far = length(b - a);
    vec2 along = far > 0.0 ? (b - a) / far : vec2(1.0, 0.0);
    vec2 across = vec2(-along.y, along.x);
    p = gl_VertexID == 0
      ? b
      : b - along * 2.0 * size + across * (gl_VertexID == 1 ? size : -size);
  } else {
    p = a + size * (2.0 * vec2(gl_VertexID & 1, gl_VertexID >> 1) - 1.0);
  }
  p /= canvas;
  gl_Position = vec4(p.x * 2.0 - 1.0, 1.0 - p.y * 2.0, 0.0, 1.0);
}`;

// per arrow the stem and two strokes of the head, a quarter as long as the stem
// and 0.4 rad to each side of it
const ARROW_VERTEX = `#version 300 es
uniform vec3 view;
uniform vec2 canvas;
layout(location = 0) in vec4 ends;
void main() {
  vec2 a = (ends.xy + 0.5) * view.x + view.yz;
  vec2 b = (ends.zw + 0.5) * view.x + view.yz;
  vec2 p = gl_VertexID == 0 ? a : b;
  if (gl_VertexID == 3 || gl_VertexID == 5) {
    float turn = gl_VertexID == 3 ? 0.4 : -0.4;
    mat2 turned = mat2(cos(turn), sin(turn), -sin(turn), cos(turn));
    p = b + turned * (a - b) * 0.25;
  }
  p /= canvas;
  gl_Position = vec4(p.x * 2.0 - 1.0, 1.0 - p.y * 2.0, 0.0, 1.0);
}`;

const LINE_FRAGMENT = `#version 300 es
precision highp float;
uniform vec4 ink;
out vec4 color;
void main() {
  color = ink;
}`;

/** The most one can zoom in, in screen pixels per image pixel. */
const MAX_SCALE = 64;

/** The image pixels left around a line that is zoomed to. */
const ZOOM_MARGIN = 8;

/**
 * The distance of the grid's lines in image pixels: the least 1, 2 or 5 times a
 * power of ten that is wide enough on the screen.
 *
 * @param scale - Screen pixels per image pixel, above 0.
 */
function gridStep(scale: number): number {
  for (let power = 1; ; power *= 10) {
    for (const digit of [1, 2, 5]) {
      if (digit * power * scale >= GRID_SPACING) {
        return digit * power;
      }
    }
  }
}

/** The ink of a ground truth line, as red, green and blue from 0 to 1. */
const TRUTH_INK = [77 / 255, 163 / 255, 1] as const;

/** The inks of what has a partner and what has none, lines and truth lines. */
const MATCHED_INK = [47 / 255, 220 / 255, 90 / 255] as const;
const UNMATCHED_INK = [1, 82 / 255, 82 / 255] as const;
const MISSED_INK = [1, 240 / 255, 60 / 255] as const;

/** What of the ground truth is drawn over the image. */
export interface Overlay {
  /** x1, y1, x2, y2 of each ground truth line. */
  truth: Float32Array;
  /** 1 for each truth line that has no partner; null where none is known. */
  missed: Uint8Array | null;
  /** The same of each detected line, in the lines' order. */
  unmatched: Uint8Array | null;
  /** The chosen truth line and the lines that are its partners, or null. */
  chosen: { truth: number; partners: number[] } | null;
  /** Whether only the chosen ones are drawn, and no other line. */
  alone: boolean;
}

/** Segments drawn over the lines, all in one ink. */
export interface Part {
  /** x1, y1, x2, y2 of each, in image pixels. */
  ends: Float32Array;
  ink: readonly [number, number, number];
  /** Half the width in screen pixels; a segment without length is a square. */
  halfWidth: number;
}

/**
 * The values of the gradient arrows, as the page starts with them. A session's
 * block is 1 pixel; the page's is wide enough to read the arrows with the image
 * fitted.
 */
export const ARROWS = { cell: 8, threshold: 10, scaled: true };

/** The canvas: an image and the lines over it, with zoom and pan. */
export class Canvas {
  private gl!: WebGL2RenderingContext;
  private imageProgram!: WebGLProgram;
  private lineProgram!: WebGLProgram;
  private texture!: WebGLTexture;
  private segments!: WebGLBuffer;
  private lineLayout!: WebGLVertexArrayObject;
  private noLayout!: WebGLVertexArrayObject;
  private view: View = { scale: 1, left: 0, top: 0 };
  /** Whether the image is fitted and follows the canvas's size. */
  private fitted = true;
  /** Whether the next image is another one, to be fitted. */
  private another = false;
  private width = 0;
  private height = 0;
  /** Whether the image shown is a layer, which "auto" draws in colors. */
  private layer = false;
  /** The image in its colors, drawn for the image where that is asked for. */
  private colors: Rgb | null = null;
  private colorTexture!: WebGLTexture;
  private count = 0;
  private scheduled = false;
  private selected = -1;
  private image: Gray | null = null;
  private markProgram!: WebGLProgram;
  private grid!: WebGLBuffer;
  private gridLayout!: WebGLVertexArrayObject;
  private display: Display = { ...DISPLAY };
  private markLayout!: WebGLVertexArrayObject;
  /** The lines as they are: x1, y1, x2, y2 and the normal of each. */
  private lines: Float32Array = new Float32Array();
  /** Where the selected line is drawn instead, or null. */
  private moved: readonly number[] | null = null;
  private handles!: WebGLBuffer;
  private handleLayout!: WebGLVertexArrayObject;
  /** The lines as they were before the last step, where they are shown. */
  private before!: WebGLBuffer;
  private beforeLayout!: WebGLVertexArrayObject;
  private beforeCount = 0;
  private arrowProgram!: WebGLProgram;
  private arrows!: WebGLBuffer;
  private arrowLayout!: WebGLVertexArrayObject;
  private arrowCount = 0;
  private cross!: WebGLBuffer;
  private crossLayout!: WebGLVertexArrayObject;
  private crossShown = false;
  private truth!: WebGLBuffer;
  private truthLayout!: WebGLVertexArrayObject;
  private truthCount = 0;
  private truthGroups!: WebGLBuffer;
  private lineGroups!: WebGLBuffer;
  /** Whether the lines, and the truth lines, have a group each. */
  private grouped = false;
  private missed = false;
  /** The chosen truth line, and its partners among the lines. */
  private halo!: WebGLBuffer;
  private haloLayout!: WebGLVertexArrayObject;
  private haloCount = 0;
  private partners!: WebGLBuffer;
  private partnerLayout!: WebGLVertexArrayObject;
  private partnerCount = 0;
  private alone = false;
  /** What other parts of the view draw over the lines, by their names. */
  private readonly extraParts = new Map<string, Part[]>();
  /** The same in the context's buffers. */
  private readonly extras = new Map<
    string,
    (Omit<Part, "ends"> & {
      layout: WebGLVertexArrayObject;
      buffer: WebGLBuffer;
      count: number;
    })[]
  >();
  private press: {
    x: number;
    y: number;
    /** Where the view was last panned to. */
    panned: [number, number];
    moved: boolean;
    /** What of the selected line is under the press. */
    grab: Grab | null;
    /** The image position of the press. */
    from: [number, number];
    /** Where the line has been dragged to, once it is being dragged. */
    dragged: number[] | null;
  } | null = null;
  /**
   * Called with the image position of a click, the reach of a click and whether
   * the click was on the selected line.
   */
  clicked: (x: number, y: number, reach: number, grabbed: boolean) => void = () => {};
  /** The end points of the selected line as it is shown, if it may be dragged. */
  grabbable: () => number[] | null = () => null;
  /** Called when a drag of the selected line begins. */
  dragStarted: () => void = () => {};
  /** Called with the end points a line has been dragged to. */
  dragged: (line: number, ends: number[]) => void = () => {};
  /** Called with the pixel under the pointer, null where there is none. */
  hovered: (pixel: { x: number; y: number } | null) => void = () => {};
  /** Told of the view of each frame, all in the canvas's own pixels. */
  drawn: (
    scale: number,
    left: number,
    top: number,
    width: number,
    height: number,
  ) => void = () => {};

  private disposed = false;
  /** Says why nothing is drawn, while there is no context to draw with. */
  private readonly notice = new Notice();
  /** When the last lost context was replaced by a new element. */
  private replaced = -Infinity;
  /** What is on the canvas besides what the fields above hold, to be drawn anew. */
  private beforeEnds: Float32Array | null = null;
  private arrowEnds: Float32Array | null = null;
  private markEnds: readonly number[] | null = null;
  private overlay: Overlay | null = null;
  private readonly sizes = new ResizeObserver(() => this.resize());
  private readonly sights = new IntersectionObserver((entries) => {
    if (entries.some((entry) => entry.isIntersecting)) {
      this.recover(false);
    }
  });

  constructor(private element: HTMLCanvasElement) {
    try {
      this.initialize();
    } catch (error) {
      this.notice.show(element, DRAWING.unsupported);
      throw error;
    }
    this.watch();
  }

  /** Make the context's programs and buffers, which a lost context loses. */
  private initialize(): void {
    const element = this.element;
    const gl = element.getContext("webgl2", { antialias: true });
    if (gl === null) {
      throw new Error("this browser offers no WebGL2");
    }
    this.gl = gl;
    this.imageProgram = this.program(IMAGE_VERTEX, IMAGE_FRAGMENT);
    this.lineProgram = this.program(LINE_VERTEX, LINE_FRAGMENT);
    this.markProgram = this.program(MARK_VERTEX, LINE_FRAGMENT);
    this.texture = gl.createTexture();
    this.colorTexture = gl.createTexture();
    this.segments = gl.createBuffer();
    this.noLayout = gl.createVertexArray();
    this.lineLayout = gl.createVertexArray();
    gl.bindVertexArray(this.lineLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 24, 0);
    gl.vertexAttribDivisor(0, 1);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 2, gl.FLOAT, false, 24, 16);
    gl.vertexAttribDivisor(1, 1);
    // the selected line once more, on top: one instance from its place
    this.markLayout = gl.createVertexArray();
    gl.bindVertexArray(this.markLayout);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribDivisor(0, 1);
    // its two ends, each a line without length, which draws as a square
    this.handles = gl.createBuffer();
    this.handleLayout = gl.createVertexArray();
    gl.bindVertexArray(this.handleLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.handles);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.before = gl.createBuffer();
    this.beforeLayout = gl.createVertexArray();
    gl.bindVertexArray(this.beforeLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.before);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.arrowProgram = this.program(ARROW_VERTEX, LINE_FRAGMENT);
    this.arrows = gl.createBuffer();
    this.arrowLayout = gl.createVertexArray();
    gl.bindVertexArray(this.arrowLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.arrows);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.grid = gl.createBuffer();
    this.gridLayout = gl.createVertexArray();
    gl.bindVertexArray(this.gridLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.grid);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.cross = gl.createBuffer();
    this.crossLayout = gl.createVertexArray();
    gl.bindVertexArray(this.crossLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.cross);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.truth = gl.createBuffer();
    this.truthLayout = gl.createVertexArray();
    gl.bindVertexArray(this.truthLayout);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.truth);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
    gl.vertexAttribDivisor(0, 1);
    this.truthGroups = gl.createBuffer();
    this.lineGroups = gl.createBuffer();
    // a byte per instance, enabled only while there are groups
    for (const [layout, groups] of [
      [this.truthLayout, this.truthGroups],
      [this.lineLayout, this.lineGroups],
    ]) {
      gl.bindVertexArray(layout);
      gl.bindBuffer(gl.ARRAY_BUFFER, groups);
      gl.vertexAttribPointer(2, 1, gl.UNSIGNED_BYTE, false, 1, 0);
      gl.vertexAttribDivisor(2, 1);
    }
    this.halo = gl.createBuffer();
    this.haloLayout = gl.createVertexArray();
    this.partners = gl.createBuffer();
    this.partnerLayout = gl.createVertexArray();
    for (const [layout, ends] of [
      [this.haloLayout, this.halo],
      [this.partnerLayout, this.partners],
    ]) {
      gl.bindVertexArray(layout);
      gl.bindBuffer(gl.ARRAY_BUFFER, ends);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
      gl.vertexAttribDivisor(0, 1);
    }
  }

  /** Follow the element: its size, its visibility, the pointer and its context. */
  private watch(): void {
    const element = this.element;
    this.sizes.observe(element);
    this.sights.observe(element);
    this.listen();
    element.addEventListener("pointerenter", () => this.recover(true));
    element.addEventListener("webglcontextlost", (event) => {
      event.preventDefault(); // the browser may give the context back
      this.scheduled = false;
      element.dataset.lost = "true";
      setTimeout(() => {
        this.recover(false);
        // the browser may have given it back, or a new element may be there,
        // which says for itself why it has nothing
        if (!this.disposed && element === this.element && this.gl.isContextLost()) {
          this.notice.show(this.element, DRAWING.lost);
        }
      }, 500);
    });
    element.addEventListener("webglcontextrestored", () => {
      if (element === this.element && !this.disposed) {
        this.initialize();
        this.restoreContent();
      }
    });
  }

  /**
   * Replace an element whose context stays lost, as that of a browser which has
   * given too many out. Without a person asking, that is done at most every ten
   * seconds, so that views which take each other's context do not loop.
   */
  private recover(asked: boolean): void {
    const hidden = this.element.getClientRects().length === 0;
    if (this.disposed || hidden || !this.gl.isContextLost()) {
      return;
    }
    const now = performance.now();
    if (!asked && now - this.replaced < 10_000) {
      return;
    }
    this.replaced = now;
    const fresh = this.element.cloneNode() as HTMLCanvasElement;
    delete fresh.dataset.lost;
    this.sizes.disconnect();
    this.sights.disconnect();
    this.element.replaceWith(fresh);
    this.element = fresh;
    this.press = null;
    this.watch(); // first, so that a pointer asks again where this attempt fails
    try {
      this.initialize();
    } catch {
      this.element.dataset.lost = "true";
      this.notice.show(this.element, DRAWING.refused);
      return;
    }
    this.restoreContent();
  }

  /** Hand a new context what was on the canvas. */
  private restoreContent(): void {
    delete this.element.dataset.lost;
    this.notice.hide();
    const { image, lines, selected, moved } = this;
    const view = this.view;
    this.image = null;
    if (image !== null) {
      this.setImage(image, this.element.dataset.shown ?? "image");
    }
    this.setColors(this.colors);
    this.setLines(Float64Array.from(lines));
    this.setBefore(this.beforeEnds);
    this.setArrows(this.arrowEnds);
    this.setMark(this.markEnds);
    this.setOverlay(this.overlay);
    this.extras.clear();
    for (const [name, parts] of this.extraParts) {
      this.setExtra(name, parts);
    }
    this.moved = moved;
    this.selected = selected;
    this.view = view;
    this.resize();
  }

  private program(vertex: string, fragment: string): WebGLProgram {
    const gl = this.gl;
    const program = gl.createProgram();
    for (const [type, source] of [
      [gl.VERTEX_SHADER, vertex],
      [gl.FRAGMENT_SHADER, fragment],
    ] as const) {
      const shader = gl.createShader(type)!;
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      gl.attachShader(program, shader);
    }
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
      throw new Error(`the shaders do not link: ${gl.getProgramInfoLog(program)}`);
    }
    return program;
  }

  /**
   * Show another image. One of another size is fitted into the canvas.
   *
   * @param image - The gray values.
   * @param name - What it is: "image", shown in gray, or a layer's name,
   *   shown in colors.
   */
  setImage(image: Gray, name: string): void {
    this.element.dataset.shown = name;
    if (image === this.image) {
      return; // it is there already
    }
    this.image = image;
    const { width, height } = image;
    this.upload(this.texture, image.pixels, width, height, 1);
    this.layer = name !== "image";
    if (this.another || width !== this.width || height !== this.height) {
      this.another = false;
      this.width = width;
      this.height = height;
      this.fit();
    }
  }

  /** Draw segments over the lines under a name, or with null take them away. */
  setExtra(name: string, parts: Part[] | null): void {
    const gl = this.gl;
    for (const { layout, buffer } of this.extras.get(name) ?? []) {
      gl.deleteVertexArray(layout);
      gl.deleteBuffer(buffer);
    }
    const made = (parts ?? []).map(({ ends, ink, halfWidth }) => {
      const layout = gl.createVertexArray();
      const buffer = gl.createBuffer();
      gl.bindVertexArray(layout);
      gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
      gl.bufferData(gl.ARRAY_BUFFER, ends, gl.STATIC_DRAW);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
      gl.vertexAttribDivisor(0, 1);
      return { layout, buffer, count: ends.length / 4, ink, halfWidth };
    });
    const key = `extra${name[0].toUpperCase()}${name.slice(1)}`;
    if (parts === null || parts.length === 0) {
      this.extraParts.delete(name);
      this.extras.delete(name);
      delete this.element.dataset[key];
    } else {
      this.extraParts.set(name, parts);
      this.extras.set(name, made);
      this.element.dataset[key] = String(made.reduce((sum, { count }) => sum + count, 0));
    }
    this.redraw();
  }

  /**
   * Hand over the image in its colors, or with null none. It is drawn in the
   * image's place where `colors` of the display asks for it.
   */
  setColors(colors: Rgb | null): void {
    this.colors = colors;
    if (colors === null) {
      delete this.element.dataset.colored;
    } else {
      this.upload(this.colorTexture, colors.pixels, colors.width, colors.height, 3);
      this.element.dataset.colored = "true";
    }
    this.redraw();
  }

  /** Fill a texture, thinned out where it is larger than a texture can be. */
  private upload(
    texture: WebGLTexture,
    pixels: Uint8Array,
    width: number,
    height: number,
    channels: 1 | 3,
  ): void {
    const gl = this.gl;
    const limit = gl.getParameter(gl.MAX_TEXTURE_SIZE) as number;
    const step = Math.ceil(Math.max(width, height) / limit);
    if (step > 1) {
      const thinned = new Uint8Array(
        channels * Math.ceil(width / step) * Math.ceil(height / step),
      );
      let next = 0;
      for (let y = 0; y < height; y += step) {
        for (let x = 0; x < width; x += step) {
          for (let channel = 0; channel < channels; channel++) {
            thinned[next++] = pixels[channels * (y * width + x) + channel];
          }
        }
      }
      pixels = thinned;
    }
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage2D(
      gl.TEXTURE_2D,
      0,
      channels === 1 ? gl.R8 : gl.RGB8,
      Math.ceil(width / step),
      Math.ceil(height / step),
      0,
      channels === 1 ? gl.RED : gl.RGB,
      gl.UNSIGNED_BYTE,
      pixels,
    );
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
  }

  /** Give the graphics context back, of which a browser has only so many. */
  dispose(): void {
    this.disposed = true;
    this.notice.hide();
    this.sizes.disconnect();
    this.sights.disconnect();
    this.gl.getExtension("WEBGL_lose_context")?.loseContext();
  }

  /** Fit the next image shown, whatever its size. */
  loaded(): void {
    this.another = true;
  }

  /**
   * Show other lines. None of them is marked then, and a drag goes on until
   * `select` marks another line than the dragged one.
   *
   * @param lines - x1, y1, x2, y2 and the normal of each line.
   */
  setLines(lines: Float64Array): void {
    const gl = this.gl;
    this.lines = new Float32Array(lines);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
    // a copy: the selected line's place in the buffer is written over
    gl.bufferData(gl.ARRAY_BUFFER, this.lines, gl.DYNAMIC_DRAW);
    this.count = lines.length / 6;
    this.group(this.lineLayout, this.lineGroups, null);
    this.grouped = false; // the groups were of the lines before
    delete this.element.dataset.matched;
    this.selected = -1;
    this.moved = null;
    this.update();
  }

  /**
   * Show the lines as they were before, under the current ones.
   *
   * @param ends - x1, y1, x2, y2 of each line, or null to show none.
   */
  setBefore(ends: Float32Array | null): void {
    this.beforeEnds = ends;
    if (ends === null) {
      this.beforeCount = 0;
      delete this.element.dataset.before;
    } else {
      const gl = this.gl;
      gl.bindBuffer(gl.ARRAY_BUFFER, this.before);
      gl.bufferData(gl.ARRAY_BUFFER, ends, gl.STATIC_DRAW);
      this.beforeCount = ends.length / 4;
      this.element.dataset.before = String(this.beforeCount);
    }
    this.redraw();
  }

  /**
   * Show arrows over the image, under the lines.
   *
   * @param ends - x1, y1, x2, y2 of each arrow, from tail to tip, or null to
   *   show none.
   */
  setArrows(ends: Float32Array | null): void {
    this.arrowEnds = ends;
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.arrows);
    gl.bufferData(gl.ARRAY_BUFFER, ends ?? new Float32Array(), gl.STATIC_DRAW);
    this.arrowCount = ends === null ? 0 : ends.length / 4;
    if (ends === null) {
      delete this.element.dataset.arrows;
    } else {
      this.element.dataset.arrows = String(this.arrowCount);
    }
    this.redraw();
  }

  /**
   * Mark a place with a line over everything, or with null nothing.
   *
   * @param ends - x1, y1, x2, y2.
   */
  setMark(ends: readonly number[] | null): void {
    this.markEnds = ends;
    this.crossShown = ends !== null;
    if (ends === null) {
      delete this.element.dataset.mark;
    } else {
      const gl = this.gl;
      gl.bindBuffer(gl.ARRAY_BUFFER, this.cross);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(ends), gl.DYNAMIC_DRAW);
      this.element.dataset.mark = ends.join();
    }
    this.redraw();
  }

  /**
   * Draw the ground truth over the image, under the lines, or with null none.
   * It is uploaded here, so that a frame costs one call however much it is.
   */
  setOverlay(overlay: Overlay | null): void {
    this.overlay = overlay;
    const gl = this.gl;
    this.truthCount = overlay === null ? 0 : overlay.truth.length / 4;
    this.missed = !!overlay?.missed;
    this.grouped = overlay?.unmatched?.length === this.count;
    this.group(this.truthLayout, this.truthGroups, overlay?.missed ?? null);
    const unmatched = this.grouped ? overlay!.unmatched : null;
    this.group(this.lineLayout, this.lineGroups, unmatched);
    delete this.element.dataset.truth;
    delete this.element.dataset.matched;
    this.highlight(overlay);
    if (overlay !== null) {
      gl.bindBuffer(gl.ARRAY_BUFFER, this.truth);
      gl.bufferData(gl.ARRAY_BUFFER, overlay.truth, gl.STATIC_DRAW);
      this.element.dataset.truth = String(this.truthCount);
      if (overlay.missed && unmatched) {
        const matched = (groups: Uint8Array) =>
          groups.reduce((sum, group) => sum - group, groups.length);
        this.element.dataset.matched = `${matched(unmatched)},${matched(overlay.missed)}`;
      }
    }
    this.redraw();
  }

  /** Upload the chosen truth line and its partners. */
  private highlight(overlay: Overlay | null): void {
    const gl = this.gl;
    const chosen = overlay?.chosen ?? null;
    this.alone = overlay?.alone ?? false;
    this.haloCount = chosen === null ? 0 : 1;
    this.partnerCount = chosen === null ? 0 : chosen.partners.length;
    delete this.element.dataset.highlight;
    delete this.element.dataset.alone;
    if (this.alone) {
      this.element.dataset.alone = "true";
    }
    if (chosen === null) {
      return;
    }
    const at = 4 * chosen.truth;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.halo);
    gl.bufferData(gl.ARRAY_BUFFER, overlay!.truth.slice(at, at + 4), gl.STATIC_DRAW);
    const ends = new Float32Array(4 * chosen.partners.length);
    chosen.partners.forEach((line, place) => {
      ends.set(this.lines.subarray(6 * line, 6 * line + 4), 4 * place);
    });
    gl.bindBuffer(gl.ARRAY_BUFFER, this.partners);
    gl.bufferData(gl.ARRAY_BUFFER, ends, gl.STATIC_DRAW);
    this.element.dataset.highlight = `${chosen.truth}:${chosen.partners.join()}`;
  }

  /** Draw lines of one of the buffers of ends in one ink. */
  private drawEnds(
    layout: WebGLVertexArrayObject,
    count: number,
    ink: readonly [number, number, number],
    halfWidth: number,
  ): void {
    const gl = this.gl;
    const uniform = (name: string) => gl.getUniformLocation(this.lineProgram, name);
    if (count > 0) {
      gl.bindVertexArray(layout);
      gl.uniform1f(uniform("halfWidth"), halfWidth * window.devicePixelRatio);
      gl.uniform4f(uniform("ink"), ...ink, 1);
      gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, count);
    }
  }

  /** State what the lines' colors come from, or with null that they have none. */
  coloredBy(from: string | null): void {
    if (from === null) {
      delete this.element.dataset.colors;
    } else {
      this.element.dataset.colors = from;
    }
  }

  /** Give each instance of a layout its group, or with null none. */
  private group(
    layout: WebGLVertexArrayObject,
    buffer: WebGLBuffer,
    groups: Uint8Array | null,
  ): void {
    const gl = this.gl;
    gl.bindVertexArray(layout);
    if (groups === null) {
      gl.disableVertexAttribArray(2);
    } else {
      gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
      gl.bufferData(gl.ARRAY_BUFFER, groups, gl.STATIC_DRAW);
      gl.enableVertexAttribArray(2);
    }
  }

  /**
   * Draw the lines of the bound layout: all in one ink, or those of each group
   * in its own.
   *
   * @param reach - As the shader takes it: 0 for the lines themselves.
   */
  private drawGroups(
    inks: readonly (readonly [number, number, number])[],
    count: number,
    reach = 0,
  ): void {
    const gl = this.gl;
    const uniform = (name: string) => gl.getUniformLocation(this.lineProgram, name);
    gl.uniform1f(uniform("reach"), reach);
    inks.forEach((ink, group) => {
      gl.uniform1f(uniform("only"), group);
      gl.uniform4f(uniform("ink"), ...ink, 1);
      gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, count);
    });
    gl.uniform1f(uniform("only"), 0);
    gl.uniform1f(uniform("reach"), 0);
  }

  /** Mark a line, or none with -1. */
  select(line: number): void {
    if (line !== this.selected) {
      this.restore();
      this.moved = null;
    }
    this.selected = line;
    // what was pressed on is not selected any more: there is nothing to drag
    if (this.press?.grab && this.press.grab.line !== line) {
      this.press = null;
    }
    this.element.dataset.selected = String(line);
    this.update();
  }

  /** Change how the lines are drawn. */
  show(display: Display): void {
    this.display = display;
    this.redraw();
  }

  /**
   * Draw the selected line elsewhere, or with null where it is.
   *
   * @param line - x1, y1, x2, y2 and, where known, the normal there.
   */
  place(line: readonly number[] | null): void {
    this.moved = line;
    this.update();
  }

  /** Put the selected line back into the buffer. */
  private restore(): void {
    if (this.selected >= 0 && this.selected < this.count) {
      const gl = this.gl;
      const own = this.lines.subarray(6 * this.selected, 6 * this.selected + 6);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
      gl.bufferSubData(gl.ARRAY_BUFFER, 24 * this.selected, own);
    }
  }

  /** Bring the selected line and its handles to where they are shown. */
  private update(): void {
    const elsewhere = this.press?.dragged ?? this.moved;
    delete this.element.dataset.moved;
    if (this.selected >= 0 && this.selected < this.count) {
      const gl = this.gl;
      const own = this.lines.subarray(6 * this.selected, 6 * this.selected + 6);
      let shown = own;
      if (elsewhere !== null) {
        this.element.dataset.moved = elsewhere.slice(0, 4).join();
        shown = elsewhereRow(elsewhere, own);
      }
      gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
      gl.bufferSubData(gl.ARRAY_BUFFER, 24 * this.selected, shown);
      const [x1, y1, x2, y2] = shown;
      gl.bindBuffer(gl.ARRAY_BUFFER, this.handles);
      gl.bufferData(
        gl.ARRAY_BUFFER,
        new Float32Array([x1, y1, x1, y1, x2, y2, x2, y2]),
        gl.DYNAMIC_DRAW,
      );
    }
    this.redraw();
  }

  /** What of the selected line a place on the canvas takes hold of. */
  private grab(x: number, y: number): Grab | null {
    const ends = this.selected < 0 ? null : this.grabbable();
    if (ends === null) {
      return null;
    }
    const { scale, left, top } = this.view;
    const [x1, y1, x2, y2] = [0, 1, 2, 3].map(
      (at) => (at % 2 === 0 ? left : top) + (ends[at] + 0.5) * scale,
    );
    const toStart = Math.hypot(x - x1, y - y1);
    const toEnd = Math.hypot(x - x2, y - y2);
    if (Math.min(toStart, toEnd) <= GRAB_DISTANCE) {
      return { line: this.selected, part: toStart <= toEnd ? "start" : "end", ends };
    }
    const near = distanceSquared([x1, y1, x2, y2], 0, x, y) <= PICK_DISTANCE ** 2;
    return near ? { line: this.selected, part: "line", ends } : null;
  }

  /** Pan to an image position if it lies outside the canvas. */
  reveal(x: number, y: number): void {
    const { scale, left, top } = this.view;
    const { clientWidth, clientHeight } = this.element;
    const atX = left + (x + 0.5) * scale;
    const atY = top + (y + 0.5) * scale;
    if (atX < 0 || atY < 0 || atX > clientWidth || atY > clientHeight) {
      this.fitted = false;
      this.setView({
        scale,
        left: left + clientWidth / 2 - atX,
        top: top + clientHeight / 2 - atY,
      });
    }
  }

  /** Zoom to a line, x1, y1, x2, y2, with a margin around it. */
  zoomTo(ends: ArrayLike<number>): void {
    const { clientWidth, clientHeight } = this.element;
    if (this.width === 0 || clientWidth === 0 || clientHeight === 0) {
      return;
    }
    const [x1, y1, x2, y2] = [ends[0], ends[1], ends[2], ends[3]];
    const scale = Math.min(
      MAX_SCALE,
      clientWidth / (Math.abs(x2 - x1) + 2 * ZOOM_MARGIN),
      clientHeight / (Math.abs(y2 - y1) + 2 * ZOOM_MARGIN),
    );
    this.fitted = false;
    this.setView({
      scale,
      left: clientWidth / 2 - ((x1 + x2) / 2 + 0.5) * scale,
      top: clientHeight / 2 - ((y1 + y2) / 2 + 0.5) * scale,
    });
  }

  /** Fit the whole image into the canvas. */
  fit(): void {
    this.fitted = true;
    const { clientWidth, clientHeight } = this.element;
    if (this.width === 0 || clientWidth === 0 || clientHeight === 0) {
      return;
    }
    const scale = Math.min(clientWidth / this.width, clientHeight / this.height);
    this.setView({
      scale,
      left: (clientWidth - this.width * scale) / 2,
      top: (clientHeight - this.height * scale) / 2,
    });
  }

  private setView(view: View): void {
    this.view = view;
    this.element.dataset.view = `${view.scale},${view.left},${view.top}`;
    this.redraw();
  }

  private resize(): void {
    const ratio = window.devicePixelRatio;
    this.element.width = Math.round(this.element.clientWidth * ratio);
    this.element.height = Math.round(this.element.clientHeight * ratio);
    if (this.fitted) {
      this.fit();
    }
    this.draw(); // a canvas of a new size is blank
  }

  private listen(): void {
    const element = this.element;
    const at = (event: MouseEvent): [number, number] => {
      const box = element.getBoundingClientRect();
      return [event.clientX - box.left, event.clientY - box.top];
    };
    element.addEventListener(
      "wheel",
      (event) => {
        event.preventDefault();
        if (this.width === 0) {
          return;
        }
        const [x, y] = at(event);
        const { scale, left, top } = this.view;
        const unit = event.deltaMode === WheelEvent.DOM_DELTA_LINE ? 30 : 1;
        const smallest = Math.min(
          element.clientWidth / this.width,
          element.clientHeight / this.height,
          1,
        );
        const next = Math.min(
          MAX_SCALE,
          Math.max(smallest / 4, scale * Math.exp(-event.deltaY * unit * 0.0015)),
        );
        this.fitted = false;
        this.setView({
          scale: next,
          left: x - ((x - left) * next) / scale,
          top: y - ((y - top) * next) / scale,
        });
      },
      { passive: false },
    );
    // the image position of a place on the canvas; pixel (x, y) has its middle
    // half a pixel right of and below its corner
    const inImage = (x: number, y: number): [number, number] => {
      const { scale, left, top } = this.view;
      return [(x - left) / scale - 0.5, (y - top) / scale - 0.5];
    };
    // a press that moves drags the selected line, or else pans
    element.addEventListener("pointerdown", (event) => {
      if (event.button !== 0) {
        return;
      }
      element.setPointerCapture(event.pointerId);
      const [x, y] = at(event);
      this.press = {
        x,
        y,
        panned: [x, y],
        moved: false,
        grab: this.grab(x, y),
        from: inImage(x, y),
        dragged: null,
      };
    });
    const hover = (x: number, y: number) => {
      const { scale, left, top } = this.view;
      const column = Math.floor((x - left) / scale);
      const row = Math.floor((y - top) / scale);
      const inside = column >= 0 && row >= 0 && column < this.width && row < this.height;
      this.hovered(inside ? { x: column, y: row } : null);
    };
    element.addEventListener("pointerleave", () => this.hovered(null));
    element.addEventListener("pointermove", (event) => {
      const [x, y] = at(event);
      hover(x, y);
      const press = this.press;
      if (press === null) {
        const part = this.grab(x, y)?.part;
        element.style.cursor =
          part === undefined ? "" : part === "line" ? "move" : "grab";
        return;
      }
      const started = !press.moved;
      press.moved ||= Math.hypot(x - press.x, y - press.y) > 3;
      if (!press.moved) {
        return;
      }
      if (press.grab !== null) {
        if (started) {
          this.dragStarted();
        }
        const [toX, toY] = inImage(x, y);
        const [acrossX, acrossY] = [toX - press.from[0], toY - press.from[1]];
        const { part, ends } = press.grab;
        const first = part === "end" ? 0 : 1;
        const second = part === "start" ? 0 : 1;
        press.dragged = [
          ends[0] + first * acrossX,
          ends[1] + first * acrossY,
          ends[2] + second * acrossX,
          ends[3] + second * acrossY,
        ];
        this.update();
        return;
      }
      this.fitted = false;
      const { scale, left, top } = this.view;
      const [fromX, fromY] = press.panned;
      press.panned = [x, y];
      this.setView({ scale, left: left + x - fromX, top: top + y - fromY });
    });
    element.addEventListener("pointerup", (event) => {
      const press = this.press;
      this.press = null;
      if (press === null) {
        return;
      }
      if (press.dragged !== null) {
        this.dragged(this.selected, press.dragged);
      } else if (!press.moved) {
        const [x, y] = inImage(...at(event));
        const reach = PICK_DISTANCE / this.view.scale;
        this.clicked(x, y, reach, press.grab !== null);
      }
    });
    element.addEventListener("pointercancel", () => {
      this.press = null;
      this.update();
    });
  }

  /** Draw once before the next frame, however often this is called. */
  redraw(): void {
    if (!this.scheduled) {
      this.scheduled = true;
      requestAnimationFrame(() => {
        if (this.scheduled) {
          this.draw();
        }
      });
    }
  }

  /** Mark the start and the end of every line. */
  private drawMarks(
    ink: number[],
    scale: number,
    left: number,
    top: number,
    ratio: number,
  ): void {
    const gl = this.gl;
    const program = this.markProgram;
    const uniform = (name: string) => gl.getUniformLocation(program, name);
    const [red, green, blue] = ink;
    gl.useProgram(program);
    gl.uniform3f(uniform("view"), scale, left, top);
    gl.uniform2f(uniform("canvas"), this.element.width, this.element.height);
    gl.uniform4f(uniform("ink"), red, green, blue, 1);
    gl.uniform1i(uniform("head"), 0);
    gl.uniform1f(uniform("size"), 3 * ratio);
    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, this.count);
    gl.uniform1i(uniform("head"), 1);
    gl.uniform1f(uniform("size"), 4 * ratio);
    gl.drawArraysInstanced(gl.TRIANGLES, 0, 3, this.count);
    gl.useProgram(this.lineProgram);
  }

  /**
   * Draw the grid at round image coordinates: lines 1, 2 or 5 times a power of
   * ten pixels apart, those in view. Over the image they end at its edges;
   * behind it they reach over the whole view.
   */
  private drawGrid(scale: number, left: number, top: number, ratio: number): void {
    if (!this.display.grid) {
      delete this.element.dataset.grid;
      return;
    }
    const behind = this.display.behind;
    const gl = this.gl;
    const step = gridStep(this.view.scale);
    this.element.dataset.grid = String(step);
    const ends: number[] = [];
    // the coordinates of an axis that have a line in view; pixel 0 has its
    // middle half a pixel from the image's edge
    const across = (
      size: number,
      start: number,
      room: number,
      add: (at: number) => void,
    ) => {
      const inView = Math.ceil((-start / scale - 0.5) / step);
      const first = behind ? inView : Math.max(0, inView);
      const last = (room - start) / scale - 0.5;
      const end = behind ? last : Math.min(size - 1, last);
      for (let at = first * step; at <= end; at += step) {
        add(at);
      }
    };
    // how far a line runs along the other axis, in image coordinates
    const span = (size: number, start: number, room: number): [number, number] =>
      behind ? [-start / scale - 0.5, (room - start) / scale - 0.5] : [-0.5, size - 0.5];
    const [above, below] = span(this.height, top, this.element.height);
    const [before, after] = span(this.width, left, this.element.width);
    across(this.width, left, this.element.width, (x) => ends.push(x, above, x, below));
    across(this.height, top, this.element.height, (y) => ends.push(before, y, after, y));
    gl.bindBuffer(gl.ARRAY_BUFFER, this.grid);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(ends), gl.STREAM_DRAW);
    const program = this.lineProgram;
    const uniform = (name: string) => gl.getUniformLocation(program, name);
    gl.useProgram(program);
    gl.bindVertexArray(this.gridLayout);
    gl.uniform3f(uniform("view"), scale, left, top);
    gl.uniform2f(uniform("canvas"), this.element.width, this.element.height);
    gl.uniform1f(uniform("halfWidth"), 0.5 * ratio);
    gl.uniform1f(uniform("reach"), 0);
    gl.uniform4f(uniform("ink"), 0.45, 0.75, 1, 0.7);
    // lets the image through, and leaves the canvas opaque
    gl.enable(gl.BLEND);
    gl.blendFuncSeparate(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA, gl.ZERO, gl.ONE);
    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, ends.length / 4);
    gl.disable(gl.BLEND);
  }

  /** Draw now. */
  draw(): void {
    this.scheduled = false;
    const gl = this.gl;
    const ratio = window.devicePixelRatio;
    const { width, height } = this.element;
    const scale = this.view.scale * ratio;
    const left = this.view.left * ratio;
    const top = this.view.top * ratio;
    this.drawn(scale, left, top, width, height);
    gl.viewport(0, 0, width, height);
    // the stage of theme.ts, which shows where no canvas is yet
    gl.clearColor(...stageColor(), 1);
    gl.clear(gl.COLOR_BUFFER_BIT);
    if (this.width === 0) {
      return;
    }
    const uniform = (program: WebGLProgram, name: string) =>
      gl.getUniformLocation(program, name);

    const colored =
      this.display.colors &&
      !this.layer &&
      this.colors?.width === this.width &&
      this.colors.height === this.height;
    const map = this.display.map === "auto" && this.layer ? "jet" : this.display.map;
    gl.useProgram(this.imageProgram);
    gl.bindVertexArray(this.noLayout);
    gl.bindTexture(gl.TEXTURE_2D, colored ? this.colorTexture : this.texture);
    const filter = this.display.smooth ? gl.LINEAR : gl.NEAREST;
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, filter);
    gl.uniform4f(
      uniform(this.imageProgram, "rect"),
      left,
      top,
      this.width * scale,
      this.height * scale,
    );
    gl.uniform2f(uniform(this.imageProgram, "canvas"), width, height);
    gl.uniform1i(
      uniform(this.imageProgram, "map"),
      colored ? 0 : Math.max(1, COLOR_MAPS.indexOf(map)),
    );
    if (this.display.behind) {
      this.drawGrid(scale, left, top, ratio);
      gl.useProgram(this.imageProgram);
      gl.bindVertexArray(this.noLayout);
    }
    if (this.display.image) {
      gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    }
    if (!this.display.behind) {
      this.drawGrid(scale, left, top, ratio);
    }

    if (this.arrowCount > 0) {
      gl.useProgram(this.arrowProgram);
      gl.bindVertexArray(this.arrowLayout);
      gl.uniform3f(uniform(this.arrowProgram, "view"), scale, left, top);
      gl.uniform2f(uniform(this.arrowProgram, "canvas"), width, height);
      gl.uniform4f(uniform(this.arrowProgram, "ink"), ...inkOf(this.display.arrowColor), 1);
      gl.drawArraysInstanced(gl.LINES, 0, 6, this.arrowCount);
    }

    const { lines, normals, marks, color, length } = this.display;
    const ink = inkOf(color);
    const [red, green, blue] = ink;
    gl.useProgram(this.lineProgram);
    gl.uniform3f(uniform(this.lineProgram, "view"), scale, left, top);
    gl.uniform2f(uniform(this.lineProgram, "canvas"), width, height);
    gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 0.75 * ratio);
    gl.uniform1f(uniform(this.lineProgram, "reach"), 0);
    // under the lines and wider, so that both show where they meet
    const truthInks = this.missed ? [TRUTH_INK, MISSED_INK] : [TRUTH_INK];
    if (this.truthCount > 0 && !this.alone) {
      gl.bindVertexArray(this.truthLayout);
      gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 2.25 * ratio);
      this.drawGroups(truthInks, this.truthCount);
    }
    // the chosen truth line in a white rim, its own ink on it
    this.drawEnds(this.haloLayout, this.haloCount, [1, 1, 1], 4.5);
    this.drawEnds(this.haloLayout, this.haloCount, TRUTH_INK, 2.25);
    gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 0.75 * ratio);
    // first and as wide, so that a line that has not changed covers its own
    if (this.beforeCount > 0 && !this.alone) {
      gl.bindVertexArray(this.beforeLayout);
      gl.uniform4f(uniform(this.lineProgram, "ink"), 0, 0.8, 1, 1);
      gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, this.beforeCount);
    }
    if (lines && this.count > 0) {
      gl.bindVertexArray(this.lineLayout);
      const inks = this.grouped
        ? [MATCHED_INK, UNMATCHED_INK]
        : [[red, green, blue] as const];
      if (!this.alone) {
        if (normals) {
          this.drawGroups(inks, this.count, length);
        }
        this.drawGroups(inks, this.count);
        if (marks) {
          this.drawMarks(ink, scale, left, top, ratio);
        }
      }
      this.drawEnds(this.partnerLayout, this.partnerCount, MATCHED_INK, 2);
      if (this.selected >= 0) {
        gl.bindVertexArray(this.markLayout);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
        gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 24, 24 * this.selected);
        gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 2 * ratio);
        gl.uniform4f(uniform(this.lineProgram, "ink"), 1, 0, 1, 1);
        gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, 1);
        gl.bindVertexArray(this.handleLayout);
        gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 5 * ratio);
        gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, 2);
        gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 2.5 * ratio);
        gl.uniform4f(uniform(this.lineProgram, "ink"), 1, 1, 1, 1);
        gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, 2);
      }
    }
    for (const part of [...this.extras.values()].flat()) {
      this.drawEnds(part.layout, part.count, part.ink, part.halfWidth);
    }
    if (this.crossShown) {
      gl.bindVertexArray(this.crossLayout);
      gl.uniform1f(uniform(this.lineProgram, "halfWidth"), ratio);
      gl.uniform4f(uniform(this.lineProgram, "ink"), 1, 0.2, 0.2, 1);
      gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, 1);
    }
  }
}

/** A color "#rrggbb" as red, green and blue from 0 to 1. */
function inkOf(color: string): [number, number, number] {
  const [red, green, blue] = [1, 3, 5].map(
    (at) => parseInt(color.slice(at, at + 2), 16) / 255,
  );
  return [red, green, blue];
}

/**
 * A line drawn elsewhere than it is, as a row for the lines' buffer. Without a
 * normal of its own it takes the perpendicular on the side of the line's one.
 *
 * @param elsewhere - x1, y1, x2, y2 and, where known, the normal.
 * @param own - The line as it is, with its normal.
 */
function elsewhereRow(elsewhere: readonly number[], own: Float32Array): Float32Array {
  const [x1, y1, x2, y2] = elsewhere;
  let [, , , , normalX, normalY] = elsewhere;
  if (normalY === undefined) {
    const far = Math.hypot(x2 - x1, y2 - y1) || 1;
    [normalX, normalY] = [(y1 - y2) / far, (x2 - x1) / far];
    if (normalX * own[4] + normalY * own[5] < 0) {
      [normalX, normalY] = [-normalX, -normalY];
    }
  }
  return new Float32Array([x1, y1, x2, y2, normalX, normalY]);
}

/** The gray image that an answer holds as one of its arrays. */
export function grayOf(reply: Reply, index: number): Gray {
  const [height, width] = (reply.header.arrays as ArrayInfo[])[index].shape;
  return { pixels: new Uint8Array(reply.buffers[index]), width, height };
}

/** Whether two gray images hold the same pixels. */
export function sameGray(first: Gray | null, second: Gray): boolean {
  return (
    first !== null &&
    first.width === second.width &&
    first.height === second.height &&
    first.pixels.every((value, index) => value === second.pixels[index])
  );
}

/** The end points of lines, which are rows of x1, y1, x2, y2 and a normal. */
export function endsOf(lines: Float64Array): Float32Array {
  const ends = new Float32Array((lines.length / 6) * 4);
  for (let from = 0, to = 0; from < lines.length; from += 6, to += 4) {
    ends[to] = lines[from];
    ends[to + 1] = lines[from + 1];
    ends[to + 2] = lines[from + 2];
    ends[to + 3] = lines[from + 3];
  }
  return ends;
}
