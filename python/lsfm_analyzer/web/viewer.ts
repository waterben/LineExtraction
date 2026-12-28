/**
 * The front end of the web Line Analyzer: one view on one session, which it
 * reaches through a transport.
 *
 * `mount(element, transport)` builds the page inside a shadow root of the
 * element. The default export is what a notebook widget renders. Importing the
 * module only registers the element `<lsfm-analyzer>`, where there is a
 * registry to take it.
 */

import { Compare, type Part } from "./compare";
import { RESULTS_STYLE, ToolResults } from "./results";

/** The header of a request or of an answer. */
export type Header = Record<string, unknown>;

/** An answer: its header and one buffer for each entry of `header.arrays`. */
export interface Reply {
  header: Header;
  buffers: ArrayBuffer[];
}

/** What carries requests to a session. Answers arrive in the requests' order. */
export interface Transport {
  request(header: Header, buffers?: readonly ArrayBuffer[]): Promise<Reply>;
  /**
   * Call `changed` whenever something else has changed the session, where the
   * transport hears of that; `edited` says that a selected line can be kept.
   */
  follow?(changed: (edited: boolean) => void): void;
}

/** A transport that holds something to give back. */
export interface ClosableTransport extends Transport {
  /** Give up the connection; requests that are not answered yet stay so. */
  close(): void;
}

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

/** How an answer describes one of its arrays. */
interface ArrayInfo {
  name: string;
  dtype: string;
  shape: number[];
}

/** A parameter of the chosen detector, as the session states it. */
interface Parameter {
  name: string;
  type: "float" | "int" | "bool" | "str";
  value: number | boolean | string;
  description: string;
}

/**
 * The values of a detector's profile: what each slider is called, what it
 * reaches and where it starts.
 */
const PROFILE_SLIDERS = {
  detail: { label: "detail", least: 0, most: 100, start: 50 },
  gap_tolerance: { label: "gap tolerance", least: 0, most: 100, start: 50 },
  min_length: { label: "min length", least: 0, most: 100, start: 50 },
  precision: { label: "precision", least: 0, most: 100, start: 50 },
  contrast_factor: { label: "contrast factor", least: 0.1, most: 2, start: 1 },
  noise_factor: { label: "noise factor", least: 0.5, most: 2, start: 1 },
} as const;

type SliderName = keyof typeof PROFILE_SLIDERS;

const SLIDER_NAMES = Object.keys(PROFILE_SLIDERS) as SliderName[];

type Sliders = Record<SliderName, number>;

/** The values of the profile's sliders, as the page starts with them. */
const FIRST_SLIDERS = Object.fromEntries(
  SLIDER_NAMES.map((name) => [name, PROFILE_SLIDERS[name].start]),
) as Sliders;

/** The properties of an image that are stated, each from 0 to 1. */
const PROPERTIES = {
  contrast: "contrast",
  noise_level: "noise",
  edge_density: "edge density",
  dynamic_range: "dynamic range",
} as const;

/** The session's preprocessing values. */
interface Preprocessing {
  scale: number;
  noise: number;
  blur: number;
}

/** The preprocessing values, and the step of each one's control. */
const PREPROCESSING = { scale: 0.1, noise: 1, blur: 0.5 } as const;

/** An image layer the chosen detector computes besides its lines. */
interface Layer {
  name: string;
  description: string;
}

/** A tool of the session, and one of its values. */
interface ToolInfo {
  name: string;
  tab: string;
  description: string;
  parameters: ToolValue[];
  /** Whether it is run again when the selection or the lines change. */
  follows: boolean;
}

interface ToolValue {
  name: string;
  type: Parameter["type"];
  default: number | boolean | string;
  description: string;
  minimum: number | null;
  maximum: number | null;
  choices: string[] | null;
}

/** The tools that have a button of their own among the lines' controls. */
const FLIPS = { "flip-normals": "Flip normals", "flip-direction": "Flip direction" };

/** The operations whose answer can hold other lines than those shown. */
const REPLACING = ["run_tool", "undo", "repeat_steps"];

/** How a line's profile is sampled, as the page starts with it. */
const PROFILE = { range: 5, per: 1, step: 1, interpolation: "bilinear" };

type ProfileValues = typeof PROFILE;

/**
 * The least and the most of each number of the profile: the range and the
 * sample distance in pixels, and the offsets per pixel.
 */
const PROFILE_BOUNDS = { range: [1, 50], per: [1, 40], step: [0.1, 1000] } as const;

/**
 * How the lines and what goes with them are drawn, as the page starts with it.
 * The normals' length is in image pixels.
 */
const DISPLAY = {
  lines: true,
  normals: false,
  marks: false,
  color: "#ffb000",
  length: 10,
  grid: false,
};

type Display = typeof DISPLAY;

/** The least and the most of the normals' length. */
const NORMAL_BOUNDS = [1, 99] as const;

/** The least distance between two lines of the grid, in screen pixels. */
const GRID_SPACING = 50;

/** The values of the quality surface, as the page starts with them. */
const SURFACE = { shift: 1, rotation: 1, samples: 41, interpolation: "bilinear" };

type SurfaceValues = typeof SURFACE;

/** How the surface is seen at first: turned about the upright axis and tilted. */
const FIRST_SIGHT = { azimuth: -35, elevation: 30 };

/** How far a drag turns the surface, in degrees per screen pixel. */
const TURN = 0.5;

/** How high the surface is drawn, where its sides are 2 wide. */
const SURFACE_HEIGHT = 1.2;

/** How the values between pixels are read. */
const INTERPOLATIONS = ["nearest", "nearest_round", "bilinear", "bicubic"];

/** How near to a line a click has to be to select it, in screen pixels. */
const PICK_DISTANCE = 6;

/** How near to an end of the selected line a press drags that end. */
const GRAB_DISTANCE = 8;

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

/** What a press on the selected line takes hold of. */
interface Grab {
  line: number;
  part: "start" | "end" | "line";
  /** The end points the line was shown at. */
  ends: number[];
}

/** The height of a row of the line table, in CSS pixels, as the styles set it. */
const ROW_HEIGHT = 20;

/** A gray image of 8 bit, one byte per pixel. */
interface Gray {
  pixels: Uint8Array;
  width: number;
  height: number;
}

/** Where the image lies on the canvas, in CSS pixels. */
interface View {
  /** Screen pixels per image pixel. */
  scale: number;
  left: number;
  top: number;
}

/**
 * Talk to the analyzer's server.
 *
 * @param url - The server's WebSocket, `ws://127.0.0.1:PORT/ws?token=...`.
 */
export function webSocketTransport(url: string): ClosableTransport {
  interface Waiting {
    resolve: (reply: Reply) => void;
    reject: (error: Error) => void;
  }
  const socket = new WebSocket(url);
  socket.binaryType = "arraybuffer";
  const waiting = new Map<number, Waiting>();
  let lastId = 0;
  let arriving: Reply | null = null;
  let reason = "the connection to the server is closed";
  const closed = () => new Error(`${reason}; reload the page`);

  const opened = new Promise<void>((resolve, reject) => {
    socket.onopen = () => resolve();
    socket.onclose = (event) => {
      if (event.code === 1009) {
        reason = "the image is too large for the server";
      }
      reject(closed());
      for (const entry of waiting.values()) {
        entry.reject(closed());
      }
      waiting.clear();
    };
  });
  opened.catch(() => {}); // each request reports it

  let followed: (edited: boolean) => void = () => {};
  socket.onmessage = (event: MessageEvent<string | ArrayBuffer>) => {
    if (typeof event.data === "string") {
      const header = JSON.parse(event.data) as Header;
      // a server that shares its session tells of what others change
      if (header.changed !== undefined && header.id === undefined) {
        followed(header.edited === true);
        return;
      }
      arriving = { header, buffers: [] };
    } else {
      arriving?.buffers.push(event.data);
    }
    if (arriving === null) {
      return;
    }
    if (arriving.buffers.length === (arriving.header.arrays as unknown[]).length) {
      const id = arriving.header.id as number;
      waiting.get(id)?.resolve(arriving);
      waiting.delete(id);
      arriving = null;
    }
  };

  return {
    close: () => socket.close(),
    follow: (changed) => {
      followed = changed;
    },
    async request(header, buffers = []) {
      // requests wait here in the order of the calls, and are sent in it
      await opened;
      if (socket.readyState !== WebSocket.OPEN) {
        throw closed();
      }
      const id = ++lastId;
      const answered = new Promise<Reply>((resolve, reject) => {
        waiting.set(id, { resolve, reject });
      });
      socket.send(JSON.stringify({ header: { ...header, id }, buffers: buffers.length }));
      for (const buffer of buffers) {
        socket.send(buffer);
      }
      return answered;
    },
  };
}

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
uniform bool colored;
in vec2 uv;
out vec4 color;
void main() {
  float v = texture(pixels, uv).r;
  color = colored
    ? vec4(clamp(1.5 - abs(4.0 * v - vec3(3.0, 2.0, 1.0)), 0.0, 1.0), 1.0)
    : vec4(vec3(v), 1.0);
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
interface Overlay {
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

/** The canvas: an image and the lines over it, with zoom and pan. */
class Canvas {
  private readonly gl: WebGL2RenderingContext;
  private readonly imageProgram: WebGLProgram;
  private readonly lineProgram: WebGLProgram;
  private readonly texture: WebGLTexture;
  private readonly segments: WebGLBuffer;
  private readonly lineLayout: WebGLVertexArrayObject;
  private readonly noLayout: WebGLVertexArrayObject;
  private view: View = { scale: 1, left: 0, top: 0 };
  /** Whether the image is fitted and follows the canvas's size. */
  private fitted = true;
  /** Whether the next image is another one, to be fitted. */
  private another = false;
  private width = 0;
  private height = 0;
  private colored = false;
  private count = 0;
  private scheduled = false;
  private selected = -1;
  private image: Gray | null = null;
  private readonly markProgram: WebGLProgram;
  private readonly grid: WebGLBuffer;
  private readonly gridLayout: WebGLVertexArrayObject;
  private display: Display = { ...DISPLAY };
  private readonly markLayout: WebGLVertexArrayObject;
  /** The lines as they are: x1, y1, x2, y2 and the normal of each. */
  private lines: Float32Array = new Float32Array();
  /** Where the selected line is drawn instead, or null. */
  private moved: readonly number[] | null = null;
  private readonly handles: WebGLBuffer;
  private readonly handleLayout: WebGLVertexArrayObject;
  /** The lines as they were before the last step, where they are shown. */
  private readonly before: WebGLBuffer;
  private readonly beforeLayout: WebGLVertexArrayObject;
  private beforeCount = 0;
  private readonly arrowProgram: WebGLProgram;
  private readonly arrows: WebGLBuffer;
  private readonly arrowLayout: WebGLVertexArrayObject;
  private arrowCount = 0;
  private readonly cross: WebGLBuffer;
  private readonly crossLayout: WebGLVertexArrayObject;
  private crossShown = false;
  private readonly truth: WebGLBuffer;
  private readonly truthLayout: WebGLVertexArrayObject;
  private truthCount = 0;
  private readonly truthGroups: WebGLBuffer;
  private readonly lineGroups: WebGLBuffer;
  /** Whether the lines, and the truth lines, have a group each. */
  private grouped = false;
  private missed = false;
  /** The chosen truth line, and its partners among the lines. */
  private readonly halo: WebGLBuffer;
  private readonly haloLayout: WebGLVertexArrayObject;
  private haloCount = 0;
  private readonly partners: WebGLBuffer;
  private readonly partnerLayout: WebGLVertexArrayObject;
  private partnerCount = 0;
  private alone = false;
  /** What other parts of the view draw over the lines, by their names. */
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

  constructor(private readonly element: HTMLCanvasElement) {
    const gl = element.getContext("webgl2", { antialias: true });
    if (gl === null) {
      throw new Error("this browser offers no WebGL2");
    }
    this.gl = gl;
    this.imageProgram = this.program(IMAGE_VERTEX, IMAGE_FRAGMENT);
    this.lineProgram = this.program(LINE_VERTEX, LINE_FRAGMENT);
    this.markProgram = this.program(MARK_VERTEX, LINE_FRAGMENT);
    this.texture = gl.createTexture();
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
    new ResizeObserver(() => this.resize()).observe(element);
    this.listen();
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
    const gl = this.gl;
    let { pixels, width, height } = image;
    // a texture has a largest size, so a larger image is shown thinned out
    const limit = gl.getParameter(gl.MAX_TEXTURE_SIZE) as number;
    const step = Math.ceil(Math.max(width, height) / limit);
    if (step > 1) {
      const thinned = new Uint8Array(Math.ceil(width / step) * Math.ceil(height / step));
      let next = 0;
      for (let y = 0; y < height; y += step) {
        for (let x = 0; x < width; x += step) {
          thinned[next++] = pixels[y * width + x];
        }
      }
      pixels = thinned;
    }
    gl.bindTexture(gl.TEXTURE_2D, this.texture);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage2D(
      gl.TEXTURE_2D,
      0,
      gl.R8,
      Math.ceil(width / step),
      Math.ceil(height / step),
      0,
      gl.RED,
      gl.UNSIGNED_BYTE,
      pixels,
    );
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    this.colored = name !== "image";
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
    if (made.length === 0) {
      this.extras.delete(name);
      delete this.element.dataset[key];
    } else {
      this.extras.set(name, made);
      this.element.dataset[key] = String(made.reduce((sum, { count }) => sum + count, 0));
    }
    this.redraw();
  }

  /** Give the graphics context back, of which a browser has only so many. */
  dispose(): void {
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
   * Draw the grid at round image coordinates, over the image alone: lines 1, 2
   * or 5 times a power of ten pixels apart, those in view.
   */
  private drawGrid(scale: number, left: number, top: number, ratio: number): void {
    if (!this.display.grid) {
      delete this.element.dataset.grid;
      return;
    }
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
      const first = Math.max(0, Math.ceil((-start / scale - 0.5) / step));
      const last = Math.min(size - 1, (room - start) / scale - 0.5);
      for (let at = first * step; at <= last; at += step) {
        add(at);
      }
    };
    across(this.width, left, this.element.width, (x) =>
      ends.push(x, -0.5, x, this.height - 0.5),
    );
    across(this.height, top, this.element.height, (y) =>
      ends.push(-0.5, y, this.width - 0.5, y),
    );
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
    gl.clearColor(0.13, 0.13, 0.13, 1);
    gl.clear(gl.COLOR_BUFFER_BIT);
    if (this.width === 0) {
      return;
    }
    const uniform = (program: WebGLProgram, name: string) =>
      gl.getUniformLocation(program, name);

    gl.useProgram(this.imageProgram);
    gl.bindVertexArray(this.noLayout);
    gl.bindTexture(gl.TEXTURE_2D, this.texture);
    gl.uniform4f(
      uniform(this.imageProgram, "rect"),
      left,
      top,
      this.width * scale,
      this.height * scale,
    );
    gl.uniform2f(uniform(this.imageProgram, "canvas"), width, height);
    gl.uniform1i(uniform(this.imageProgram, "colored"), this.colored ? 1 : 0);
    gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    this.drawGrid(scale, left, top, ratio);

    if (this.arrowCount > 0) {
      gl.useProgram(this.arrowProgram);
      gl.bindVertexArray(this.arrowLayout);
      gl.uniform3f(uniform(this.arrowProgram, "view"), scale, left, top);
      gl.uniform2f(uniform(this.arrowProgram, "canvas"), width, height);
      gl.uniform4f(uniform(this.arrowProgram, "ink"), 0, 0.9, 0.35, 1);
      gl.drawArraysInstanced(gl.LINES, 0, 6, this.arrowCount);
    }

    const { lines, normals, marks, color, length } = this.display;
    const ink = [1, 3, 5].map((at) => parseInt(color.slice(at, at + 2), 16) / 255);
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

/** The line table, which has elements only for the rows in view. */
class Table {
  private lines: Float64Array = new Float64Array();
  private selected = -1;
  private readonly rows: HTMLElement[] = [];
  private readonly space: HTMLElement;
  /** Called with the line of a clicked row. */
  clicked: (line: number) => void = () => {};

  constructor(private readonly element: HTMLElement) {
    this.space = document.createElement("div");
    this.space.className = "space";
    element.append(this.space);
    element.addEventListener("scroll", () => this.render());
    element.addEventListener("click", (event) => {
      const row = (event.target as HTMLElement).closest<HTMLElement>("[data-line]");
      if (row !== null) {
        this.clicked(Number(row.dataset.line));
      }
    });
    new ResizeObserver(() => this.render()).observe(element);
  }

  /** Show other lines: rows of x1, y1, x2, y2 and a normal. */
  setLines(lines: Float64Array): void {
    this.lines = lines;
    this.selected = -1;
    this.space.style.height = `${(lines.length / 6) * ROW_HEIGHT}px`;
    this.render();
  }

  /** Mark a line's row, or none with -1. */
  select(line: number): void {
    this.selected = line;
    this.render();
  }

  /** Scroll so that a line's row is in view. */
  reveal(line: number): void {
    const top = line * ROW_HEIGHT;
    const { scrollTop, clientHeight } = this.element;
    if (top < scrollTop || top + ROW_HEIGHT > scrollTop + clientHeight) {
      this.element.scrollTop = top - (clientHeight - ROW_HEIGHT) / 2;
    }
    this.render();
  }

  private render(): void {
    const { scrollTop, clientHeight } = this.element;
    const count = this.lines.length / 6;
    const first = Math.max(0, Math.floor(scrollTop / ROW_HEIGHT) - 2);
    const end = Math.min(count, Math.ceil((scrollTop + clientHeight) / ROW_HEIGHT) + 2);
    const needed = Math.max(0, end - first);
    while (this.rows.length > needed) {
      this.rows.pop()!.remove();
    }
    while (this.rows.length < needed) {
      const row = document.createElement("div");
      row.className = "row";
      row.dataset.testid = "row";
      for (let cell = 0; cell < 7; cell++) {
        row.append(document.createElement("span"));
      }
      this.rows.push(row);
      this.space.append(row);
    }
    this.rows.forEach((row, place) => {
      const line = first + place;
      const [x1, y1, x2, y2] = this.lines.subarray(6 * line, 6 * line + 4);
      const values = [
        x1,
        y1,
        x2,
        y2,
        Math.hypot(x2 - x1, y2 - y1),
        (Math.atan2(y2 - y1, x2 - x1) * 180) / Math.PI,
      ];
      row.dataset.line = String(line);
      row.style.top = `${line * ROW_HEIGHT}px`;
      row.setAttribute("aria-selected", String(line === this.selected));
      row.children[0].textContent = String(line);
      values.forEach((value, index) => {
        row.children[index + 1].textContent = value.toFixed(1);
      });
    });
  }
}

/** The most positions the values along a line are asked for at. */
const MAX_ALONG = 10_000;

/**
 * A list of rows of numbers under a row of titles, which has elements only for
 * the rows in view.
 */
class Rows {
  private count = 0;
  private marked = -1;
  private readonly rows: HTMLElement[] = [];
  private readonly list = document.createElement("div");
  private readonly space = document.createElement("div");

  /**
   * @param box - Gets the titles and the list.
   * @param name - The rows' test id.
   * @param titles - One per cell.
   * @param cells - The texts of a row.
   * @param clicked - Called with the row that is clicked.
   */
  constructor(
    box: HTMLElement,
    private readonly name: string,
    private readonly titles: readonly string[],
    private readonly cells: (row: number) => string[],
    clicked: (row: number) => void = () => {},
  ) {
    const head = document.createElement("div");
    head.className = "list-head";
    for (const title of titles) {
      const cell = document.createElement("span");
      cell.textContent = title;
      head.append(cell);
    }
    this.list.className = "list";
    this.space.className = "space";
    this.list.append(this.space);
    box.style.setProperty("--columns", String(titles.length));
    box.append(head, this.list);
    this.list.addEventListener("scroll", () => this.render());
    this.list.addEventListener("click", (event) => {
      const row = (event.target as HTMLElement).closest<HTMLElement>("[data-row]");
      if (row !== null) {
        clicked(Number(row.dataset.row));
      }
    });
    new ResizeObserver(() => this.render()).observe(this.list);
  }

  /**
   * Show this many rows, one of them marked or none with -1. A marked row is
   * brought into view when it becomes the marked one.
   */
  show(count: number, marked = -1): void {
    this.count = count;
    this.space.style.height = `${count * ROW_HEIGHT}px`;
    if (marked !== this.marked && marked >= 0) {
      const top = marked * ROW_HEIGHT;
      const { scrollTop, clientHeight } = this.list;
      if (top < scrollTop || top + ROW_HEIGHT > scrollTop + clientHeight) {
        this.list.scrollTop = top - (clientHeight - ROW_HEIGHT) / 2;
      }
    }
    this.marked = marked;
    this.render();
  }

  private render(): void {
    const { scrollTop, clientHeight } = this.list;
    const first = Math.max(0, Math.floor(scrollTop / ROW_HEIGHT) - 2);
    const inView = Math.ceil((scrollTop + clientHeight) / ROW_HEIGHT) + 2;
    const needed = Math.max(0, Math.min(this.count, inView) - first);
    while (this.rows.length > needed) {
      this.rows.pop()!.remove();
    }
    while (this.rows.length < needed) {
      const row = document.createElement("div");
      row.className = "row";
      row.dataset.testid = this.name;
      row.append(...this.titles.map(() => document.createElement("span")));
      this.rows.push(row);
      this.space.append(row);
    }
    this.rows.forEach((row, place) => {
      const at = first + place;
      row.dataset.row = String(at);
      row.style.top = `${at * ROW_HEIGHT}px`;
      row.setAttribute("aria-selected", String(at === this.marked));
      this.cells(at).forEach((text, cell) => {
        row.children[cell].textContent = text;
      });
    });
  }
}

/** What the plots of a line's profile are drawn from. */
interface Plot {
  line: number;
  offsets: number[];
  mean: Float64Array;
  deviation: Float64Array;
  /** The values along the line, where the full profile is shown. */
  along: { values: Float64Array; step: number; length: number } | null;
}

/** The values across a line at one position. */
interface Cross {
  line: number;
  /** Pixels from the line's first end point. */
  position: number;
  /** One value per offset of the profile. */
  values: Float64Array;
}

/** A number of three digits, without an exponent where it is short. */
function short(value: number): string {
  return String(Number(value.toPrecision(3)));
}

/**
 * Clear a plot's canvas and draw its frame, with the least and largest value.
 *
 * @param element - The canvas; a hidden one is left alone.
 * @param values - What the plot has to hold; NaN does not count.
 * @returns What to draw with, or null where there is nothing to draw.
 */
function plotFrame(element: HTMLCanvasElement, values: Iterable<number>) {
  const ratio = window.devicePixelRatio;
  const width = element.clientWidth;
  const height = element.clientHeight;
  element.width = Math.round(width * ratio);
  element.height = Math.round(height * ratio);
  const context = element.getContext("2d")!;
  context.scale(ratio, ratio);
  let lowest = Infinity;
  let highest = -Infinity;
  for (const value of values) {
    if (Number.isFinite(value)) {
      lowest = Math.min(lowest, value);
      highest = Math.max(highest, value);
    }
  }
  if (lowest > highest || width === 0) {
    return null;
  }
  const range = highest - lowest || 1;
  const left = 48;
  const right = width - 8;
  const bottom = height - 18;
  const y = (value: number) => bottom - ((value - lowest) * (bottom - 8)) / range;
  context.strokeStyle = "#ccc";
  context.strokeRect(left, 8, right - left, bottom - 8);
  context.fillStyle = "#555";
  context.font = "11px system-ui, sans-serif";
  context.textAlign = "right";
  context.fillText(short(highest), left - 4, 16);
  context.fillText(short(lowest), left - 4, bottom);
  context.textAlign = "center";
  return { context, left, right, bottom, height, y };
}

/** Draw values as one curve; a value that is NaN leaves a gap. */
function curve(
  context: CanvasRenderingContext2D,
  values: Float64Array,
  x: (index: number) => number,
  y: (value: number) => number,
  color: string,
): void {
  context.strokeStyle = color;
  context.lineWidth = 2;
  context.beginPath();
  let drawing = false;
  values.forEach((value, index) => {
    if (Number.isFinite(value)) {
      context[drawing ? "lineTo" : "moveTo"](x(index), y(value));
    }
    drawing = Number.isFinite(value);
  });
  context.stroke();
}

/**
 * Draw the profile across a line: the mean over the offsets, around it the
 * deviation and, where given, the values at one position. An offset without a
 * value, which is NaN, leaves a gap.
 */
function drawProfile(
  element: HTMLCanvasElement,
  plot: Plot | null,
  cross: Float64Array | null,
): void {
  const { offsets, mean, deviation } = plot ?? {
    offsets: [],
    mean: new Float64Array(),
    deviation: new Float64Array(),
  };
  const around = [-1, 1].flatMap((side) =>
    Array.from(mean, (value, index) => value + side * deviation[index]),
  );
  const frame = plotFrame(element, [...around, ...(cross ?? [])]);
  if (frame === null) {
    return;
  }
  const { context, left, right, bottom, height, y } = frame;
  const x = (index: number) => left + (index * (right - left)) / (mean.length - 1);
  const middle = (mean.length - 1) / 2;
  context.strokeStyle = "#ccc";
  context.beginPath();
  context.moveTo(x(middle), 8);
  context.lineTo(x(middle), bottom);
  context.stroke();
  for (const index of [0, middle, mean.length - 1]) {
    context.fillText(String(offsets[index]), x(index), height - 4);
  }

  context.fillStyle = "rgba(0, 102, 204, 0.18)";
  for (let index = 0; index + 1 < mean.length; index++) {
    if (!Number.isFinite(mean[index]) || !Number.isFinite(mean[index + 1])) {
      continue;
    }
    context.beginPath();
    context.moveTo(x(index), y(mean[index] + deviation[index]));
    context.lineTo(x(index + 1), y(mean[index + 1] + deviation[index + 1]));
    context.lineTo(x(index + 1), y(mean[index + 1] - deviation[index + 1]));
    context.lineTo(x(index), y(mean[index] - deviation[index]));
    context.fill();
  }
  curve(context, mean, x, y, "#0066cc");
  if (cross !== null) {
    curve(context, cross, x, y, "#d01c1c");
  }
}

/** Draw the values along a line, with a share of its length marked. */
function drawAlong(
  element: HTMLCanvasElement,
  along: Plot["along"],
  share: number,
): void {
  const frame = plotFrame(element, along?.values ?? []);
  if (frame === null || along === null) {
    return;
  }
  const { context, left, right, bottom, height, y } = frame;
  const { values, step, length } = along;
  const at = (position: number) => left + (position / length) * (right - left);
  context.fillText("0", left, height - 4);
  context.textAlign = "right";
  context.fillText(`${short(length)} px`, right, height - 4);
  curve(context, values, (index) => at(index * step), y, "#0066cc");
  context.strokeStyle = "#d01c1c";
  context.lineWidth = 1;
  context.beginPath();
  context.moveTo(at(share * length), 8);
  context.lineTo(at(share * length), bottom);
  context.stroke();
}

/** The quality of a line over shifts and rotations, as the session states it. */
interface Surface {
  line: number;
  /** Shifts and rotations run from minus to plus these. */
  shift: number;
  rotation: number;
  /** How many shifts, and as many rotations. */
  samples: number;
  /** Rows of rotations, columns of shifts. */
  values: Float64Array;
  /** At the line as it is. */
  value: number;
  bestShift: number;
  bestRotation: number;
  bestValue: number;
}

/** The colors of the layers, from blue for 0 to red for 1. */
function colorOf(share: number): string {
  const [red, green, blue] = [3, 2, 1].map((at) =>
    Math.round(255 * Math.min(1, Math.max(0, 1.5 - Math.abs(4 * share - at)))),
  );
  return `rgb(${red}, ${green}, ${blue})`;
}

/** A place of the drawn surface: on the canvas, and how near to the viewer. */
type Place = [x: number, y: number, near: number];

/**
 * Draw a quality surface as a mesh of filled cells, the far ones first, with
 * its axes and the marks of the line's and of the best position.
 *
 * @param element - The canvas; a hidden one is left alone.
 * @param surface - What to draw, or null to clear.
 * @param azimuth - Degrees about the upright axis.
 * @param elevation - Degrees from the side, 0, to the top, 90.
 */
function drawSurface(
  element: HTMLCanvasElement,
  surface: Surface | null,
  azimuth: number,
  elevation: number,
): void {
  const ratio = window.devicePixelRatio;
  const width = element.clientWidth;
  const height = element.clientHeight;
  element.width = Math.round(width * ratio);
  element.height = Math.round(height * ratio);
  const context = element.getContext("2d")!;
  context.scale(ratio, ratio);
  if (surface === null || width === 0 || height === 0) {
    return;
  }
  const { samples, values, shift, rotation } = surface;
  let least = Infinity;
  let largest = -Infinity;
  for (const value of values) {
    least = Math.min(least, value);
    largest = Math.max(largest, value);
  }
  // the best position need not be a sample, and can lie above them all
  const top = Math.max(largest, surface.bestValue);
  const range = top - least || 1;
  const upright = (value: number) => ((value - least) / range - 0.5) * SURFACE_HEIGHT;

  // x runs over the shifts and y over the rotations, both from -1 to 1
  const turn = (azimuth * Math.PI) / 180;
  const tilt = (elevation * Math.PI) / 180;
  const [cos, sin] = [Math.cos(turn), Math.sin(turn)];
  const [flat, steep] = [Math.cos(tilt), Math.sin(tilt)];
  // the scale depends on the tilt alone, so that a turn does not zoom
  const reach = (SURFACE_HEIGHT / 2) * flat + Math.SQRT2 * steep;
  const scale = Math.max(
    0,
    Math.min((width - 90) / (2 * Math.SQRT2), (height - 36) / (2 * reach)),
  );
  const project = (x: number, y: number, z: number): Place => {
    const across = x * cos - y * sin;
    const away = x * sin + y * cos;
    return [
      width / 2 + scale * across,
      height / 2 - scale * (z * flat + away * steep),
      z * steep - away * flat,
    ];
  };
  const floor = -SURFACE_HEIGHT / 2;
  const path = (places: Place[], closed: boolean) => {
    context.beginPath();
    places.forEach(([x, y], at) => context[at === 0 ? "moveTo" : "lineTo"](x, y));
    if (closed) {
      context.closePath();
    }
  };

  context.lineWidth = 1;
  context.strokeStyle = "#bbb";
  const corners: [number, number][] = [
    [-1, -1],
    [1, -1],
    [1, 1],
    [-1, 1],
  ];
  path(
    corners.map(([x, y]) => project(x, y, floor)),
    true,
  );
  context.stroke();

  const places: Place[] = [];
  const along = (index: number) => (2 * index) / (samples - 1) - 1;
  values.forEach((value, index) => {
    const column = index % samples;
    const row = (index - column) / samples;
    places.push(project(along(column), along(row), upright(value)));
  });
  const cells: { first: number; near: number; share: number }[] = [];
  for (let row = 0; row + 1 < samples; row++) {
    for (let column = 0; column + 1 < samples; column++) {
      const first = row * samples + column;
      const around = [first, first + 1, first + samples + 1, first + samples];
      let near = 0;
      let height = 0;
      for (const at of around) {
        near += places[at][2] / 4;
        height += values[at] / 4;
      }
      cells.push({ first, near, share: (height - least) / range });
    }
  }
  cells.sort((one, other) => one.near - other.near);
  context.lineJoin = "round";
  context.lineWidth = samples > 61 ? 0.25 : 0.6;
  context.strokeStyle = "rgba(0, 0, 0, 0.45)";
  for (const { first, share } of cells) {
    path(
      [
        places[first],
        places[first + 1],
        places[first + samples + 1],
        places[first + samples],
      ],
      true,
    );
    context.fillStyle = colorOf(share);
    context.fill();
    context.stroke();
  }

  // the axes are the edges of the floor that are nearest, and the upright one
  // at the corner furthest to the left
  const front = cos >= 0 ? -1 : 1;
  const side = sin >= 0 ? -1 : 1;
  const [leftX, leftY] = corners.reduce((one, other) =>
    project(...other, floor)[0] < project(...one, floor)[0] ? other : one,
  );
  context.lineWidth = 1;
  context.strokeStyle = "#555";
  context.fillStyle = "#333";
  context.font = "11px system-ui, sans-serif";
  context.textAlign = "center";
  context.textBaseline = "middle";
  const [centerX, centerY] = project(0, 0, floor);
  // the texts of an axis stand off its own edge, so that those of the two axes
  // part at the corner they share
  const axis = (
    place: (along: number) => Place,
    most: number,
    name: string,
    room: number,
  ) => {
    const [x, y] = place(0);
    const length = Math.hypot(x - centerX, y - centerY) || 1;
    const out = [(x - centerX) / length, (y - centerY) / length];
    path([place(-1), place(1)], false);
    context.stroke();
    const label = (text: string, [atX, atY]: Place, away: number) =>
      context.fillText(text, atX + out[0] * away, atY + out[1] * away);
    label(short(-most), place(-1), 12);
    label(short(most), place(1), 12);
    label(name, place(0), room);
  };
  axis((along) => project(along, front, floor), shift, "shift (px)", 24);
  axis((along) => project(side, along, floor), rotation, "rotation (\u00b0)", 36);
  const foot = project(leftX, leftY, floor);
  const head = project(leftX, leftY, upright(top));
  path([foot, head], false);
  context.stroke();
  context.textAlign = "right";
  context.textBaseline = "bottom";
  context.fillText(short(least), foot[0] - 4, foot[1] - 1);
  context.textBaseline = "middle";
  context.fillText(short(top), head[0] - 4, head[1]);

  const mark = (x: number, y: number, value: number, color: string) => {
    if (![x, y, value].every(Number.isFinite)) {
      return;
    }
    const at = project(x, y, upright(value));
    context.setLineDash([3, 3]);
    context.strokeStyle = "#222";
    path([project(x, y, floor), at], false);
    context.stroke();
    context.setLineDash([]);
    context.beginPath();
    context.arc(at[0], at[1], 5, 0, 2 * Math.PI);
    context.fillStyle = color;
    context.fill();
    context.lineWidth = 1.5;
    context.stroke();
    context.lineWidth = 1;
  };
  mark(0, 0, surface.value, "#fff");
  mark(
    surface.bestShift / shift,
    surface.bestRotation / rotation,
    surface.bestValue,
    "#ff00ff",
  );
}

/** The squared distance of a point to the line that begins at `from`. */
function distanceSquared(
  lines: ArrayLike<number>,
  from: number,
  x: number,
  y: number,
): number {
  const startX = lines[from];
  const startY = lines[from + 1];
  const alongX = lines[from + 2] - startX;
  const alongY = lines[from + 3] - startY;
  const size = alongX * alongX + alongY * alongY;
  const share =
    size > 0
      ? Math.min(1, Math.max(0, ((x - startX) * alongX + (y - startY) * alongY) / size))
      : 0;
  const awayX = startX + share * alongX - x;
  const awayY = startY + share * alongY - y;
  return awayX * awayX + awayY * awayY;
}

/** Whether two results hold the same numbers for a line. */
function sameRow(first: Float64Array, second: Float64Array, line: number): boolean {
  const row = first.subarray(6 * line, 6 * line + 6);
  return row.every((value, index) => Object.is(value, second[6 * line + index]));
}

/** Whether two lists hold the same numbers. */
function sameNumbers(first: ArrayLike<number>, second: ArrayLike<number>): boolean {
  if (first.length !== second.length) {
    return false;
  }
  for (let at = 0; at < first.length; at++) {
    if (!Object.is(first[at], second[at])) {
      return false;
    }
  }
  return true;
}

/** The line nearest to an image position, or -1 if none is within reach. */
function nearestLine(lines: Float64Array, x: number, y: number, reach: number): number {
  let best = -1;
  let squared = reach * reach;
  for (let from = 0; from < lines.length; from += 6) {
    const away = distanceSquared(lines, from, x, y);
    if (away <= squared) {
      best = from / 6;
      squared = away;
    }
  }
  return best;
}

/** A request whose answer is shown, and what tells it apart from others. */
interface Wanted {
  key: string;
  header: Header;
  /**
   * What an answer may lag behind in: one to a request with the same `near` as
   * what is wanted by then is shown, though the wanted one is asked for next.
   */
  near?: string;
}

/** What a `Latest` asks, and what it does with the answers. */
interface Follows<T extends Wanted> {
  /** What is to be shown now, or null where nothing is. */
  want(): T | null;
  ask(header: Header): Promise<Reply>;
  show(reply: Reply, wanted: T): void;
  /** Take away what is shown, as nothing is wanted. */
  clear(): void;
  /**
   * A request that is still wanted has failed. It is not sent again.
   *
   * @returns The key of what stays shown, or nothing where nothing does.
   */
  fail(error: unknown, wanted: T): string | void;
  /** A run of requests begins with 1 and ends with -1. */
  busy(change: number): void;
}

/**
 * Keeps one thing that is asked for up to date, with one request at a time:
 * what has become wanted meanwhile is asked for next, and the answer to what
 * is not wanted any more is dropped.
 */
class Latest<T extends Wanted> {
  private asking = false;
  /** The key of what is shown. */
  private done = "";
  /** The key of the request that has just failed. */
  private refused = "";

  constructor(private readonly follows: Follows<T>) {}

  /** Ask for what is wanted, unless it is shown or a request is unanswered. */
  async update(): Promise<void> {
    const follows = this.follows;
    let wanted = follows.want();
    if (wanted === null) {
      this.forget();
      follows.clear();
      return;
    }
    if (this.asking || this.settled(wanted.key)) {
      return;
    }
    this.asking = true;
    follows.busy(1);
    while (wanted !== null && !this.settled(wanted.key)) {
      this.refused = "";
      try {
        const reply = await follows.ask(wanted.header);
        const now = follows.want();
        const near = wanted.near !== undefined && now?.near === wanted.near;
        if (now?.key === wanted.key || near) {
          follows.show(reply, wanted);
          this.done = wanted.key;
        }
      } catch (error) {
        if (follows.want()?.key === wanted.key) {
          this.refused = wanted.key;
          this.done = follows.fail(error, wanted) ?? "";
        }
      }
      wanted = follows.want();
    }
    this.asking = false;
    follows.busy(-1);
  }

  /** What was shown is not any more, so it is asked for again. */
  forget(): void {
    this.done = "";
    this.refused = "";
  }

  private settled(key: string): boolean {
    return key === this.done || key === this.refused;
  }
}

/**
 * The values of the gradient arrows, as the page starts with them. A session's
 * block is 1 pixel; the page's is wide enough to read the arrows with the image
 * fitted.
 */
const ARROWS = { cell: 8, threshold: 10, scaled: true };

type ArrowValues = typeof ARROWS;

/** A request of a quality surface. */
interface SurfaceWanted extends Wanted {
  line: number;
  values: SurfaceValues;
  /** The image, the line and its move: everything but the surface's values. */
  basis: string;
}

const PAGE = `
<style>
  :host { display: block; height: 100%; }
  .app {
    display: grid;
    grid-template-columns: minmax(0, 1fr) 280px;
    grid-template-rows: minmax(0, 1fr) 232px;
    height: 100%;
    min-height: 480px;
    font: 13px system-ui, sans-serif;
    color: #1d1d1f;
    background: #fff;
  }
  .stage { position: relative; min-height: 240px; }
  canvas {
    position: absolute;
    inset: 0;
    width: 100%;
    height: 100%;
    touch-action: none;
    cursor: crosshair;
  }
  .controls {
    grid-area: 1 / 2 / span 2;
    overflow: auto;
    padding: 8px 12px;
    border-left: 1px solid #ddd;
  }
  .results {
    display: grid;
    grid-template-columns: minmax(380px, 1fr) minmax(0, 340px);
    grid-template-rows: minmax(0, 1fr);
    border-top: 1px solid #ddd;
  }
  .lines { display: flex; flex-direction: column; min-height: 0; }
  .table { flex: 1; overflow: auto; min-height: 0; }
  .space { position: relative; }
  .head, .row {
    display: grid;
    grid-template-columns: 6ch repeat(6, minmax(0, 1fr));
    column-gap: 6px;
    height: 20px;
    line-height: 20px;
    padding: 0 8px;
    text-align: right;
    white-space: nowrap;
    font-variant-numeric: tabular-nums;
  }
  .head { font-weight: 600; border-bottom: 1px solid #ddd; overflow: hidden; }
  .head, .table { scrollbar-gutter: stable; }
  .row { position: absolute; left: 0; right: 0; cursor: pointer; }
  .row[aria-selected="true"] { background: #ffd6ff; }
  figure { display: flex; flex-direction: column; margin: 0; min-height: 0; }
  figcaption {
    padding: 0 8px;
    line-height: 20px;
    border-bottom: 1px solid #ddd;
  }
  .values label, .position { display: flex; gap: 4px; align-items: center; }
  .values input, .values select { margin: 0; font: inherit; }
  .values { display: flex; flex-wrap: wrap; gap: 4px 12px; padding: 4px 8px; }
  .values input { width: 52px; }
  .position { padding: 2px 8px 4px; }
  .position input { flex: 1; min-width: 0; margin: 0; }
  .position output { min-width: 17ch; font-variant-numeric: tabular-nums; }
  .figure-head { display: flex; justify-content: space-between; align-items: end; }
  .figure-head { padding: 0 8px; }
  .figure-head .tabs { border: 0; }
  .figure-head .tabs button { flex: none; padding: 1px 10px; }
  .figure-head label { display: flex; align-items: center; gap: 4px; }
  .figure-head input { margin: 0; }
  .shown-view { display: flex; flex: 1; flex-direction: column; min-height: 0; }
  figure canvas.surface { cursor: grab; }
  .marks { display: flex; flex-wrap: wrap; align-items: center; gap: 2px 12px; }
  .marks { padding: 2px 8px 4px; font-variant-numeric: tabular-nums; }
  .dot { display: inline-block; width: 7px; height: 7px; margin-right: 4px; }
  .dot { border: 1.5px solid #222; border-radius: 50%; background: #fff; }
  .dot.best { background: #ff00ff; }
  .app.evaluating { grid-template-columns: minmax(0, 1fr) 420px; }
  .legend { display: flex; flex-wrap: wrap; gap: 2px 12px; margin: 4px 0; }
  .legend i { display: inline-block; width: 14px; height: 3px; margin-right: 4px; }
  .legend i { vertical-align: middle; }
  .list { max-height: 100px; overflow: auto; scrollbar-gutter: stable; }
  .list .row, .list-head {
    grid-template-columns: repeat(var(--columns), minmax(0, 1fr));
    column-gap: 4px;
    padding: 0 2px;
    font-size: 11px;
  }
  .list-head { display: grid; height: 18px; text-align: right; font-weight: 600; }
  .list-head { overflow: hidden; scrollbar-gutter: stable; }
  .list-head { border-bottom: 1px solid #ddd; }
  .check-value { display: flex; align-items: center; gap: 6px; }
  .check-value label { flex: 1; }
  .check-value > input { margin: 0; }
  .app.tall { grid-template-rows: minmax(240px, 1fr) minmax(0, 420px); }
  .app.tall .results { grid-template-columns: minmax(380px, 1fr) minmax(0, 560px); }
  figure canvas { position: static; flex: 1; min-height: 0; cursor: default; }
  .pointer { min-height: 1.4em; font-variant-numeric: tabular-nums; }
  .controls > * { margin: 0 0 8px; }
  fieldset { border: 1px solid #ddd; border-radius: 4px; padding: 4px 8px; }
  fieldset.plain { border: 0; padding: 0; margin: 0; min-width: 0; }
  .controls label {
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    margin: 3px 0;
    overflow-wrap: anywhere;
  }
  .controls input[type="number"], .controls input[type="text"] { width: 90px; }
  .controls select { width: 160px; }
  input[type="file"] { display: block; max-width: 100%; }
  .error { color: #b00020; overflow-wrap: anywhere; }
  [hidden] { display: none !important; }
  .tabs { display: flex; gap: 2px; border-bottom: 1px solid #ddd; }
  .tabs button {
    flex: 1;
    padding: 4px 0;
    font: inherit;
    color: inherit;
    background: #f5f5f7;
    border: 1px solid #ddd;
    border-bottom: 0;
    border-radius: 4px 4px 0 0;
    cursor: pointer;
  }
  .tabs button[aria-selected="true"] { background: #fff; font-weight: 600; }
  .tabs button:focus-visible { outline: 2px solid #0066cc; outline-offset: -2px; }
  .panel > * { margin: 0 0 8px; }
  .hint { color: #555; }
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
  .properties { display: grid; grid-template-columns: auto 1fr; }
  .properties { gap: 0 8px; margin: 4px 0; font-variant-numeric: tabular-nums; }
  .properties dt { color: #555; }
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
  .description { margin: 2px 0 6px; white-space: pre-line; color: #555; }
  .tools fieldset { margin: 0 0 8px; min-width: 0; }
  details { border: 1px solid #ddd; border-radius: 4px; padding: 4px 8px; margin: 0 0 4px; }
  summary { cursor: pointer; }
  .controls .tools input[type="checkbox"],
  .controls .line-tools input[type="checkbox"] { margin: 0; }
  .controls label.check { justify-content: flex-start; gap: 6px; }
  .controls label.check input { margin: 0; }
  .swatch { width: 14px; height: 3px; background: #00ccff; }
  .switches { display: flex; flex-wrap: wrap; gap: 0 12px; }
  .view { display: flex; align-items: center; gap: 12px; }
  .view > label:first-child { flex: 1; min-width: 0; }
  .controls .view select { flex: 1; min-width: 0; }
</style>
<div class="app">
  <div class="stage"><canvas data-testid="canvas"></canvas></div>
  <div class="results">
    <div class="lines">
      <div class="head">
        <span>#</span><span>x1</span><span>y1</span><span>x2</span><span>y2</span>
        <span>length</span><span>angle</span>
      </div>
      <div class="table" data-testid="table"></div>
    </div>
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
      <div class="shown-view" role="tabpanel" id="view-profile"
        aria-labelledby="show-profile">
        <figcaption data-testid="caption">Select a line to see its profile.</figcaption>
        <div class="values" data-testid="profile-values" hidden></div>
        <canvas data-testid="profile"></canvas>
        <canvas data-testid="along" hidden></canvas>
        <div class="position" data-testid="position-row" hidden>
          <input type="range" min="0" max="1000" value="500" data-testid="position"
            aria-label="Position along the line">
          <output data-testid="value-at"></output>
        </div>
      </div>
      <div class="shown-view" role="tabpanel" id="view-surface"
        aria-labelledby="show-surface" hidden>
        <figcaption data-testid="surface-caption"></figcaption>
        <div class="values" data-testid="surface-values"></div>
        <canvas class="surface" data-testid="surface"></canvas>
        <div class="marks">
          <span><span class="dot"></span><span data-testid="surface-current"></span></span>
          <span><span class="dot best"></span><span data-testid="surface-best"></span></span>
          <span data-testid="surface-range"></span>
          <button type="button" data-testid="surface-reset">Reset view</button>
        </div>
      </div>
    </figure>
  </div>
  <div class="controls">
    <input type="file" accept="image/*" aria-label="Image" data-testid="file">
    <div data-testid="status" data-busy="false" data-generation="0">
      Choose an image or drop one here.
    </div>
    <div class="error" role="alert" data-testid="error"></div>
    <div class="view">
      <label>shown <select data-testid="layer"></select></label>
      <label class="check"><input type="checkbox" data-testid="arrows"> arrows</label>
    </div>
    <fieldset data-testid="arrow-values" hidden><legend>Arrows</legend></fieldset>
    <details data-testid="display">
      <summary data-testid="display-summary">Display</summary>
      <div class="switches">
        <label class="check"><input type="checkbox" data-testid="show-lines"> lines</label>
        <label class="check">
          <input type="checkbox" data-testid="show-normals"> normals
        </label>
        <label class="check"><input type="checkbox" data-testid="show-marks"> marks</label>
        <label class="check"><input type="checkbox" data-testid="show-grid"> grid</label>
      </div>
      <label>line color <input type="color" data-testid="line-color"></label>
      <div data-testid="display-values"></div>
    </details>
    <div class="pointer" data-testid="pointer"></div>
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
    <div class="panel" role="tabpanel" id="panel-detect" aria-labelledby="tab-detect"
      data-testid="panel-detect">
      <button type="button" data-testid="detect">Detect</button>
      <fieldset data-testid="preprocessing"><legend>Preprocessing</legend></fieldset>
      <fieldset>
        <legend>Detector</legend>
        <label>detector <select data-testid="detector"></select></label>
        <label>preset <select data-testid="preset"></select></label>
        <details data-testid="tune">
          <summary data-testid="tune-summary">Profile</summary>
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
    <div class="panel" role="tabpanel" id="panel-lines" aria-labelledby="tab-lines"
      data-testid="panel-lines" hidden>
      <p class="hint" data-testid="lines-hint">
        Select a line in the image or the table to change it.
      </p>
      <fieldset data-testid="move">
        <legend data-testid="move-legend">Selected line</legend>
        <div class="buttons">
          <button type="button" data-testid="keep">Keep</button>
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
    <div class="panel" role="tabpanel" id="panel-tools" aria-labelledby="tab-tools"
      data-testid="panel-tools" hidden>
      <p class="hint" data-testid="no-tools">
        No tool is added. In a notebook, <code>widget.session.add_tool(...)</code>
        adds one; the web server offers the tools of each installed package that
        declares some.
      </p>
      <div class="tools" data-testid="tools"></div>
    </div>
    <div class="panel" role="tabpanel" id="panel-evaluate"
      aria-labelledby="tab-evaluate" data-testid="panel-evaluate" hidden>
      <fieldset>
        <legend>Ground truth</legend>
        <input type="file" accept=".csv,.txt,text/csv,text/plain"
          aria-label="Ground truth file" data-testid="truth-file">
        <label class="check">
          <input type="checkbox" data-testid="truth-normalized"> normalized coordinates
        </label>
        <div data-testid="truth-normalized-values" hidden></div>
        <label data-testid="truth-image-row" hidden>
          image <select data-testid="truth-image"></select>
        </label>
        <div class="buttons">
          <span data-testid="truth-count"></span>
          <button type="button" data-testid="truth-clear">Clear</button>
        </div>
      </fieldset>
      <div data-testid="legend" hidden>
        <div data-testid="legend-text"></div>
        <div class="legend">
          <span><i style="background: #2fdc5a"></i>line with a partner</span>
          <span><i style="background: #ff5252"></i>line without a partner</span>
          <span><i style="background: #4da3ff"></i>truth line with a partner</span>
          <span><i style="background: #fff03c"></i>truth line missed</span>
        </div>
      </div>
      <fieldset>
        <legend>Scores</legend>
        <div data-testid="threshold-value"></div>
        <button type="button" data-testid="evaluate">Evaluate</button>
        <dl class="properties" data-testid="scores" hidden></dl>
      </fieldset>
      <fieldset>
        <legend>Ground Truth Inspector</legend>
        <div data-testid="checks"></div>
        <div class="buttons">
          <button type="button" data-testid="match">Match</button>
          <span data-testid="match-count"></span>
        </div>
        <div data-testid="truth-list"></div>
        <div data-testid="matched-caption"></div>
        <div data-testid="match-list"></div>
        <label class="check">
          <input type="checkbox" data-testid="alone"> highlighted only
        </label>
      </fieldset>
      <fieldset>
        <legend>Truth line and line</legend>
        <div data-testid="pair-caption"></div>
        <dl class="properties" data-testid="pair" hidden></dl>
      </fieldset>
      <fieldset>
        <legend>Comparison</legend>
        <label class="check">
          <input type="checkbox" data-testid="compare"> compare with before a change
        </label>
        <div data-testid="comparison" hidden>
          <div>Before the change</div>
          <div data-testid="old-list"></div>
          <div>After it</div>
          <div data-testid="new-list"></div>
          <div data-testid="comparison-note"></div>
          <button type="button" data-testid="save-latex">Save LaTeX</button>
        </div>
      </fieldset>
    </div>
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
  private preprocessing: Preprocessing = { scale: 1, noise: 0, blur: 0 };
  /** The names the parameter controls were built for. */
  private built = "";
  private readonly detector: HTMLSelectElement;
  private readonly preset: HTMLSelectElement;
  private readonly layer: HTMLSelectElement;
  private readonly table: Table;
  private readonly pointer: HTMLElement;
  private readonly profile: HTMLCanvasElement;
  private readonly along: HTMLCanvasElement;
  private readonly full: HTMLInputElement;
  private profileValues: ProfileValues = { ...PROFILE };
  /** The position of the cross-section, as a share of the line's length. */
  private share = 0.5;
  private plot: Plot | null = null;
  private cross: Cross | null = null;
  private readonly crossSection: Latest<Wanted & Omit<Cross, "values">>;
  private surfaceValues: SurfaceValues = { ...SURFACE };
  /** The surface that is drawn, and what it was asked with. */
  private surface: (SurfaceWanted & { data: Surface }) | null = null;
  private readonly surfaces: Latest<SurfaceWanted>;
  private sight = { ...FIRST_SIGHT };
  private readonly surfaceCanvas: HTMLCanvasElement;
  /** Whether the surface is to be drawn before the next frame. */
  private turning = false;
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
  private hover: { x: number; y: number } | null = null;
  private reading = false;
  /** Counts the profiles asked for, so that a late answer is dropped. */
  private profiles = 0;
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
  private arrowValues: ArrowValues = { ...ARROWS };
  /** Whether a change told of is being read. */
  private syncing = false;
  /** Whether such a read is due, and if so whether it keeps the selection. */
  private syncDue: boolean | null = null;
  /** The arrows that are drawn: their key and their values. */
  private arrowsShown: { key: string; values: ArrowValues } | null = null;
  private readonly arrows: Latest<Wanted & { values: ArrowValues }>;
  private readonly evaluation: Evaluation;
  private readonly comparing: Compare;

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
    this.profile = this.find("profile");
    this.along = this.find("along");
    this.full = this.find("full");
    this.surfaceCanvas = this.find("surface");
    this.table = new Table(this.find("table"));
    const style = document.createElement("style");
    style.textContent = RESULTS_STYLE;
    root.append(style);
    this.results = new ToolResults(
      {
        ask: (header) => this.ask(header),
        busy: (change) => this.countFetching(change),
        settled: () => this.changeable(),
        selected: () => this.selected,
      },
      root.querySelector<HTMLElement>(".stage")!,
    );
    this.canvas.drawn = (...view) => this.results.place(...view);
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
    this.crossSection = this.followCross();
    this.surfaces = this.followSurface();
    this.analysis = this.followAnalysis();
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
    this.buildProfile();
    this.buildSurface();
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

    const file = this.find<HTMLInputElement>("file");
    file.addEventListener("change", () => {
      const chosen = file.files?.[0];
      if (chosen !== undefined) {
        void this.load(chosen);
      }
      file.value = ""; // the same file can be chosen again
    });
    const app = root.querySelector<HTMLElement>(".app")!;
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
      const [detector, preprocessing, parameters, layers, tools, picture, found, kept] =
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
        ]);
      if (picture.header.status === "ok") {
        this.hasImage = true;
        const prepared = grayOf(picture, 0);
        // where the image is not shown, the one held can be older than what the
        // arrows were computed from
        if (this.imageStale || !sameGray(this.prepared, prepared)) {
          this.imageChanged();
        }
        this.prepared = prepared;
        this.imageStale = false;
        this.drawn = "";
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
    this.find<HTMLFieldSetElement>("tune-controls").disabled =
      held || !this.profileOffered;
  }

  /** Add the sliders of the detector's profile and wire its buttons. */
  private buildSliders(): void {
    const list = this.find("tune-sliders");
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
        this.sliders[name] = Math.round(Number(slider.value) * fine) / fine;
        this.showSliders();
      });
      row.append(text, slider, stated);
      list.append(row);
    }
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
    for (const name of SLIDER_NAMES) {
      const value = this.sliders[name];
      this.find<HTMLInputElement>(`tune-${name}`).value = String(value);
      this.find(`tune-${name}-value`).textContent = String(Number(value.toFixed(2)));
    }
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
    this.suggested =
      found &&
      (Object.fromEntries(SLIDER_NAMES.map((name) => [name, found[name]])) as Sliders);
    this.find<HTMLButtonElement>("tune-auto").disabled = found === null;
    this.find("tune-properties").replaceChildren(
      ...Object.entries(PROPERTIES).flatMap(([name, label]) => {
        const term = document.createElement("dt");
        term.textContent = label;
        const value = document.createElement("dd");
        value.dataset.testid = `property-${name}`;
        value.textContent = found === null ? "\u2013" : Number(found[name]).toFixed(3);
        return [term, value];
      }),
    );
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
    const names = JSON.stringify(
      this.parameters.map((p) => [p.name, p.type, p.description]),
    );
    const list = this.find("parameters");
    if (names !== this.built) {
      this.built = names;
      list.replaceChildren();
      for (const { name, type, description } of this.parameters) {
        const kind = type === "bool" ? "checkbox" : type === "str" ? "text" : "number";
        const input = control(list, `param-${name}`, name, kind, (value) => {
          void this.setParameter(name, value);
        });
        input.step = type === "int" ? "1" : "any";
        input.title = description;
        input.parentElement!.title = description;
      }
    }
    for (const { name, value } of this.parameters) {
      show(this.find(`param-${name}`), value);
    }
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
      this.hasImage = true;
      this.canvas.loaded();
      this.imageStale = true;
      this.drawn = "";
      this.imageChanged();
    });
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
    for (const name of ["lines", "normals", "marks", "grid"] as const) {
      const input = this.find<HTMLInputElement>(`show-${name}`);
      input.checked = this.display[name];
      input.addEventListener("change", () => choose({ [name]: input.checked }));
    }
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
    this.showMark();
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
          this.evaluation.open(chosen.id === "tab-evaluate");
          this.comparing.open(chosen.id === "tab-compare");
        }
        if (chosen.id.startsWith("show-")) {
          this.find("full-switch").hidden = this.surfaceOpen();
          this.makeRoom();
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
      this.showMark();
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
    const title = document.createElement(folded ? "summary" : "legend");
    title.textContent = tool.name;
    const description = document.createElement("p");
    description.className = "description";
    description.textContent = tool.description;
    box.append(title, description);
    const inputs = tool.parameters.map((value) => {
      const input = valueControl(value);
      const label = document.createElement("label");
      label.title = value.description;
      label.append(value.name, input);
      box.append(label);
      return [value, input] as const;
    });
    const run = document.createElement("button");
    run.type = "button";
    run.textContent = "Run";
    run.dataset.testid = "run";
    run.addEventListener("click", () => {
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
      this.keep();
      if (tool.follows) {
        // it changes no lines, so nothing waits for it
        this.results.follow(tool.name, values);
        return;
      }
      const request = { op: "run_tool", name: tool.name, values };
      void this.edit({ ...request, selected: this.selected });
    });
    box.append(run, this.results.area(tool.name));
    return box;
  }

  /** Drop what was computed from the prepared image before this one. */
  private imageChanged(): void {
    this.version += 1;
    this.arrowsShown = null;
    this.arrows.forget();
    this.canvas.setArrows(null);
    this.analysis.forget();
    this.showAnalysis(null);
    this.clearSurface();
    this.results.dropLines(false);
    this.comparing.imageChanged();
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
    for (const name of ["cell", "threshold"] as const) {
      control(box, `arrow-${name}`, name, "number", entered(name));
    }
    control(box, "arrow-scaled", "scaled", "checkbox", entered("scaled"));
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
        return { header, values, key: JSON.stringify([this.version, header]) };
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
        if (shown === null) {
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
      this.prepared = grayOf(await this.ask({ op: "prepared_image" }), 0);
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
    this.showSurface();
    return this.showProfile();
  }

  private surfaceOpen(): boolean {
    return !this.root.getElementById("view-surface")!.hidden;
  }

  /** Draw the profile of the selected line across what the canvas shows. */
  private async showProfile(): Promise<void> {
    const asked = ++this.profiles;
    const line = this.selected;
    const layer = this.drawn;
    this.showMark();
    if (this.surfaceOpen()) {
      // nothing is asked for; another line's profile is not kept for later
      if (this.plot !== null && this.plot.line !== line) {
        this.clearProfile();
      } else {
        void this.crossSection.update();
      }
      return;
    }
    if (line < 0 || layer === "") {
      this.clearProfile();
      return;
    }
    const sampled = this.sampled();
    const offsets = this.offsets();
    const { step } = this.profileValues;
    const full = this.full.checked;
    const length = this.selectedLength();
    // a request names each position, so a very long line gets fewer of them
    const count = Math.floor(length / step + 1e-9) + 1;
    const spaced = count > MAX_ALONG ? length / (MAX_ALONG - 1) : step;
    this.countFetching(1);
    try {
      const [across, along] = await Promise.all([
        this.ask({ op: "profile", ...sampled, offsets, step }),
        full
          ? this.ask({
              op: "line_samples",
              ...sampled,
              positions: Array.from(
                { length: Math.min(count, MAX_ALONG) },
                (_, at) => at * spaced,
              ),
              offsets: [0],
            })
          : null,
      ]);
      if (asked !== this.profiles) {
        return;
      }
      const mean = new Float64Array(across.buffers[0]);
      const deviation = new Float64Array(across.buffers[1]);
      const values = along && new Float64Array(along.buffers[0]);
      this.plot = {
        line,
        offsets,
        mean,
        deviation,
        along: values && { values, step: spaced, length },
      };
      this.find("caption").textContent = `Line ${line} across ${layer}: mean and deviation`;
      Object.assign(this.profile.dataset, {
        line,
        layer,
        offsets: offsets.join(),
        mean: mean.join(),
      });
      if (values) {
        Object.assign(this.along.dataset, { line, layer, values: values.join() });
      } else {
        for (const name of ["line", "layer", "values"]) {
          delete this.along.dataset[name];
        }
      }
      this.drawPlots();
    } catch (error) {
      if (asked !== this.profiles) {
        return;
      }
      this.clearProfile(); // what is drawn belongs to another choice
      // a change that is under way has dropped the lines in the session
      if (!this.busy()) {
        this.report(error, true);
      }
    } finally {
      this.countFetching(-1);
      void this.crossSection.update();
    }
  }

  private clearProfile(): void {
    this.plot = null;
    this.find("caption").textContent = "Select a line to see its profile.";
    for (const name of ["line", "layer", "offsets", "mean", "values"]) {
      delete this.profile.dataset[name];
      delete this.along.dataset[name];
    }
    this.drawPlots();
    void this.crossSection.update();
  }

  /** Draw the plots and state the value at the position, from what is known. */
  private drawPlots(): void {
    const plot = this.plot;
    // the cross-section of another line, or of other offsets, is not drawn
    const cross =
      plot !== null &&
      this.cross?.line === plot.line &&
      this.cross.values.length === plot.offsets.length
        ? this.cross
        : null;
    drawProfile(this.profile, plot, cross?.values ?? null);
    drawAlong(this.along, plot?.along ?? null, this.share);
    const stated = this.find("value-at");
    if (cross === null) {
      stated.textContent = "";
      delete this.profile.dataset.cross;
      delete stated.dataset.value;
      return;
    }
    const value = cross.values[(cross.values.length - 1) / 2];
    stated.textContent = `at ${cross.position.toFixed(1)} px: ${Number(value.toPrecision(5))}`;
    stated.dataset.value = String(value);
    this.profile.dataset.cross = cross.values.join();
  }

  /** The offsets of the profile, the same number to either side. */
  private offsets(): number[] {
    const { range, per } = this.profileValues;
    const side = Math.floor(range * per + 1e-9);
    return Array.from({ length: 2 * side + 1 }, (_, at) => (at - side) / per);
  }

  /** The fields of a request that samples the selected line as it is shown. */
  private sampled(): Header {
    const { interpolation } = this.profileValues;
    const header: Header = { line: this.selected, interpolation };
    if (this.move !== null && this.move.line === this.selected) {
      header.move = { ...this.move.values };
    }
    if (this.drawn !== "image") {
      header.layer = this.drawn;
    }
    return header;
  }

  /** The length of the selected line, with its pending move. */
  private selectedLength(): number {
    const [x1, y1, x2, y2] = this.lines.subarray(6 * this.selected);
    const length = Math.hypot(x2 - x1, y2 - y1);
    // a move moves each end along the line, positive towards the second
    return this.move !== null && this.move.line === this.selected
      ? length + this.move.values.end - this.move.values.start
      : length;
  }

  private followCross(): Latest<Wanted & Omit<Cross, "values">> {
    return new Latest({
      want: () => {
        const line = this.selected;
        const shown = this.full.checked && !this.surfaceOpen();
        if (!shown || line < 0 || this.drawn === "") {
          return null;
        }
        const position = this.share * this.selectedLength();
        const header = {
          op: "line_samples",
          ...this.sampled(),
          positions: [position],
          offsets: this.offsets(),
        };
        const row = Array.from(this.lines.subarray(6 * line, 6 * line + 6));
        const key = JSON.stringify([this.version, this.generation, row, header]);
        // while the slider is dragged, an answer for a place it has left shows
        const near = JSON.stringify([
          this.version,
          this.generation,
          row,
          { ...header, positions: [] },
        ]);
        return { header, key, near, line, position };
      },
      ask: (header) => this.ask(header),
      show: (reply, { line, position }) => {
        this.cross = { line, position, values: new Float64Array(reply.buffers[0]) };
        this.drawPlots();
      },
      clear: () => {
        this.cross = null;
        this.drawPlots();
      },
      fail: (error) => {
        this.cross = null;
        this.drawPlots();
        if (!this.busy() && !this.moveRefused()) {
          this.report(error, true);
        }
      },
      busy: (change) => this.countFetching(change),
    });
  }

  /** Whether the pending move has been refused, which its preview reports. */
  private moveRefused(): boolean {
    return this.previewFailed && this.move !== null;
  }

  /** Bring the quality surface up to date, where it is shown. */
  private showSurface(): void {
    // the surface of another line does not stay while this one's is on its way
    if (this.surface !== null && this.surface.data.line !== this.selected) {
      this.clearSurface();
    }
    this.find("surface-caption").textContent =
      this.selected < 0
        ? "Select a line to see its quality surface."
        : `Line ${this.selected}: mean gradient over shift and rotation`;
    void this.surfaces.update();
  }

  private followSurface(): Latest<SurfaceWanted> {
    return new Latest({
      want: () => {
        const line = this.selected;
        if (!this.surfaceOpen() || line < 0) {
          return null;
        }
        const values = this.surfaceValues;
        const header: Header = { op: "surface", line, ...values };
        if (this.move !== null && this.move.line === line) {
          header.move = { ...this.move.values };
        }
        const row = Array.from(this.lines.subarray(6 * line, 6 * line + 6));
        const key = JSON.stringify([this.version, row, header]);
        const basis = JSON.stringify([this.version, line, row, header.move]);
        return { header, key, basis, line, values };
      },
      ask: (header) => this.ask(header),
      show: ({ header, buffers }, wanted) => {
        const { line, values } = wanted;
        const data: Surface = {
          line,
          shift: values.shift,
          rotation: values.rotation,
          samples: values.samples,
          values: new Float64Array(buffers[0]),
          // a number that JSON cannot write arrives as its name
          value: Number(header.value),
          bestShift: Number(header.best_shift),
          bestRotation: Number(header.best_rotation),
          bestValue: Number(header.best_value),
        };
        this.surface = { ...wanted, data };
        this.describeSurface(data);
        this.drawSight();
      },
      clear: () => this.clearSurface(),
      fail: (error, { basis }) => {
        if (!this.busy() && !this.moveRefused()) {
          this.report(error, false);
        }
        const shown = this.surface;
        if (shown === null || shown.basis !== basis) {
          this.dropSurface(); // it is of the line as it was
          return;
        }
        // the controls have to state the values of what is drawn
        this.surfaceValues = shown.values;
        this.showSurfaceValues();
        return shown.key;
      },
      busy: (change) => this.countFetching(change),
    });
  }

  private clearSurface(): void {
    this.surfaces.forget();
    this.dropSurface();
  }

  /** Take the drawn surface away. */
  private dropSurface(): void {
    this.surface = null;
    this.describeSurface(null);
    this.drawSight();
  }

  /** State the marked positions and the values the surface spans. */
  private describeSurface(data: Surface | null): void {
    const canvas = this.surfaceCanvas;
    const current = this.find("surface-current");
    const best = this.find("surface-best");
    const range = this.find("surface-range");
    if (data === null) {
      for (const name of ["line", "grid", "value", "best"]) {
        delete canvas.dataset[name];
      }
      current.textContent = best.textContent = range.textContent = "";
      return;
    }
    const least = data.values.reduce((one, other) => Math.min(one, other));
    const largest = data.values.reduce((one, other) => Math.max(one, other));
    const number = (value: number) => String(Number(value.toPrecision(4)));
    const at = (shift: number, rotation: number, value: number) =>
      `shift ${number(shift)} px, rotation ${number(rotation)}\u00b0, ` +
      `value ${number(value)}`;
    current.textContent = `current: ${at(0, 0, data.value)}`;
    best.textContent = `best: ${at(data.bestShift, data.bestRotation, data.bestValue)}`;
    range.textContent = `values ${number(least)} to ${number(largest)}`;
    Object.assign(canvas.dataset, {
      line: data.line,
      grid: [data.samples, least, largest].join(),
      value: String(data.value),
      best: [data.bestShift, data.bestRotation, data.bestValue].join(),
    });
  }

  /** Draw the surface as it is seen now. */
  private drawSight(): void {
    this.turning = false;
    const { azimuth, elevation } = this.sight;
    this.surfaceCanvas.dataset.view = `${azimuth},${elevation}`;
    drawSurface(this.surfaceCanvas, this.surface?.data ?? null, azimuth, elevation);
  }

  private showSurfaceValues(): void {
    for (const [name, value] of Object.entries(this.surfaceValues)) {
      show(this.find(`surface-${name}`), value);
    }
  }

  /** Add the controls of the quality surface, which the mouse turns. */
  private buildSurface(): void {
    const box = this.find("surface-values");
    const labels = { shift: "shift (px)", rotation: "rotation (\u00b0)", samples: "samples" };
    const entered = (name: keyof SurfaceValues, value: unknown) => {
      this.surfaceValues = { ...this.surfaceValues, [name]: value };
      this.showSurfaceValues();
      this.error.textContent = "";
      this.showSurface();
    };
    for (const name of ["shift", "rotation", "samples"] as const) {
      control(box, `surface-${name}`, labels[name], "number", (value) => {
        entered(name, value);
      });
    }
    const interpolation = choice(box, "surface-interpolation", "interpolation");
    interpolation.addEventListener("change", () => {
      entered("interpolation", interpolation.value);
    });
    this.showSurfaceValues();

    const canvas = this.surfaceCanvas;
    let last: [number, number] | null = null;
    canvas.addEventListener("pointerdown", (event) => {
      if (event.button === 0) {
        canvas.setPointerCapture(event.pointerId);
        last = [event.clientX, event.clientY];
      }
    });
    canvas.addEventListener("pointermove", (event) => {
      if (last === null) {
        return;
      }
      const { azimuth, elevation } = this.sight;
      const [x, y] = last;
      last = [event.clientX, event.clientY];
      this.sight = {
        azimuth: azimuth + (event.clientX - x) * TURN,
        elevation: Math.min(90, Math.max(0, elevation + (event.clientY - y) * TURN)),
      };
      // drawn once a frame, however often the pointer moves
      if (!this.turning) {
        this.turning = true;
        requestAnimationFrame(() => this.drawSight());
      }
    });
    for (const end of ["pointerup", "pointercancel"]) {
      canvas.addEventListener(end, () => (last = null));
    }
    this.find("surface-reset").addEventListener("click", () => {
      this.sight = { ...FIRST_SIGHT };
      this.drawSight();
    });
    new ResizeObserver(() => this.drawSight()).observe(canvas);
  }

  /** Mark in the image where the cross-section of the selected line lies. */
  private showMark(): void {
    const shown = this.full.checked && !this.surfaceOpen();
    if (!shown || this.selected < 0 || this.drawn === "") {
      this.canvas.setMark(null);
      return;
    }
    const [x1, y1, x2, y2] = this.shownEnds();
    const length = Math.hypot(x2 - x1, y2 - y1) || 1;
    const x = x1 + this.share * (x2 - x1);
    const y = y1 + this.share * (y2 - y1);
    const reach = this.profileValues.range / length;
    const [acrossX, acrossY] = [(y1 - y2) * reach, (x2 - x1) * reach];
    this.canvas.setMark([x - acrossX, y - acrossY, x + acrossX, y + acrossY]);
  }

  /** Give the surface and the full profile more of the page. */
  private makeRoom(): void {
    const tall = this.full.checked || this.surfaceOpen();
    this.root.querySelector(".app")!.classList.toggle("tall", tall);
  }

  /** Add the controls of the full profile. */
  private buildProfile(): void {
    const box = this.find("profile-values");
    const labels = { range: "range (px)", per: "per px", step: "every (px)" };
    for (const name of ["range", "per", "step"] as const) {
      const [least, most] = PROFILE_BOUNDS[name];
      const input = control(box, `profile-${name}`, labels[name], "number", (value) => {
        const held = Math.min(most, Math.max(least, Number(value)));
        this.profileValues[name] = name === "per" ? Math.round(held) : held;
        show(input, this.profileValues[name]);
        void this.showViews();
      });
      input.min = String(least);
      input.max = String(most);
      show(input, this.profileValues[name]);
    }
    const interpolation = choice(box, "profile-interpolation", "interpolation");
    interpolation.value = this.profileValues.interpolation;
    interpolation.addEventListener("change", () => {
      this.profileValues.interpolation = interpolation.value;
      void this.showViews();
    });

    this.full.addEventListener("change", () => {
      const full = this.full.checked;
      box.hidden = !full;
      this.along.hidden = !full;
      this.find("position-row").hidden = !full;
      this.makeRoom();
      void this.showViews();
    });
    const position = this.find<HTMLInputElement>("position");
    position.addEventListener("input", () => {
      this.share = Number(position.value) / Number(position.max);
      // the marks follow the pointer, the values as fast as they are answered
      this.showMark();
      this.drawPlots();
      void this.crossSection.update();
    });
    const resized = new ResizeObserver(() => this.drawPlots());
    resized.observe(this.profile);
    resized.observe(this.along);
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
interface Workbench {
  find<T extends HTMLElement>(name: string): T;
  /** Send a request; a refused one throws the core's message. */
  ask(header: Header, buffers?: readonly ArrayBuffer[]): Promise<Reply>;
  report(error: unknown): void;
  clearError(): void;
  /** Count a request that is unanswered, with 1, and -1 once it is. */
  busy(change: number): void;
  canvas: Canvas;
  /** The lines that are shown. */
  lines(): Float64Array;
  /** Whether they are the session's, and nothing is about to change them. */
  settled(): boolean;
  /** The selected line, or -1. */
  selected(): number;
  /** Select a line and bring it into view. */
  select(line: number): void;
}

/** The checks of the inspector's matching, with where they start. */
const CHECKS = {
  distance: { label: "distance (px)", start: 1.5, unit: " px" },
  angle: { label: "angle (\u00b0)", start: 4, unit: "\u00b0" },
  error: { label: "error (px)", start: 1, unit: " px" },
} as const;

type CheckName = keyof typeof CHECKS;

const CHECK_NAMES = Object.keys(CHECKS) as CheckName[];

/** The values of the checks; null leaves one out. */
type Checks = Record<CheckName, number | null>;

/** The inspector's matches, in the order of the truth lines. */
interface Matches {
  checks: Checks;
  /** The truth line and the line of each match. */
  pairs: Int32Array;
  /** Error, angle, length difference and both end distances of each match. */
  values: Float64Array;
  /** The lines the page showed, whose rows the pairs name. */
  lines: Float64Array;
  /** The line of each match as the session had it, one row of six each. */
  matched: Float64Array;
}

/** A truth line and a line compared, matched or not. */
interface Pair {
  truth: number;
  line: number;
  values: Float64Array;
}

/** The values of a comparison, as the elements that state them are named. */
const PAIR_VALUES = {
  error: "error",
  angle: "angle (\u00b0)",
  length: "length difference",
  start: "start distance",
  end: "end distance",
};

/** The scores of an evaluation, as the session states them, and the partners. */
interface Scores {
  header: Header;
  threshold: number;
  /** The truth line of each line, or -1. */
  lineTruth: Int32Array;
  /** The line of each truth line, or -1. */
  truthLine: Int32Array;
}

/** The scores that are shares, and those that are counts, with their labels. */
const SHARES = { precision: "precision", recall: "recall", f1: "F1", sap: "sAP" };
const COUNTS = {
  true_positives: "true positives",
  false_positives: "false positives",
  false_negatives: "false negatives",
  truth_count: "truth lines",
};

/** The ground truth of the session, as far as the page shows it. */
interface Truth {
  /** The image names of the file, in its order. */
  images: string[];
  /** The chosen one, or null while none is. */
  image: string | null;
  /** x1, y1, x2, y2 of each line of the chosen image, or null without one. */
  rows: Float64Array | null;
}

/** The largest ground truth file the library reads. */
const MAX_TRUTH_BYTES = 32 * 1024 * 1024;

/** The values of normalized coordinates, as the library starts with them. */
const NORMALIZED = {
  image_width: 16384,
  image_height: 16384,
  reduced_scale: 16,
  offset: 0.5,
};

/**
 * The tab `Evaluate`: the ground truth of the session and what the lines are
 * measured to be against it. It asks for nothing while the tab is closed.
 */
class Evaluation {
  private shown = false;
  private truth: Truth = { images: [], image: null, rows: null };
  /** Counts the times the session may have been changed by another host. */
  private reads = 0;
  /** The count of `reads` at which the ground truth shown was stated. */
  private readAt = 0;
  private normalized = { ...NORMALIZED };
  private readonly held: Latest<Wanted>;
  /** Counts the times the lines or the ground truth have become others. */
  private stamp = 0;
  private threshold = 5;
  private scores: Scores | null = null;
  /** The threshold a person has asked for scores with, while they are due. */
  private scoresWanted: number | null = null;
  /**
   * Whether a person has asked for scores, or for matches, of these lines and
   * this ground truth, refused or not: another value then measures again.
   */
  private scoresAsked = false;
  private matchesAsked = false;
  private readonly scored: Latest<Wanted>;
  private readonly checked = {} as Record<
    CheckName,
    { on: HTMLInputElement; value: HTMLInputElement }
  >;
  private matches: Matches | null = null;
  /** The matches of the lines as they were before, where those are kept. */
  private before: Matches | null = null;
  /** The changes of the errors, and the two sets they were worked out from. */
  private gained: { before: Matches; matches: Matches; values: number[] } | null =
    null;
  /** The checks a person has asked for matches with, while they are due. */
  private matchWanted: Checks | null = null;
  private readonly matched: Latest<Wanted>;
  /** What was measured last, whose pairs color the lines. */
  private last: "scores" | "matches" = "scores";
  /** The chosen truth line, or -1. */
  private chosen = -1;
  private pair: Pair | null = null;
  private readonly compared: Latest<Wanted & { truth: number; line: number }>;
  private truthList!: Rows;
  private matchList!: Rows;
  private oldList!: Rows;
  private newList!: Rows;

  constructor(private readonly bench: Workbench) {
    this.held = this.followTruth();
    this.scored = this.followScores();
    this.matched = this.followMatches();
    this.compared = this.followPair();
    this.buildTruth();
    this.buildScores();
    this.buildInspector();
    this.buildComparison();
    this.showTruth();
    this.showResults();
    this.showChosen();
  }

  /** The tab is opened or closed. */
  open(shown: boolean): void {
    this.shown = shown;
    this.bench.find("truth-file").closest(".app")!.classList.toggle("evaluating", shown);
    this.draw();
    this.update();
  }

  /** What is known of the ground truth may not be the session's any more. */
  outdate(): void {
    this.reads += 1;
  }

  /** Ask for what is shown here and is not known. */
  update(): void {
    void this.held.update();
    void this.scored.update();
    void this.matched.update();
    void this.compared.update();
  }

  selectionChanged(): void {
    this.showPair();
    void this.compared.update();
  }

  /** The lines a click in the image can hit: those that are drawn. */
  pickable(lines: Float64Array): Float64Array {
    if (!this.alone()) {
      return lines;
    }
    const kept = [...this.partners(), this.bench.selected()];
    const drawn = new Float64Array(lines.length).fill(NaN);
    for (const line of kept) {
      if (line >= 0) {
        drawn.set(lines.subarray(6 * line, 6 * line + 6), 6 * line);
      }
    }
    return drawn;
  }

  /**
   * Choose the truth line that a click hits, no farther than `nearest`; a click
   * on nothing at all unchooses.
   *
   * @returns Whether a truth line was chosen.
   */
  pick(x: number, y: number, reach: number, nearest: number): boolean {
    const { rows } = this.truth;
    if (!this.shown || rows === null) {
      return false;
    }
    let hit = -1;
    let squared = reach * reach;
    for (let from = 0; from < rows.length; from += 4) {
      const away = distanceSquared(rows, from, x, y);
      const drawn = !this.alone() || from === 4 * this.chosen;
      if (drawn && away <= squared) {
        hit = from / 4;
        squared = away;
      }
    }
    if (hit >= 0 && Math.sqrt(squared) <= nearest) {
      this.choose(hit);
      return true;
    }
    if (hit < 0 && nearest === Infinity) {
      this.choose(-1);
    }
    return false;
  }

  /**
   * The lines are shown anew.
   *
   * @param other - Whether they are other lines, so that what was measured of
   *   the ones before does not hold.
   */
  follow(other: boolean): void {
    if (other) {
      this.forget();
    }
    this.draw(); // the canvas has dropped what it knew of each line
  }

  /** Enable what can measure now. */
  holdControls(): void {
    for (const name of ["evaluate", "match"]) {
      this.bench.find<HTMLButtonElement>(name).disabled = !this.measurable();
    }
  }

  private measurable(): boolean {
    const known = this.readAt === this.reads && this.truth.rows !== null;
    return known && this.bench.settled();
  }

  /**
   * Drop what was measured. While comparing, the matches are kept as those
   * before, and matching is due again with their checks.
   */
  private forget(): void {
    this.stamp += 1;
    this.scores = null;
    this.scoresWanted = null;
    if (this.comparing() && (this.matches ?? this.before) !== null) {
      this.before = this.matches ?? this.before;
      this.matchWanted = this.checks();
    } else {
      this.matchWanted = null;
    }
    this.scoresAsked = false;
    this.matchesAsked = this.matchWanted !== null;
    this.matches = null;
    this.pair = null;
    this.showResults();
    this.showChosen();
  }

  private alone(): boolean {
    const only = this.bench.find<HTMLInputElement>("alone").checked;
    return this.shown && only && this.chosen >= 0;
  }

  /** Choose a truth line, or none with -1. */
  private choose(truth: number): void {
    this.chosen = truth;
    this.showChosen();
    this.draw();
    void this.compared.update();
  }

  /** The matches of the chosen truth line: from which to before which. */
  private range(truth: number): [number, number] {
    const pairs = this.matches?.pairs ?? new Int32Array();
    // the matches are in the order of the truth lines
    const first = (wanted: number) => {
      let [low, high] = [0, pairs.length / 2];
      while (low < high) {
        const middle = (low + high) >> 1;
        if (pairs[2 * middle] < wanted) {
          low = middle + 1;
        } else {
          high = middle;
        }
      }
      return low;
    };
    return [first(truth), first(truth + 1)];
  }

  /** The lines that are partners of the chosen truth line. */
  private partners(): number[] {
    if (this.chosen < 0) {
      return [];
    }
    // the partners the colors and the legend speak of
    if (this.matches !== null && this.last === "matches") {
      const [from, to] = this.range(this.chosen);
      return Array.from(
        { length: to - from },
        (_, at) => this.matches!.pairs[2 * (from + at) + 1],
      );
    }
    const line = this.scores?.truthLine[this.chosen] ?? -1;
    return line < 0 ? [] : [line];
  }

  private followTruth(): Latest<Wanted> {
    return new Latest({
      want: () => {
        if (!this.shown || this.readAt === this.reads) {
          return null;
        }
        return { header: { op: "ground_truth" }, key: String(this.reads) };
      },
      ask: (header) => this.bench.ask(header),
      show: (reply) => {
        this.take(reply);
        this.update(); // what waited for the ground truth is due now
      },
      clear: () => {},
      fail: (error) => this.bench.report(error),
      busy: (change) => this.bench.busy(change),
    });
  }

  private buildScores(): void {
    const { find } = this.bench;
    const box = find("threshold-value");
    const input = control(box, "threshold", "match threshold (px)", "number", (value) => {
      this.threshold = Number(value);
      show(input, this.threshold);
      if (this.scoresAsked) {
        this.evaluate();
      }
    });
    input.step = "any";
    show(input, this.threshold);
    find("evaluate").addEventListener("click", () => this.evaluate());
    find("scores").replaceChildren(
      ...Object.entries({ ...SHARES, ...COUNTS }).flatMap(([name, label]) => {
        const term = document.createElement("dt");
        term.textContent = label;
        const value = document.createElement("dd");
        value.dataset.testid = `score-${name}`;
        return [term, value];
      }),
    );
  }

  private buildInspector(): void {
    const { find } = this.bench;
    const box = find("checks");
    for (const name of CHECK_NAMES) {
      const { label, start } = CHECKS[name];
      const row = document.createElement("div");
      row.className = "check-value";
      const on = document.createElement("input");
      on.type = "checkbox";
      on.checked = true;
      on.dataset.testid = `check-${name}`;
      on.setAttribute("aria-label", `check the ${name}`);
      row.append(on);
      const value = control(row, `match-${name}`, label, "number", (entered) => {
        show(value, entered);
        this.matchAgain();
      });
      value.step = "any";
      show(value, start);
      on.addEventListener("change", () => {
        value.disabled = !on.checked;
        this.matchAgain();
      });
      box.append(row);
      this.checked[name] = { on, value };
    }
    find("match").addEventListener("click", () => this.match());
    find("alone").addEventListener("change", () => this.draw());
    const fixed = (values: ArrayLike<number>, digits: number) =>
      Array.from(values, (value) => value.toFixed(digits));
    this.truthList = new Rows(
      find("truth-list"),
      "truth-row",
      ["#", "x1", "y1", "x2", "y2", "length", "angle", "matches"],
      (at) => {
        const [x1, y1, x2, y2] = this.truth.rows!.subarray(4 * at, 4 * at + 4);
        const angle = (Math.atan2(y2 - y1, x2 - x1) * 180) / Math.PI;
        const [from, to] = this.range(at);
        const count = this.matches === null ? "\u2013" : String(to - from);
        const length = Math.hypot(x2 - x1, y2 - y1);
        return [String(at), ...fixed([x1, y1, x2, y2, length, angle], 1), count];
      },
      (at) => {
        this.choose(at);
        const [x1, y1, x2, y2] = this.truth.rows!.subarray(4 * at, 4 * at + 4);
        this.bench.canvas.reveal((x1 + x2) / 2, (y1 + y2) / 2);
      },
    );
    this.matchList = new Rows(
      find("match-list"),
      "match-row",
      ["line", "error", "angle", "length", "start", "end"],
      (at) => {
        const match = this.range(this.chosen)[0] + at;
        const { pairs, values } = this.matches!;
        const line = String(pairs[2 * match + 1]);
        return [line, ...fixed(values.subarray(5 * match, 5 * match + 5), 2)];
      },
      (at) => {
        const match = this.range(this.chosen)[0] + at;
        this.bench.select(this.matches!.pairs[2 * match + 1]);
      },
    );
    find("pair").replaceChildren(
      ...Object.entries(PAIR_VALUES).flatMap(([name, label]) => {
        const term = document.createElement("dt");
        term.textContent = label;
        const value = document.createElement("dd");
        value.dataset.testid = `pair-${name}`;
        return [term, value];
      }),
    );
  }

  private comparing(): boolean {
    return this.bench.find<HTMLInputElement>("compare").checked;
  }

  private buildComparison(): void {
    const { find } = this.bench;
    const compare = find<HTMLInputElement>("compare");
    compare.addEventListener("change", () => {
      if (!compare.checked) {
        this.before = null;
      }
      this.showComparison();
    });
    const titles = ["truth", "line", "error", "angle", "length", "start", "end"];
    const cells = (matches: Matches, at: number) => [
      String(matches.pairs[2 * at]),
      String(matches.pairs[2 * at + 1]),
      ...Array.from(matches.values.subarray(5 * at, 5 * at + 5), (value) =>
        value.toFixed(2),
      ),
    ];
    this.oldList = new Rows(
      find("old-list"),
      "old-row",
      titles,
      (at) => cells(this.before!, at),
      // the line may have another number by now
      (at) => this.choose(this.before!.pairs[2 * at]),
    );
    this.newList = new Rows(
      find("new-list"),
      "new-row",
      [...titles, "gain %"],
      (at) => {
        const gain = this.gains()?.[at];
        const stated =
          gain === undefined ? "" : Number.isFinite(gain) ? gain.toFixed(1) : "\u2013";
        return [...cells(this.matches!, at), stated];
      },
      (at) => {
        const [truth, line] = this.matches!.pairs.subarray(2 * at, 2 * at + 2);
        this.choose(truth);
        this.bench.select(line);
      },
    );
    find("save-latex").addEventListener("click", () => void this.saveLatex());
  }

  /** Save the two sets of matches as the session writes them. */
  private async saveLatex(): Promise<void> {
    const { before, matches } = this;
    if (before === null || matches === null) {
      return;
    }
    try {
      const buffers = [before, matches].flatMap((set) => [
        set.values.slice().buffer as ArrayBuffer,
        set.matched.slice().buffer as ArrayBuffer,
      ]);
      const reply = await this.bench.ask({ op: "latex" }, buffers);
      save("analysis.txt", textOf(reply), "text/plain");
    } catch (error) {
      this.bench.report(error);
    }
  }

  /**
   * How much each match's error has fallen in percent, row by row, or null
   * where the two sets are not of one size.
   */
  private gains(): number[] | null {
    const { before, matches } = this;
    if (before === null || matches?.pairs.length !== before.pairs.length) {
      return null;
    }
    // every row in view asks, so they are worked out once for two sets
    if (this.gained?.before !== before || this.gained.matches !== matches) {
      const values = Array.from({ length: matches.pairs.length / 2 }, (_, at) => {
        const [old, now] = [before.values[5 * at], matches.values[5 * at]];
        return ((old - now) / old) * 100;
      });
      this.gained = { before, matches, values };
    }
    return this.gained.values;
  }

  private showComparison(): void {
    const { find } = this.bench;
    const { before, matches } = this;
    find("comparison").hidden = !this.comparing();
    this.oldList.show((before?.pairs.length ?? 0) / 2);
    this.newList.show((matches?.pairs.length ?? 0) / 2);
    find<HTMLButtonElement>("save-latex").disabled =
      before === null || matches === null;
    find("comparison-note").textContent =
      before === null
        ? "Match, then change the lines: what matched before is kept here."
        : matches !== null && this.gains() === null
          ? "The two sets differ in size, so no percentage is given."
          : "";
  }

  /** The checks as the controls state them. */
  private checks(): Checks {
    return Object.fromEntries(
      CHECK_NAMES.map((name) => {
        const { on, value } = this.checked[name];
        return [name, on.checked ? Number(value.dataset.value) : null];
      }),
    ) as Checks;
  }

  private match(): void {
    this.bench.clearError();
    this.matches = null;
    this.matchWanted = this.checks();
    this.matchesAsked = true;
    this.last = "matches";
    this.matched.forget(); // what has been refused is asked for again
    this.showResults();
    this.showChosen();
    this.draw();
    this.update();
  }

  /** Match again with other checks, where matches have been asked for. */
  private matchAgain(): void {
    if (this.matchesAsked) {
      this.match();
    }
  }

  private followMatches(): Latest<Wanted> {
    return new Latest({
      want: () => {
        const checks = this.matchWanted;
        const due = checks !== null && this.matches === null;
        if (!this.shown || !due || !this.measurable()) {
          return null;
        }
        const header = { op: "match_ground_truth", ...checks };
        return { header, key: JSON.stringify([this.stamp, checks]) };
      },
      ask: (header) => this.bench.ask(header),
      show: ({ buffers }) => {
        this.matches = {
          checks: this.matchWanted!,
          pairs: new Int32Array(buffers[0]),
          values: new Float64Array(buffers[1]),
          lines: this.bench.lines(),
          matched: new Float64Array(buffers[2]),
        };
        this.last = "matches";
        this.showResults();
        this.showChosen();
        this.draw();
      },
      clear: () => {},
      fail: (error) => {
        this.matchWanted = null;
        this.bench.report(error);
      },
      busy: (change) => this.bench.busy(change),
    });
  }

  private followPair(): Latest<Wanted & { truth: number; line: number }> {
    return new Latest({
      want: () => {
        const truth = this.chosen;
        const line = this.bench.selected();
        if (!this.shown || truth < 0 || line < 0 || !this.measurable()) {
          return null;
        }
        const header = { op: "compare_to_truth", truth, line };
        return { header, truth, line, key: JSON.stringify([this.stamp, truth, line]) };
      },
      ask: (header) => this.bench.ask(header),
      show: ({ buffers }, { truth, line }) => {
        this.pair = { truth, line, values: new Float64Array(buffers[0]) };
        this.showPair();
      },
      clear: () => {
        this.pair = null;
        this.showPair();
      },
      fail: (error) => {
        this.pair = null;
        this.showPair();
        this.bench.report(error);
      },
      busy: (change) => this.bench.busy(change),
    });
  }

  /** State the matches, and which truth line is chosen. */
  private showChosen(): void {
    const { find } = this.bench;
    const count = (this.truth.rows?.length ?? 0) / 4;
    this.truthList.show(count, this.chosen);
    const [from, to] = this.chosen < 0 ? [0, 0] : this.range(this.chosen);
    this.matchList.show(to - from);
    find("match-count").textContent =
      this.matches === null ? "" : `${this.matches.pairs.length / 2} matches`;
    find("matched-caption").textContent =
      this.chosen < 0
        ? "Choose a truth line in the list or in the image."
        : `Matches of truth line ${this.chosen}`;
    this.showPair();
    this.showComparison();
  }

  private showPair(): void {
    const { find } = this.bench;
    const line = this.bench.selected();
    const pair = this.pair;
    const current = pair !== null && pair.truth === this.chosen && pair.line === line;
    find("pair").hidden = !current;
    find("pair-caption").textContent = current
      ? `Truth line ${pair.truth} and line ${pair.line}`
      : "Choose a truth line and a line to compare them.";
    if (current) {
      Object.keys(PAIR_VALUES).forEach((name, at) => {
        find(`pair-${name}`).textContent = pair.values[at].toFixed(3);
      });
    }
  }

  private evaluate(): void {
    this.bench.clearError();
    this.scores = null;
    this.scoresWanted = this.threshold;
    this.scoresAsked = true;
    this.last = "scores";
    this.scored.forget(); // what has been refused is asked for again
    this.showResults();
    this.draw();
    this.update();
  }

  private followScores(): Latest<Wanted> {
    return new Latest({
      want: () => {
        const threshold = this.scoresWanted;
        const due = threshold !== null && this.scores === null;
        if (!this.shown || !due || !this.measurable()) {
          return null;
        }
        const header = { op: "evaluate", threshold };
        return { header, key: JSON.stringify([this.stamp, threshold]) };
      },
      ask: (header) => this.bench.ask(header),
      show: ({ header, buffers }, { header: asked }) => {
        this.scores = {
          header,
          threshold: Number(asked.threshold),
          lineTruth: new Int32Array(buffers[0]),
          truthLine: new Int32Array(buffers[1]),
        };
        this.last = "scores";
        this.showResults();
        this.showChosen();
        this.draw();
      },
      clear: () => {},
      fail: (error) => {
        this.scoresWanted = null;
        this.bench.report(error);
      },
      busy: (change) => this.bench.busy(change),
    });
  }

  /** State the scores and what the colors in the image mean. */
  private showResults(): void {
    const { find } = this.bench;
    const scores = this.scores;
    find("scores").hidden = scores === null;
    const colors = this.colors();
    find("legend").hidden = colors === null;
    find("legend-text").textContent = colors?.legend ?? "";
    if (scores === null) {
      return;
    }
    for (const name of Object.keys(SHARES)) {
      find(`score-${name}`).textContent = Number(scores.header[name]).toFixed(3);
    }
    for (const name of Object.keys(COUNTS)) {
      find(`score-${name}`).textContent = String(scores.header[name]);
    }
  }

  /** Which pairs color the lines, and what says so; null where none do. */
  private colors() {
    const { last, scores, matches } = this;
    if (last === "scores" && scores !== null) {
      const truthLine = scores.truthLine;
      return {
        from: last,
        missed: Uint8Array.from(truthLine, (line) => (line < 0 ? 1 : 0)),
        unmatched: Uint8Array.from(scores.lineTruth, (truth) => (truth < 0 ? 1 : 0)),
        legend:
          "Colors: the pairs of the scores, one to one, " +
          `within ${scores.threshold} px mean distance of the end points.`,
      };
    }
    if (last === "matches" && matches !== null) {
      const missed = new Uint8Array((this.truth.rows?.length ?? 0) / 4).fill(1);
      const unmatched = new Uint8Array(matches.lines.length / 6).fill(1);
      for (let at = 0; at < matches.pairs.length; at += 2) {
        missed[matches.pairs[at]] = 0;
        unmatched[matches.pairs[at + 1]] = 0;
      }
      const set = CHECK_NAMES.filter((name) => matches.checks[name] !== null).map(
        (name) => `${name} ${matches.checks[name]}${CHECKS[name].unit}`,
      );
      return {
        from: last,
        missed,
        unmatched,
        legend: `Colors: the inspector's matches, within ${set.join(", ")}.`,
      };
    }
    return null;
  }

  private buildTruth(): void {
    const { find } = this.bench;
    const normalized = find<HTMLInputElement>("truth-normalized");
    const values = find("truth-normalized-values");
    normalized.addEventListener("change", () => (values.hidden = !normalized.checked));
    for (const name of Object.keys(NORMALIZED) as (keyof typeof NORMALIZED)[]) {
      const input = control(values, `truth-${name}`, name, "number", (value) => {
        this.normalized[name] = Number(value);
        show(input, this.normalized[name]);
      });
      input.step = "any";
      show(input, this.normalized[name]);
    }
    const file = find<HTMLInputElement>("truth-file");
    file.addEventListener("change", () => {
      const chosen = file.files?.[0];
      file.value = ""; // the same file can be chosen again
      if (chosen !== undefined) {
        void this.load(chosen);
      }
    });
    const image = find<HTMLSelectElement>("truth-image");
    image.addEventListener("change", () => {
      const name = this.truth.images[Number(image.value)];
      if (image.value !== "" && name !== undefined) {
        void this.change({ op: "select_ground_truth", name });
      }
    });
    find("truth-clear").addEventListener("click", () => {
      void this.change({ op: "clear_ground_truth" });
    });
  }

  private async load(file: File): Promise<void> {
    // a server closes the connection on a message far larger than this
    if (file.size > MAX_TRUTH_BYTES) {
      this.bench.clearError();
      const most = `${MAX_TRUTH_BYTES / 1024 / 1024} MiB`;
      this.bench.report(
        new Error(`the ground truth file is larger than ${most}, the most that is read`),
      );
      return;
    }
    const header: Header = { op: "load_ground_truth" };
    if (this.bench.find<HTMLInputElement>("truth-normalized").checked) {
      header.normalized = { ...this.normalized };
    }
    await this.change(header, file);
  }

  /** Change the session's ground truth and show what it is then. */
  private async change(header: Header, file?: File): Promise<void> {
    this.bench.clearError();
    this.bench.busy(1);
    try {
      const buffers = file === undefined ? [] : [await file.arrayBuffer()];
      this.take(await this.bench.ask(header, buffers));
    } catch (error) {
      this.bench.report(error);
      this.showTruth(); // the choice is still the one in use
    } finally {
      this.bench.busy(-1);
      this.update();
    }
  }

  /** Show the ground truth that an answer about it states. */
  private take({ header, buffers }: Reply): void {
    this.readAt = this.reads;
    const truth: Truth = {
      images: header.images as string[],
      image: header.image as string | null,
      rows: header.truth_count === null ? null : new Float64Array(buffers[0]),
    };
    if (!sameTruth(truth, this.truth)) {
      this.truth = truth;
      this.chosen = -1;
      // matches of other truth lines are nothing to compare with
      this.matches = this.before = null;
      this.matchWanted = null;
      this.forget();
    }
    this.truth = truth;
    this.showTruth();
    this.showChosen();
    this.holdControls();
    this.draw();
  }

  /** Let the controls state the ground truth that is known. */
  private showTruth(): void {
    const { find } = this.bench;
    const { images, image, rows } = this.truth;
    const select = find<HTMLSelectElement>("truth-image");
    // a file without names has the one name ""
    const options = images.map(
      (name, at) => new Option(name === "" ? "(no name)" : name, String(at)),
    );
    if (image === null) {
      options.unshift(new Option("choose an image", ""));
    }
    select.replaceChildren(...options);
    select.value = image === null ? "" : String(images.indexOf(image));
    find("truth-image-row").hidden = images.length === 0;
    find<HTMLButtonElement>("truth-clear").disabled = images.length === 0;
    const count = rows === null ? 0 : rows.length / 4;
    find("truth-count").textContent =
      images.length === 0
        ? "No ground truth is loaded."
        : rows === null
          ? "Choose the image of the ground truth."
          : `${count} truth ${count === 1 ? "line" : "lines"}`;
  }

  /** Give the canvas what it draws of the ground truth. */
  private draw(): void {
    const { rows } = this.truth;
    const { canvas } = this.bench;
    if (!this.shown || rows === null) {
      canvas.setOverlay(null);
      canvas.coloredBy(null);
      return;
    }
    const colors = this.colors();
    canvas.setOverlay({
      truth: new Float32Array(rows),
      missed: colors?.missed ?? null,
      unmatched: colors?.unmatched ?? null,
      chosen:
        this.chosen < 0 ? null : { truth: this.chosen, partners: this.partners() },
      alone: this.alone(),
    });
    canvas.coloredBy(colors?.from ?? null);
  }
}

/** Whether two answers about the ground truth state the same. */
function sameTruth(first: Truth, second: Truth): boolean {
  return (
    first.image === second.image &&
    JSON.stringify(first.images) === JSON.stringify(second.images) &&
    (first.rows === null) === (second.rows === null) &&
    sameNumbers(first.rows ?? [], second.rows ?? [])
  );
}

/** Add a labeled choice of an interpolation. */
function choice(parent: HTMLElement, id: string, label: string): HTMLSelectElement {
  const select = document.createElement("select");
  select.dataset.testid = id;
  select.append(...INTERPOLATIONS.map((name) => new Option(name)));
  const wrapper = document.createElement("label");
  wrapper.append(label, select);
  parent.append(wrapper);
  return select;
}

/** Let a list hold these boxes, in their order. */
function place(list: HTMLElement, boxes: HTMLElement[]): void {
  // moving an element takes the focus out of it
  if (
    boxes.length !== list.children.length ||
    boxes.some((box, at) => box !== list.children[at])
  ) {
    list.replaceChildren(...boxes);
  }
}

/** The control of a tool's value, which starts at its default. */
function valueControl(value: ToolValue): HTMLInputElement | HTMLSelectElement {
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
function takeOver(from: HTMLElement, to: HTMLElement): void {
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

/** Save a text as a file. */
function save(name: string, text: string, type: string): void {
  const link = document.createElement("a");
  link.href = URL.createObjectURL(new Blob([text], { type }));
  link.download = name;
  // not in the page, so that no notebook takes the click for itself
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 10_000);
}

/** The text that an answer holds as its array. */
function textOf(reply: Reply): string {
  return new TextDecoder().decode(reply.buffers[0]);
}

/** The gray image that an answer holds as one of its arrays. */
function grayOf(reply: Reply, index: number): Gray {
  const [height, width] = (reply.header.arrays as ArrayInfo[])[index].shape;
  return { pixels: new Uint8Array(reply.buffers[index]), width, height };
}

/** Whether two gray images hold the same pixels. */
function sameGray(first: Gray | null, second: Gray): boolean {
  return (
    first !== null &&
    first.width === second.width &&
    first.height === second.height &&
    first.pixels.every((value, index) => value === second.pixels[index])
  );
}

/**
 * Add a labeled input, which hands on the value a person has entered.
 *
 * @param parent - Gets the label with the input.
 * @param id - The input's test id.
 * @param label - What the input is for.
 * @param type - The input's type.
 * @param entered - Called with a number, a bool or a text.
 */
function control(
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
function show(input: HTMLElement, value: unknown): void {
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

/** The end points of lines, which are rows of x1, y1, x2, y2 and a normal. */
function endsOf(lines: Float64Array): Float32Array {
  const ends = new Float32Array((lines.length / 6) * 4);
  for (let from = 0, to = 0; from < lines.length; from += 6, to += 4) {
    ends[to] = lines[from];
    ends[to + 1] = lines[from + 1];
    ends[to + 2] = lines[from + 2];
    ends[to + 3] = lines[from + 3];
  }
  return ends;
}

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
  let viewer: Viewer | null = null;
  try {
    viewer = new Viewer(root, transport, listener);
  } catch (error) {
    root.querySelector('[data-testid="error"]')!.textContent = String(error);
  }
  transport.follow?.((edited) => viewer?.sync(edited));
  return {
    reload: () => viewer?.reload(),
    sync: (edited = false) => viewer?.sync(edited),
    select: (line) => viewer?.choose(line),
    dispose: () => viewer?.dispose(),
  };
}

/** The height the front end gets where its place gives it none. */
const HEIGHT = "640px";

/** The model of a notebook widget, as anywidget hands it to `render`. */
interface Model {
  get(name: string): unknown;
  set(name: string, value: unknown): void;
  save_changes(): void;
  send(content: unknown, callbacks?: unknown, buffers?: ArrayBuffer[]): void;
  on(name: string, call: (content: Header, buffers: Binary[]) => void): void;
  off(name: string, call: (content: Header, buffers: Binary[]) => void): void;
}

/** A buffer as a notebook hands it over. */
type Binary = ArrayBuffer | ArrayBufferView;

/** The bytes of a buffer on their own, aligned for any typed array. */
function bytesOf(buffer: Binary): ArrayBuffer {
  if (!ArrayBuffer.isView(buffer)) {
    return buffer;
  }
  const view = new Uint8Array(buffer.buffer, buffer.byteOffset, buffer.byteLength);
  return view.slice().buffer as ArrayBuffer;
}

/**
 * The most bytes of buffers a view sends: Jupyter takes 10 MiB in one message
 * and drops the kernel's connection on a larger one. The rest is for the header.
 */
const MAX_SENT = 10 * 1024 * 1024 - 64 * 1024;

/**
 * Talk to the session of a widget over the notebook's messages. Every view of a
 * widget gets every answer, so a view marks its requests as its own.
 */
function widgetTransport(
  model: Model,
): ClosableTransport & { sent(id: unknown): boolean } {
  const own = Math.random().toString(36).slice(2);
  const waiting = new Map<string, (reply: Reply) => void>();
  let last = 0;
  const receive = (content: Header, buffers: Binary[]) => {
    const resolve = waiting.get(content.id as string);
    if (resolve !== undefined) {
      waiting.delete(content.id as string);
      resolve({ header: content, buffers: buffers.map(bytesOf) });
    }
  };
  model.on("msg:custom", receive);
  return {
    request(header, buffers = []) {
      if (buffers.reduce((sum, buffer) => sum + buffer.byteLength, 0) > MAX_SENT) {
        const [what, method] =
          header.op === "load_ground_truth"
            ? ["file", "load_ground_truth"]
            : ["image", "load_image"];
        const instead =
          header.op === "latex"
            ? "write the tables in Python with widget.session.latex()"
            : `load a larger ${what} in Python with widget.session.${method}()`;
        return Promise.reject(
          new Error(`a notebook takes an upload up to 10 MiB; ${instead}`),
        );
      }
      const id = `${own}:${++last}`;
      return new Promise<Reply>((resolve) => {
        waiting.set(id, resolve);
        model.send({ ...header, id }, undefined, [...buffers]);
      });
    },
    sent: (id) => String(id).startsWith(`${own}:`),
    close: () => model.off("msg:custom", receive),
  };
}

/**
 * Show a view of a notebook widget.
 *
 * @param widget - The widget's model and the element of this view.
 * @returns What removes the view again.
 */
function render({ model, el }: { model: Model; el: HTMLElement }): () => void {
  const box = document.createElement("div");
  box.style.height = HEIGHT;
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
