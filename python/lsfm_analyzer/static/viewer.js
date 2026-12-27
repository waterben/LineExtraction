/**
 * The front end of the web Line Analyzer: one view on one session, which it
 * reaches through a transport.
 *
 * `mount(element, transport)` builds the page inside a shadow root of the
 * element. The default export is what a notebook widget renders. Importing the
 * module only registers the element `<lsfm-analyzer>`, where there is a
 * registry to take it.
 */
/** The preprocessing values, and the step of each one's control. */
const PREPROCESSING = { scale: 0.1, noise: 1, blur: 0.5 };
/** The sideways offsets of a line's profile, in pixels. */
const OFFSETS = [-5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 5];
/** How near to a line a click has to be to select it, in screen pixels. */
const PICK_DISTANCE = 6;
/** The height of a row of the line table, in CSS pixels, as the styles set it. */
const ROW_HEIGHT = 20;
/**
 * Talk to the analyzer's server.
 *
 * @param url - The server's WebSocket, `ws://127.0.0.1:PORT/ws?token=...`.
 */
export function webSocketTransport(url) {
    const socket = new WebSocket(url);
    socket.binaryType = "arraybuffer";
    const waiting = new Map();
    let lastId = 0;
    let arriving = null;
    let reason = "the connection to the server is closed";
    const closed = () => new Error(`${reason}; reload the page`);
    const opened = new Promise((resolve, reject) => {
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
    opened.catch(() => { }); // each request reports it
    socket.onmessage = (event) => {
        if (typeof event.data === "string") {
            arriving = { header: JSON.parse(event.data), buffers: [] };
        }
        else {
            arriving?.buffers.push(event.data);
        }
        if (arriving === null) {
            return;
        }
        if (arriving.buffers.length === arriving.header.arrays.length) {
            const id = arriving.header.id;
            waiting.get(id)?.resolve(arriving);
            waiting.delete(id);
            arriving = null;
        }
    };
    return {
        close: () => socket.close(),
        async request(header, buffers = []) {
            // requests wait here in the order of the calls, and are sent in it
            await opened;
            if (socket.readyState !== WebSocket.OPEN) {
                throw closed();
            }
            const id = ++lastId;
            const answered = new Promise((resolve, reject) => {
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
layout(location = 0) in vec4 ends;
void main() {
  vec2 a = (ends.xy + 0.5) * view.x + view.yz;
  vec2 b = (ends.zw + 0.5) * view.x + view.yz;
  float size = length(b - a);
  vec2 along = size > 0.0 ? (b - a) / size : vec2(1.0, 0.0);
  vec2 across = vec2(-along.y, along.x);
  vec2 p = (gl_VertexID >> 1) == 0 ? a - along * halfWidth : b + along * halfWidth;
  p += across * ((gl_VertexID & 1) == 0 ? -halfWidth : halfWidth);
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
/** The canvas: an image and the lines over it, with zoom and pan. */
class Canvas {
    element;
    gl;
    imageProgram;
    lineProgram;
    texture;
    segments;
    lineLayout;
    noLayout;
    view = { scale: 1, left: 0, top: 0 };
    /** Whether the image is fitted and follows the canvas's size. */
    fitted = true;
    /** Whether the next image is another one, to be fitted. */
    another = false;
    width = 0;
    height = 0;
    colored = false;
    count = 0;
    scheduled = false;
    selected = -1;
    image = null;
    markLayout;
    /** Called with the image position of a click and the reach of a click. */
    clicked = () => { };
    /** Called with the pixel under the pointer, null where there is none. */
    hovered = () => { };
    constructor(element) {
        this.element = element;
        const gl = element.getContext("webgl2", { antialias: true });
        if (gl === null) {
            throw new Error("this browser offers no WebGL2");
        }
        this.gl = gl;
        this.imageProgram = this.program(IMAGE_VERTEX, IMAGE_FRAGMENT);
        this.lineProgram = this.program(LINE_VERTEX, LINE_FRAGMENT);
        this.texture = gl.createTexture();
        this.segments = gl.createBuffer();
        this.noLayout = gl.createVertexArray();
        this.lineLayout = gl.createVertexArray();
        gl.bindVertexArray(this.lineLayout);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 0);
        gl.vertexAttribDivisor(0, 1);
        // the selected line once more, on top: one instance from its place
        this.markLayout = gl.createVertexArray();
        gl.bindVertexArray(this.markLayout);
        gl.enableVertexAttribArray(0);
        gl.vertexAttribDivisor(0, 1);
        new ResizeObserver(() => this.resize()).observe(element);
        this.listen();
    }
    program(vertex, fragment) {
        const gl = this.gl;
        const program = gl.createProgram();
        for (const [type, source] of [
            [gl.VERTEX_SHADER, vertex],
            [gl.FRAGMENT_SHADER, fragment],
        ]) {
            const shader = gl.createShader(type);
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
    setImage(image, name) {
        this.element.dataset.shown = name;
        if (image === this.image) {
            return; // it is there already
        }
        this.image = image;
        const gl = this.gl;
        let { pixels, width, height } = image;
        // a texture has a largest size, so a larger image is shown thinned out
        const limit = gl.getParameter(gl.MAX_TEXTURE_SIZE);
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
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.R8, Math.ceil(width / step), Math.ceil(height / step), 0, gl.RED, gl.UNSIGNED_BYTE, pixels);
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
    /** Give the graphics context back, of which a browser has only so many. */
    dispose() {
        this.gl.getExtension("WEBGL_lose_context")?.loseContext();
    }
    /** Fit the next image shown, whatever its size. */
    loaded() {
        this.another = true;
    }
    /**
     * Show other lines.
     *
     * @param ends - x1, y1, x2, y2 of each line.
     */
    setLines(ends) {
        const gl = this.gl;
        gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
        gl.bufferData(gl.ARRAY_BUFFER, ends, gl.STATIC_DRAW);
        this.count = ends.length / 4;
        this.select(-1);
    }
    /** Mark a line, or none with -1. */
    select(line) {
        this.selected = line;
        this.element.dataset.selected = String(line);
        this.redraw();
    }
    /** Pan to an image position if it lies outside the canvas. */
    reveal(x, y) {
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
    fit() {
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
    setView(view) {
        this.view = view;
        this.element.dataset.view = `${view.scale},${view.left},${view.top}`;
        this.redraw();
    }
    resize() {
        const ratio = window.devicePixelRatio;
        this.element.width = Math.round(this.element.clientWidth * ratio);
        this.element.height = Math.round(this.element.clientHeight * ratio);
        if (this.fitted) {
            this.fit();
        }
        this.draw(); // a canvas of a new size is blank
    }
    listen() {
        const element = this.element;
        const at = (event) => {
            const box = element.getBoundingClientRect();
            return [event.clientX - box.left, event.clientY - box.top];
        };
        element.addEventListener("wheel", (event) => {
            event.preventDefault();
            if (this.width === 0) {
                return;
            }
            const [x, y] = at(event);
            const { scale, left, top } = this.view;
            const unit = event.deltaMode === WheelEvent.DOM_DELTA_LINE ? 30 : 1;
            const smallest = Math.min(element.clientWidth / this.width, element.clientHeight / this.height, 1);
            const next = Math.min(MAX_SCALE, Math.max(smallest / 4, scale * Math.exp(-event.deltaY * unit * 0.0015)));
            this.fitted = false;
            this.setView({
                scale: next,
                left: x - ((x - left) * next) / scale,
                top: y - ((y - top) * next) / scale,
            });
        }, { passive: false });
        // a press that moves pans
        let press = null;
        element.addEventListener("pointerdown", (event) => {
            if (event.button !== 0) {
                return;
            }
            element.setPointerCapture(event.pointerId);
            const [x, y] = at(event);
            press = { x, y, panned: [x, y], moved: false };
        });
        const hover = (x, y) => {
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
            if (press === null) {
                return;
            }
            press.moved ||= Math.hypot(x - press.x, y - press.y) > 3;
            if (press.moved) {
                this.fitted = false;
                const { scale, left, top } = this.view;
                const [fromX, fromY] = press.panned;
                press.panned = [x, y];
                this.setView({ scale, left: left + x - fromX, top: top + y - fromY });
            }
        });
        element.addEventListener("pointerup", (event) => {
            if (press !== null && !press.moved) {
                const [x, y] = at(event);
                const { scale, left, top } = this.view;
                // pixel (x, y) has its middle half a pixel right of and below its corner
                this.clicked((x - left) / scale - 0.5, (y - top) / scale - 0.5, PICK_DISTANCE / scale);
            }
            press = null;
        });
        element.addEventListener("pointercancel", () => {
            press = null;
        });
    }
    /** Draw once before the next frame, however often this is called. */
    redraw() {
        if (!this.scheduled) {
            this.scheduled = true;
            requestAnimationFrame(() => {
                if (this.scheduled) {
                    this.draw();
                }
            });
        }
    }
    /** Draw now. */
    draw() {
        this.scheduled = false;
        const gl = this.gl;
        const ratio = window.devicePixelRatio;
        const { width, height } = this.element;
        const scale = this.view.scale * ratio;
        const left = this.view.left * ratio;
        const top = this.view.top * ratio;
        gl.viewport(0, 0, width, height);
        gl.clearColor(0.13, 0.13, 0.13, 1);
        gl.clear(gl.COLOR_BUFFER_BIT);
        if (this.width === 0) {
            return;
        }
        const uniform = (program, name) => gl.getUniformLocation(program, name);
        gl.useProgram(this.imageProgram);
        gl.bindVertexArray(this.noLayout);
        gl.bindTexture(gl.TEXTURE_2D, this.texture);
        gl.uniform4f(uniform(this.imageProgram, "rect"), left, top, this.width * scale, this.height * scale);
        gl.uniform2f(uniform(this.imageProgram, "canvas"), width, height);
        gl.uniform1i(uniform(this.imageProgram, "colored"), this.colored ? 1 : 0);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
        if (this.count > 0) {
            gl.useProgram(this.lineProgram);
            gl.bindVertexArray(this.lineLayout);
            gl.uniform3f(uniform(this.lineProgram, "view"), scale, left, top);
            gl.uniform2f(uniform(this.lineProgram, "canvas"), width, height);
            gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 0.75 * ratio);
            gl.uniform4f(uniform(this.lineProgram, "ink"), 1, 0.69, 0, 1);
            gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, this.count);
            if (this.selected >= 0) {
                gl.bindVertexArray(this.markLayout);
                gl.bindBuffer(gl.ARRAY_BUFFER, this.segments);
                gl.vertexAttribPointer(0, 4, gl.FLOAT, false, 16, 16 * this.selected);
                gl.uniform1f(uniform(this.lineProgram, "halfWidth"), 2 * ratio);
                gl.uniform4f(uniform(this.lineProgram, "ink"), 1, 0, 1, 1);
                gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, 1);
            }
        }
    }
}
/** The line table, which has elements only for the rows in view. */
class Table {
    element;
    lines = new Float64Array();
    selected = -1;
    rows = [];
    space;
    /** Called with the line of a clicked row. */
    clicked = () => { };
    constructor(element) {
        this.element = element;
        this.space = document.createElement("div");
        this.space.className = "space";
        element.append(this.space);
        element.addEventListener("scroll", () => this.render());
        element.addEventListener("click", (event) => {
            const row = event.target.closest("[data-line]");
            if (row !== null) {
                this.clicked(Number(row.dataset.line));
            }
        });
        new ResizeObserver(() => this.render()).observe(element);
    }
    /** Show other lines: rows of x1, y1, x2, y2 and a normal. */
    setLines(lines) {
        this.lines = lines;
        this.selected = -1;
        this.space.style.height = `${(lines.length / 6) * ROW_HEIGHT}px`;
        this.render();
    }
    /** Mark a line's row, or none with -1. */
    select(line) {
        this.selected = line;
        this.render();
    }
    /** Scroll so that a line's row is in view. */
    reveal(line) {
        const top = line * ROW_HEIGHT;
        const { scrollTop, clientHeight } = this.element;
        if (top < scrollTop || top + ROW_HEIGHT > scrollTop + clientHeight) {
            this.element.scrollTop = top - (clientHeight - ROW_HEIGHT) / 2;
        }
        this.render();
    }
    render() {
        const { scrollTop, clientHeight } = this.element;
        const count = this.lines.length / 6;
        const first = Math.max(0, Math.floor(scrollTop / ROW_HEIGHT) - 2);
        const end = Math.min(count, Math.ceil((scrollTop + clientHeight) / ROW_HEIGHT) + 2);
        const needed = Math.max(0, end - first);
        while (this.rows.length > needed) {
            this.rows.pop().remove();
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
/**
 * Draw the profile of a line: the mean over the offsets and, around it, the
 * deviation. An offset without a value, which is NaN, leaves a gap.
 */
function drawProfile(element, mean, deviation) {
    const ratio = window.devicePixelRatio;
    const width = element.clientWidth;
    const height = element.clientHeight;
    element.width = Math.round(width * ratio);
    element.height = Math.round(height * ratio);
    const context = element.getContext("2d");
    context.scale(ratio, ratio);
    if (mean.length === 0) {
        return;
    }
    let lowest = Infinity;
    let highest = -Infinity;
    mean.forEach((value, index) => {
        if (Number.isFinite(value)) {
            lowest = Math.min(lowest, value - deviation[index]);
            highest = Math.max(highest, value + deviation[index]);
        }
    });
    if (lowest > highest) {
        return;
    }
    const range = highest - lowest || 1;
    const left = 48;
    const bottom = height - 18;
    const x = (index) => left + (index * (width - left - 8)) / (mean.length - 1);
    const y = (value) => bottom - ((value - lowest) * (bottom - 8)) / range;
    context.strokeStyle = "#ccc";
    context.strokeRect(left, 8, width - left - 8, bottom - 8);
    context.beginPath();
    context.moveTo(x((mean.length - 1) / 2), 8);
    context.lineTo(x((mean.length - 1) / 2), bottom);
    context.stroke();
    context.fillStyle = "#555";
    context.font = "11px system-ui, sans-serif";
    context.textAlign = "right";
    // three digits, written without an exponent where the number is short
    const label = (value) => String(Number(value.toPrecision(3)));
    context.fillText(label(highest), left - 4, 16);
    context.fillText(label(lowest), left - 4, bottom);
    context.textAlign = "center";
    for (const index of [0, (mean.length - 1) / 2, mean.length - 1]) {
        context.fillText(String(OFFSETS[index]), x(index), height - 4);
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
    context.strokeStyle = "#0066cc";
    context.lineWidth = 2;
    context.beginPath();
    let drawing = false;
    mean.forEach((value, index) => {
        if (Number.isFinite(value)) {
            context[drawing ? "lineTo" : "moveTo"](x(index), y(value));
        }
        drawing = Number.isFinite(value);
    });
    context.stroke();
}
/** The line nearest to an image position, or -1 if none is within reach. */
function nearestLine(lines, x, y, reach) {
    let best = -1;
    let squared = reach * reach;
    for (let from = 0; from < lines.length; from += 6) {
        const startX = lines[from];
        const startY = lines[from + 1];
        const alongX = lines[from + 2] - startX;
        const alongY = lines[from + 3] - startY;
        const size = alongX * alongX + alongY * alongY;
        const share = size > 0
            ? Math.min(1, Math.max(0, ((x - startX) * alongX + (y - startY) * alongY) / size))
            : 0;
        const awayX = startX + share * alongX - x;
        const awayY = startY + share * alongY - y;
        const away = awayX * awayX + awayY * awayY;
        if (away <= squared) {
            best = from / 6;
            squared = away;
        }
    }
    return best;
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
  figcaption { padding: 0 8px; line-height: 20px; border-bottom: 1px solid #ddd; }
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
      <figcaption data-testid="caption">Select a line to see its profile.</figcaption>
      <canvas data-testid="profile"></canvas>
    </figure>
  </div>
  <div class="controls">
    <input type="file" accept="image/*" aria-label="Image" data-testid="file">
    <button type="button" data-testid="detect">Detect</button>
    <div data-testid="status" data-busy="false" data-generation="0">
      Choose an image or drop one here.
    </div>
    <div class="error" role="alert" data-testid="error"></div>
    <label>shown <select data-testid="layer"></select></label>
    <div class="pointer" data-testid="pointer"></div>
    <fieldset data-testid="preprocessing"><legend>Preprocessing</legend></fieldset>
    <fieldset>
      <legend>Detector</legend>
      <label>detector <select data-testid="detector"></select></label>
      <label>preset <select data-testid="preset"></select></label>
      <fieldset class="plain" data-testid="parameters"></fieldset>
    </fieldset>
  </div>
</div>
`;
/** One analyzer: the elements and what is known of the session. */
class Viewer {
    root;
    transport;
    listener;
    canvas;
    status;
    button;
    error;
    hasImage = false;
    /** Whether the shown image is no longer the prepared one. */
    imageStale = false;
    /** Whether the lines shown may not be those of the latest settings. */
    wanted = false;
    detecting = false;
    /** Pictures that are being fetched to be shown. */
    fetching = 0;
    /** Changes of the detector that are not answered yet. */
    switching = 0;
    /** Whether the next detection that succeeds outdates the error shown. */
    errorPasses = false;
    /** Changes of the session that are not answered yet. */
    pending = 0;
    generation = 0;
    parameters = [];
    preprocessing = { scale: 1, noise: 0, blur: 0 };
    /** The names the parameter controls were built for. */
    built = "";
    detector;
    preset;
    layer;
    table;
    pointer;
    profile;
    lines = new Float64Array();
    selected = -1;
    /** Whether a person has selected a line among the lines that are shown. */
    picked = false;
    /** What a person wants to see: "image" or a layer's name. */
    shown = "image";
    /** What the canvas shows, "" while that is out of date. */
    drawn = "";
    /** Whether the session holds the lines of the last detection. */
    detected = false;
    prepared = null;
    hover = null;
    reading = false;
    /** Counts the profiles asked for, so that a late answer is dropped. */
    profiles = 0;
    constructor(root, transport, listener) {
        this.root = root;
        this.transport = transport;
        this.listener = listener;
        this.canvas = new Canvas(this.find("canvas"));
        this.status = this.find("status");
        this.button = this.find("detect");
        this.error = this.find("error");
        this.detector = this.find("detector");
        this.preset = this.find("preset");
        this.layer = this.find("layer");
        this.pointer = this.find("pointer");
        this.profile = this.find("profile");
        this.table = new Table(this.find("table"));
        this.layer.addEventListener("change", () => {
            this.shown = this.layer.value;
            void this.showPicture();
        });
        this.table.clicked = (line) => this.select(line, "table");
        this.canvas.clicked = (x, y, reach) => {
            this.select(nearestLine(this.lines, x, y, reach), "image");
        };
        this.canvas.hovered = (pixel) => {
            this.hover = pixel;
            void this.readPointer();
        };
        this.detector.addEventListener("change", () => void this.setDetector());
        this.preset.addEventListener("change", () => void this.applyPreset());
        this.button.addEventListener("click", () => {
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
        const file = this.find("file");
        file.addEventListener("change", () => {
            const chosen = file.files?.[0];
            if (chosen !== undefined) {
                void this.load(chosen);
            }
            file.value = ""; // the same file can be chosen again
        });
        const app = root.querySelector(".app");
        app.addEventListener("dragover", (event) => event.preventDefault());
        app.addEventListener("drop", (event) => {
            event.preventDefault();
            const dropped = event.dataTransfer?.files[0];
            if (dropped !== undefined) {
                void this.load(dropped);
            }
        });
        void this.read(true);
    }
    /**
     * Read what a session offers and what it is set to, and the image it holds if
     * it holds one.
     *
     * @param detects - Whether to detect then, or to show the session's lines.
     */
    async read(detects) {
        const requests = async () => {
            const [detector, preprocessing, parameters, layers, picture, found] = await Promise.all([
                this.ask({ op: "detector" }),
                this.ask({ op: "preprocessing" }),
                this.ask({ op: "parameters" }),
                this.ask({ op: "layers" }),
                // refused where no image is loaded, which is no error here
                this.transport.request({ op: "prepared_image" }),
                detects ? null : this.ask({ op: "lines" }),
            ]);
            if (picture.header.status === "ok") {
                this.hasImage = true;
                this.prepared = grayOf(picture, 0);
                this.imageStale = false;
                this.drawn = "";
            }
            this.offer(layers.header.layers);
            const names = detector.header.detectors;
            this.detector.replaceChildren(...names.map((name) => new Option(name)));
            this.detector.value = String(detector.header.detector);
            const presets = detector.header.presets;
            this.preset.replaceChildren(new Option("choose a preset", ""), ...presets.map((name) => new Option(name)));
            this.preprocessing = preprocessing.header.preprocessing;
            this.parameters = parameters.header.parameters;
            if (found !== null && this.hasImage) {
                this.showFound(found);
            }
        };
        await this.change(requests, detects);
    }
    /** Show the lines the session holds, of an answer to `lines`. */
    showFound(found) {
        this.detected = found.header.lines !== null;
        // a layer is fetched once nothing is unanswered
        if (this.shown === "image" || !this.detected) {
            this.canvas.setImage(this.prepared, "image");
            this.drawn = "image";
        }
        this.showLines(this.detected ? new Float64Array(found.buffers[0]) : new Float64Array());
        this.showCount(this.detected ? "" : "No lines yet.");
        if (this.detected) {
            this.listener.detected?.(this.lines.length / 6);
        }
    }
    reload() {
        void this.read(true);
    }
    sync() {
        void this.read(false);
    }
    /** Mark a line for the host, which is not told of it. */
    choose(line) {
        const known = Number.isInteger(line) && line >= 0 && line < this.lines.length / 6;
        // another line that the host names replaces what a person has selected
        if (line >= 0 && line !== this.selected) {
            this.picked = false;
        }
        if ((known ? line : -1) !== this.selected) {
            this.mark(known ? line : -1, "host");
        }
    }
    dispose() {
        this.listener = {};
        this.canvas.dispose();
    }
    async setDetector() {
        const name = this.detector.value;
        this.preset.value = "";
        // the controls are the old detector's until the new one has answered
        this.switching += 1;
        this.holdControls();
        await this.change(async () => {
            try {
                const [, parameters, layers] = await Promise.all([
                    this.ask({ op: "set_detector", detector: name }),
                    this.ask({ op: "parameters" }),
                    this.ask({ op: "layers" }),
                ]);
                this.offer(layers.header.layers);
                this.parameters = parameters.header.parameters;
            }
            finally {
                this.switching -= 1;
                if (this.switching === 0) {
                    this.showValues();
                }
                this.holdControls();
            }
        });
    }
    /** Disable what sets the detector's values while the detector changes. */
    holdControls() {
        const held = this.switching > 0;
        this.preset.disabled = held;
        this.find("parameters").disabled = held;
    }
    /** Offer the image and the detector's layers to be shown. */
    offer(layers) {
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
    async applyPreset() {
        const preset = this.preset.value;
        if (preset === "") {
            return;
        }
        await this.change(async () => {
            try {
                const reply = await this.ask({ op: "apply_preset", preset });
                this.parameters = reply.header.parameters;
            }
            catch (error) {
                this.preset.value = "";
                throw error;
            }
        });
    }
    async setParameter(name, value) {
        this.preset.value = "";
        await this.change(async () => {
            try {
                const reply = await this.ask({ op: "set_parameters", values: { [name]: value } });
                this.parameters = reply.header.parameters;
            }
            catch (error) {
                // the control has to show the value that is still in use
                const reply = await this.ask({ op: "parameters" });
                this.parameters = reply.header.parameters;
                throw error;
            }
        });
    }
    async setPreprocessing(name, value) {
        await this.change(async () => {
            try {
                const reply = await this.ask({ op: "set_preprocessing", [name]: value });
                this.preprocessing = reply.header.preprocessing;
                this.imageStale = true;
                this.drawn = "";
            }
            catch (error) {
                const reply = await this.ask({ op: "preprocessing" });
                this.preprocessing = reply.header.preprocessing;
                throw error;
            }
        });
    }
    /** Let the controls show the values the session last stated. */
    showValues() {
        for (const name of Object.keys(PREPROCESSING)) {
            show(this.find(name), this.preprocessing[name]);
        }
        const names = this.parameters.map((p) => `${p.name} ${p.type}`).join();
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
                input.parentElement.title = description;
            }
        }
        for (const { name, value } of this.parameters) {
            show(this.find(`param-${name}`), value);
        }
    }
    find(name) {
        return this.root.querySelector(`[data-testid="${name}"]`);
    }
    /** Send a request; a refused one throws the core's message. */
    async ask(header, buffers) {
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
    report(error, passes) {
        this.error.textContent = error instanceof Error ? error.message : String(error);
        this.errorPasses = passes;
    }
    async load(file) {
        await this.change(async () => {
            await this.ask({ op: "load_image" }, [await file.arrayBuffer()]);
            this.hasImage = true;
            this.canvas.loaded();
            this.imageStale = true;
            this.drawn = "";
        });
    }
    /**
     * Change the session, then detect with what has become of it.
     *
     * @param requests - Sends the change and reads its answers.
     * @param detects - Whether a detection follows; not where nothing changed.
     */
    async change(requests, detects = true) {
        this.error.textContent = "";
        this.pending += 1;
        this.showBusy();
        try {
            await requests();
            this.wanted ||= detects;
        }
        catch (error) {
            this.report(error, false);
        }
        finally {
            this.pending -= 1;
            if (this.pending === 0) {
                this.showValues();
            }
            void this.detectWhenDue();
        }
    }
    /** Detect, unless a detection or a change is unanswered: they call again. */
    async detectWhenDue() {
        if (!this.detecting && this.pending === 0 && this.wanted) {
            this.wanted = false;
            if (this.hasImage) {
                this.detecting = true;
                this.showBusy();
                try {
                    await this.detect();
                }
                catch (error) {
                    this.report(error, true);
                }
                this.detecting = false;
                void this.detectWhenDue();
                return;
            }
        }
        this.showBusy();
        void this.showPicture();
    }
    busy() {
        return this.detecting || this.pending > 0 || this.wanted;
    }
    showBusy() {
        this.status.dataset.busy = String(this.busy() || this.fetching > 0);
        this.button.textContent = this.detecting ? "Detecting..." : "Detect";
    }
    /** Detect once and draw the lines together with the image they belong to. */
    async detect() {
        const started = performance.now();
        const name = this.shown;
        const layers = name === "image" ? [] : [name];
        const picture = name === "image" && this.imageStale ? this.preparedImage() : null;
        const [image, detection] = await Promise.allSettled([
            picture,
            this.ask({ op: "detect", layers }),
        ]);
        this.detected = detection.status === "fulfilled";
        if (this.detected && this.errorPasses) {
            this.error.textContent = "";
        }
        const lines = detection.status === "fulfilled"
            ? new Float64Array(detection.value.buffers[0])
            : new Float64Array();
        if (detection.status === "fulfilled" && name !== "image") {
            this.canvas.setImage(grayOf(detection.value, 1), name);
            this.drawn = name;
        }
        else if (name === "image" && image.status === "fulfilled" && this.prepared) {
            this.canvas.setImage(this.prepared, name);
            this.drawn = name;
        }
        else {
            this.drawn = "";
        }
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
    showLines(lines) {
        const same = lines.length === this.lines.length &&
            lines.every((value, index) => Object.is(value, this.lines[index]));
        const stale = this.picked && !same;
        this.picked &&= same;
        const dropped = this.selected >= 0 || stale;
        this.lines = lines;
        this.canvas.setLines(endsOf(lines));
        this.table.setLines(lines);
        this.selected = -1;
        if (dropped) {
            this.listener.dropped?.(stale);
        }
        void this.showProfile();
        void this.readPointer();
        this.canvas.draw();
    }
    /**
     * State how many lines there are, or why there are none.
     *
     * @param note - What follows the count, or what stands in its place.
     */
    showCount(note) {
        const count = this.lines.length / 6;
        this.status.textContent = this.detected ? `${count} lines${note}` : note;
        if (this.detected) {
            this.status.dataset.count = String(count);
        }
        else {
            delete this.status.dataset.count;
        }
        this.status.dataset.generation = String(++this.generation);
    }
    /** Fetch the image a detection reads. */
    async preparedImage() {
        this.imageStale = false; // a change from now on makes it stale again
        try {
            this.prepared = grayOf(await this.ask({ op: "prepared_image" }), 0);
        }
        catch (error) {
            this.imageStale = true;
            throw error;
        }
    }
    /**
     * Bring the canvas to what a person wants to see. While a change or a
     * detection is unanswered, the detection that follows does it.
     */
    async showPicture() {
        // without lines the session has no layer to give
        const name = this.detected ? this.shown : "image";
        if (!this.hasImage || this.busy() || this.drawn === name) {
            return;
        }
        this.fetching += 1;
        this.showBusy();
        try {
            let image;
            if (name === "image") {
                if (this.imageStale) {
                    await this.preparedImage();
                }
                image = this.prepared;
            }
            else {
                image = grayOf(await this.ask({ op: "layer_image", layer: name }), 0);
            }
            if (name !== (this.detected ? this.shown : "image")) {
                return; // another one was chosen meanwhile
            }
            this.canvas.setImage(image, name);
            this.drawn = name;
            this.canvas.draw();
            void this.showProfile();
            void this.readPointer();
        }
        catch (error) {
            if (!this.busy()) {
                this.report(error, true);
            }
        }
        finally {
            this.fetching -= 1;
            this.showBusy();
        }
    }
    /** Select a line, or none with -1, as a person did in image or table. */
    select(line, where) {
        this.picked = line >= 0;
        this.mark(line, where);
        const values = line < 0 ? [] : this.lines.subarray(6 * line, 6 * line + 6);
        this.listener.selected?.(line, Array.from(values));
    }
    /** Mark a line everywhere and bring it into view where it was not chosen. */
    mark(line, where) {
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
        void this.showProfile();
    }
    /** Draw the profile of the selected line across what the canvas shows. */
    async showProfile() {
        const asked = ++this.profiles;
        const line = this.selected;
        const layer = this.drawn;
        if (line < 0 || layer === "") {
            this.clearProfile();
            return;
        }
        const header = { op: "profile", line, offsets: OFFSETS };
        if (layer !== "image") {
            header.layer = layer;
        }
        try {
            const reply = await this.ask(header);
            if (asked !== this.profiles) {
                return;
            }
            const mean = new Float64Array(reply.buffers[0]);
            drawProfile(this.profile, mean, new Float64Array(reply.buffers[1]));
            this.find("caption").textContent = `Line ${line} across ${layer}: mean and deviation`;
            this.profile.dataset.line = String(line);
            this.profile.dataset.layer = layer;
            this.profile.dataset.mean = mean.join();
        }
        catch (error) {
            if (asked !== this.profiles) {
                return;
            }
            this.clearProfile(); // what is drawn belongs to another choice
            // a change that is under way has dropped the lines in the session
            if (!this.busy()) {
                this.report(error, true);
            }
        }
    }
    clearProfile() {
        this.find("caption").textContent = "Select a line to see its profile.";
        delete this.profile.dataset.line;
        delete this.profile.dataset.layer;
        delete this.profile.dataset.mean;
        drawProfile(this.profile, new Float64Array(), new Float64Array());
    }
    /**
     * State the pixel under the pointer and its value. A layer's value is asked
     * for, one at a time: the pointer's last place is asked for next.
     */
    async readPointer() {
        const at = this.hover;
        const name = this.drawn;
        if (at === null || name === "") {
            this.state(null);
            return;
        }
        if (name === "image") {
            const { pixels, width, height } = this.prepared;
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
        let value;
        try {
            const reply = await this.ask({ op: "layer_value", layer: name, ...at });
            value = reply.header.value;
        }
        catch {
            value = undefined; // the layer is gone: a change is under way
        }
        this.reading = false;
        if (this.hover === at && this.drawn === name) {
            this.state(value === undefined ? null : { ...at, name, value });
        }
        else {
            void this.readPointer();
        }
    }
    state(read) {
        this.pointer.textContent =
            read === null ? "" : `x ${read.x}  y ${read.y}  ${read.name} ${read.value}`;
        this.pointer.dataset.value = read === null ? "" : String(read.value);
    }
}
/** The gray image that an answer holds as one of its arrays. */
function grayOf(reply, index) {
    const [height, width] = reply.header.arrays[index].shape;
    return { pixels: new Uint8Array(reply.buffers[index]), width, height };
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
function control(parent, id, label, type, entered) {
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
        }
        else if (type === "text") {
            entered(input.value);
        }
        else if (input.value !== "") {
            entered(Number(input.value));
        }
        else {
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
function show(input, value) {
    const field = input;
    field.dataset.value = String(value);
    if (field.dataset.editing !== undefined) {
        return;
    }
    if (field.type === "checkbox") {
        field.checked = value === true;
    }
    else {
        field.value = String(value);
    }
}
/** The end points of lines, which are rows of x1, y1, x2, y2 and a normal. */
function endsOf(lines) {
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
export function mount(element, transport, listener = {}) {
    const root = element.attachShadow({ mode: "open" });
    root.innerHTML = PAGE;
    let viewer = null;
    try {
        viewer = new Viewer(root, transport, listener);
    }
    catch (error) {
        root.querySelector('[data-testid="error"]').textContent = String(error);
    }
    return {
        reload: () => viewer?.reload(),
        sync: () => viewer?.sync(),
        select: (line) => viewer?.choose(line),
        dispose: () => viewer?.dispose(),
    };
}
/** The height the front end gets where its place gives it none. */
const HEIGHT = "640px";
/** The bytes of a buffer on their own, aligned for any typed array. */
function bytesOf(buffer) {
    if (!ArrayBuffer.isView(buffer)) {
        return buffer;
    }
    const view = new Uint8Array(buffer.buffer, buffer.byteOffset, buffer.byteLength);
    return view.slice().buffer;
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
function widgetTransport(model) {
    const own = Math.random().toString(36).slice(2);
    const waiting = new Map();
    let last = 0;
    const receive = (content, buffers) => {
        const resolve = waiting.get(content.id);
        if (resolve !== undefined) {
            waiting.delete(content.id);
            resolve({ header: content, buffers: buffers.map(bytesOf) });
        }
    };
    model.on("msg:custom", receive);
    return {
        request(header, buffers = []) {
            if (buffers.reduce((sum, buffer) => sum + buffer.byteLength, 0) > MAX_SENT) {
                return Promise.reject(new Error("a notebook takes an upload up to 10 MiB; load a larger image in " +
                    "Python with widget.session.load_image(), then widget.refresh()"));
            }
            const id = `${own}:${++last}`;
            return new Promise((resolve) => {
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
function render({ model, el }) {
    const box = document.createElement("div");
    box.style.height = HEIGHT;
    el.append(box);
    const transport = widgetTransport(model);
    const view = mount(box, transport, {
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
    const select = (line) => {
        model.set("selected", line);
        model.save_changes();
    };
    const follow = () => view.select(Number(model.get("selected")));
    const reload = (content) => {
        if (content.refresh === true) {
            view.reload();
        }
        else if ("changed" in content && !transport.sent(content.changed)) {
            view.sync();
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
function register() {
    class AnalyzerElement extends HTMLElement {
        static observedAttributes = ["url"];
        /** The address the element shows now. */
        #url = null;
        shown = null;
        constructor() {
            super();
            const style = document.createElement("style");
            style.textContent = `:host { display: block; height: ${HEIGHT}; }`;
            this.attachShadow({ mode: "open" }).append(style);
        }
        get url() {
            return this.getAttribute("url");
        }
        set url(value) {
            if (value === null) {
                this.removeAttribute("url");
            }
            else {
                this.setAttribute("url", value);
            }
        }
        connectedCallback() {
            // a `url` set before the element was defined hides the property
            if (Object.prototype.hasOwnProperty.call(this, "url")) {
                const early = this.url;
                delete this.url;
                this.url = early;
            }
            this.update();
        }
        disconnectedCallback() {
            this.update();
        }
        attributeChangedCallback() {
            this.update();
        }
        /** Show the server at the element's address, if it is in a page. */
        update() {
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
            this.shadowRoot.append(box);
            let transport;
            try {
                transport = webSocketTransport(url);
            }
            catch (error) {
                transport = { request: () => Promise.reject(error), close: () => { } };
            }
            const view = mount(box, transport, {
                detected: (count) => this.tell("lsfm-detect", { count }),
                selected: (index, line) => this.tell("lsfm-select", index < 0 ? { index } : { index, line }),
                dropped: () => this.tell("lsfm-select", { index: -1 }),
            });
            this.shown = { box, view, close: () => transport.close() };
        }
        tell(name, detail) {
            this.dispatchEvent(new CustomEvent(name, { detail, bubbles: true, composed: true }));
        }
    }
    customElements.define("lsfm-analyzer", AnalyzerElement);
}
if (typeof customElements !== "undefined" && !customElements.get("lsfm-analyzer")) {
    register();
}
