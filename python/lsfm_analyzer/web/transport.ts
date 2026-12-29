/**
 * What carries requests to a session: the server's WebSocket and a notebook
 * widget's messages.
 */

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
   * Call `changed` whenever something else has changed the session or a pair,
   * where the transport hears of that. The notice's `edited` says that a
   * selected line can be kept, `side` names the picture of a pair and `pair`
   * says that the change lies between the two.
   */
  follow?(changed: (notice: Header) => void): void;
}

/** A transport that holds something to give back. */
export interface ClosableTransport extends Transport {
  /** Give up the connection; requests that are not answered yet stay so. */
  close(): void;
}

/** How an answer describes one of its arrays. */
export interface ArrayInfo {
  name: string;
  dtype: string;
  shape: number[];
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

  const followers: ((notice: Header) => void)[] = [];
  socket.onmessage = (event: MessageEvent<string | ArrayBuffer>) => {
    if (typeof event.data === "string") {
      const header = JSON.parse(event.data) as Header;
      // a server that shares its session tells of what others change
      if (header.changed !== undefined && header.id === undefined) {
        followers.forEach((changed) => changed(header));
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
      followers.push(changed);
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

/** Whether a notice is of the session that requests without a side act on. */
export function ownNotice(notice: Header): boolean {
  return notice.pair !== true && notice.side !== "right";
}

/** The model of a notebook widget, as anywidget hands it to `render`. */
export interface Model {
  get(name: string): unknown;
  set(name: string, value: unknown): void;
  save_changes(): void;
  send(content: unknown, callbacks?: unknown, buffers?: ArrayBuffer[]): void;
  on(name: string, call: (content: Header, buffers: Binary[]) => void): void;
  off(name: string, call: (content: Header, buffers: Binary[]) => void): void;
}

/** A buffer as a notebook hands it over. */
export type Binary = ArrayBuffer | ArrayBufferView;

/** The bytes of a buffer on their own, aligned for any typed array. */
export function bytesOf(buffer: Binary): ArrayBuffer {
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
export function widgetTransport(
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

export function textOf(reply: Reply): string {
  return new TextDecoder().decode(reply.buffers[0]);
}
