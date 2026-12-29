/**
 * Why a page could not open the server's socket, in words a person can act on.
 * A browser states no reason for a socket it has not opened, so this asks what
 * it knows: Chromium lets a page from another address reach this computer only
 * once its user has allowed it.
 */

const LOOPBACK = new Set(["localhost", "127.0.0.1", "[::1]"]);

/** The names of Chromium's permission, the newer one first. */
const PERMISSIONS = ["loopback-network", "local-network-access"];

/** What the person has answered, or null where the browser asks for nothing. */
async function permission(): Promise<PermissionState | null> {
  for (const name of PERMISSIONS) {
    try {
      const status = await navigator.permissions.query({
        name: name as PermissionName,
      });
      return status.state;
    } catch {
      // a name this browser does not know
    }
  }
  return null;
}

/**
 * Explain a socket to the server at `url` that never opened.
 *
 * @returns The reason, or null for the server's own page, which has nothing to
 *   add to a closed connection.
 */
export async function refusal(url: string): Promise<string | null> {
  const server = new URL(url, location.href);
  if (server.host === location.host) {
    return null;
  }
  if (LOOPBACK.has(server.hostname) && !LOOPBACK.has(location.hostname)) {
    const state = await permission();
    if (state !== null && !window.isSecureContext) {
      return "the browser lets a page from another address reach the server on this computer only over https";
    }
    if (state === "denied") {
      return "the browser blocks this page from reaching this computer; allow its access to this computer in the site's settings";
    }
    if (state === "prompt") {
      return "this page has not been allowed to reach this computer; allow it when the browser asks";
    }
  }
  // the token in the address stays out of every message
  return `the server at ${server.host} did not let this page in; see that it runs and allows the origin ${location.origin}`;
}
