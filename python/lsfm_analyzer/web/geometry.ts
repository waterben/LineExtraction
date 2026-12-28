/** The geometry of lines, which are rows of six numbers. */

/** The squared distance of a point to the line that begins at `from`. */
export function distanceSquared(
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
export function sameRow(first: Float64Array, second: Float64Array, line: number): boolean {
  const row = first.subarray(6 * line, 6 * line + 6);
  return row.every((value, index) => Object.is(value, second[6 * line + index]));
}

/** Whether two lists hold the same numbers. */
export function sameNumbers(first: ArrayLike<number>, second: ArrayLike<number>): boolean {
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
export function nearestLine(lines: Float64Array, x: number, y: number, reach: number): number {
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
