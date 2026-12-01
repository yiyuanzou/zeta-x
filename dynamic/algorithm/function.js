// Absolute tolerance for boundary comparisons.
const EPS = 1e-9;

// Scale the comparison tolerance with a distance or cost.
function scaledTolerance(value) {
    return EPS * Math.max(1, Math.abs(value));
}

// Keep paths whose cost equals the upper bound, allowing for rounding.
function exceedsUpperBound(lower, upper) {
    return lower > upper + scaledTolerance(upper);
}

// Return the first index whose value is not less than the query.
function sortedIndex(array, value) {
    let low = 0, high = array.length;
    while (low < high) {
        const mid = (low + high) >>> 1;
        if (array[mid] < value) low = mid + 1;
        else high = mid;
    }
    return low;
}

// Bound paths through this column; offset is 0.5 for centers or 0 for corners.
// Requires deltaX > offset; -1 skips distance calculations when the bound is unchanged.
function calculateScanCostLowerBound(origin, deltaX, ymax, ymin, quadrant, speed, target, offset = 0) {
    const right = quadrant === 0 || quadrant === 3;
    const up = quadrant < 2;
    const targetX = right ? target.x - origin.x : origin.x - target.x;
    const targetY = up ? target.y - origin.y : origin.y - target.y;
    const dx = deltaX - offset;
    const low = ymin - offset, high = ymax - offset;

    // Reflect the target across the scan column when the direct segment falls behind it.
    const mirroredX = targetX >= dx ? targetX : 2 * dx - targetX;
    const intersection = targetY / mirroredX * dx;
    if (intersection >= low && intersection <= high) {
        if (targetX > dx) return -1;
        return Math.sqrt(mirroredX * mirroredX + targetY * targetY) / speed + origin.g;
    }

    // Outside the interval, the shortest route passes through the nearer endpoint.
    const scanY = intersection > high ? high : low;
    const firstLegCost = Math.sqrt(dx * dx + scanY * scanY) / speed;
    const dx2 = mirroredX - dx, dy2 = targetY - scanY;
    return firstLegCost + Math.sqrt(dx2 * dx2 + dy2 * dy2) / speed + origin.g;
}

// Return the ellipse's enclosing rectangle as inclusive cell bounds.
// Pass sqrt(2) as the buffer to include centers of cells touched by the ellipse.
function calculateEllipseBounds(origin, target, distanceBound, width, height, buffer = 0) {
    if (distanceBound < 0) return { xMin: 0, xMax: -1, yMin: 0, yMax: -1 };
    if (!Number.isFinite(distanceBound)) return { xMin: 0, xMax: width - 1, yMin: 0, yMax: height - 1 };

    const length = distanceBound + buffer + scaledTolerance(distanceBound);
    const dx = target.x - origin.x, dy = target.y - origin.y;
    const dxSquared = dx * dx, dySquared = dy * dy;
    const lengthSquared = length * length;
    if (lengthSquared < dxSquared + dySquared) return { xMin: 0, xMax: -1, yMin: 0, yMax: -1 };

    const halfWidth = Math.sqrt(lengthSquared - dySquared) / 2;
    const halfHeight = Math.sqrt(lengthSquared - dxSquared) / 2;
    const cx = (origin.x + target.x) / 2 - 0.5, cy = (origin.y + target.y) / 2 - 0.5;

    // Allow for boundary rounding, then clip to the map.
    return {
        xMin: Math.max(0, Math.ceil(cx - halfWidth - EPS)),
        xMax: Math.min(width - 1, Math.floor(cx + halfWidth + EPS)),
        yMin: Math.max(0, Math.ceil(cy - halfHeight - EPS)),
        yMax: Math.min(height - 1, Math.floor(cy + halfHeight + EPS))
    };
}

// Remove floating-point noise at integer grid boundaries.
function roundNearGridInteger(value) {
    const rounded = Math.round(value);
    return Math.abs(value - rounded) < EPS ? rounded : value;
}

// Euclidean distance between two points given by their coordinates.
function euclidean(x1, y1, x2, y2) {
    const dx = x2 - x1, dy = y2 - y1;
    return Math.sqrt(dx * dx + dy * dy);
}

// Return the greatest common divisor of nonnegative integer offsets.
function greatestCommonDivisor(x, y) {
    while (y) {
        const remainder = x % y;
        x = y;
        y = remainder;
    }
    return x;
}

// Return original nodes from root to target; fromRoot=false keeps target-to-root order.
// Graph.init() resets these nodes' search state.
function pathTo(node, fromRoot = true) {
    const path = [];
    for (let current = node; current; current = current.parent)
        path.push(current);

    return fromRoot ? path.reverse() : path;
}

// Return [] for an invalid query, one node for the same cell, or null to search.
function trivialPath(graph, start, end, speed) {
    const from = graph.cells[Math.floor(start[0])]?.[Math.floor(start[1])];
    const to = graph.cells[Math.floor(end[0])]?.[Math.floor(end[1])];
    if (!from?.weight || !to?.weight) return [];

    const node = from.nodes[0];
    if (!node || node.safeInterval[0] > 0 || node.safeInterval[1] <= 0) return [];
    if (from !== to) {
        // Leaving a cell center takes at least half a cell, even without waiting.
        return node.safeInterval[1] <= 0.5 / speed + EPS ? [] : null;
    }

    node.g = node.gLow = node.h = node.f = 0;
    node.closed = true;
    return [node];
}

module.exports = { EPS, scaledTolerance, exceedsUpperBound, euclidean, sortedIndex, trivialPath, calculateScanCostLowerBound,
    calculateEllipseBounds, roundNearGridInteger, greatestCommonDivisor, pathTo };
