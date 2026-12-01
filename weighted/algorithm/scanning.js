const { EPS, greatestCommonDivisor, roundNearGridInteger } = require("./function");
const { getColumnBit, findNextColumnBit } = require("./graph");

// Find visible corners and center rows using the static obstacle map.
// Search records visible nodes and decides when scanning must pause.
class VisibilityScanner {
    constructor(geometry, stats) {
        this.geometry = geometry;
        this.stats = stats;

        // Swap obstacle masks to reuse the scan rules in all four quadrants.
        this.rightDown = [this.geometry.rightDown, this.geometry.leftDown, this.geometry.leftUp, this.geometry.rightUp];
        this.rightUp = [this.geometry.rightUp, this.geometry.leftUp, this.geometry.leftDown, this.geometry.rightDown];
    }

    // Start all four quadrants using the goal column's visible rows.
    startScanFromGoal(search, origin, first, last) {
        const originY = Math.floor(origin.y);
        for (let quadrant = 0; quadrant < 4; quadrant++) {
            const up = quadrant < 2, edgeY = up ? last : first;
            const top = edgeY === (up ? this.geometry.height - 1 : 0) ? Infinity : 2 * Math.abs(edgeY - originY) + 1;
            this.scanCorners(search, origin, 0.5, top * 0.5, 0, top, 0, quadrant, true);
        }
    }

    // Scan from this corner in the direction that follows the obstacle boundary.
    startScanFromCorner(search, currentNode) {
        const parent = currentNode.parent;
        const dx = parent.x - currentNode.x, dy = parent.y - currentNode.y;
        const slope = dx ? Math.abs(dy / dx) : Infinity;

        // The obstacle side and incoming direction determine the outgoing quadrant.
        const rising = currentNode.blockedX !== currentNode.blockedY;
        const right = dx < 0 || (rising ? dy < 0 : dy > 0);

        let quadrant;
        if (right) quadrant = rising ? 0 : 3;
        else quadrant = rising ? 2 : 1;

        const slopeIsBottom = right === (currentNode.blockedX < 0);
        const bottom = slopeIsBottom ? slope : 0, top = slopeIsBottom ? Infinity : slope;

        this.scanCorners(search, currentNode, 0, top === Infinity ? Infinity : 0, 0, top, bottom, quadrant, true);
    }

    // Scan visible corners for backward search; bit masks skip empty rows.
    // The origin can be a corner or the goal's cell center.
    // Resumed columns already have confirmed center rows.
    scanCorners(search, origin, deltaX, ymax, ymin, top, bottom, quadrant, checkPriority) {
        if (checkPriority && deltaX > 0 && (ymax <= 0 || ymin >= ymax)) return;

        const up = quadrant < 2, stepY = up ? 1 : -1;
        const right = quadrant === 0 || quadrant === 3, stepX = right ? 1 : -1;
        const realX = origin.x + stepX * deltaX;
        const columnX = right ? realX : realX - 1;
        const recordCenters = checkPriority && columnX >= 0 && columnX < this.geometry.width &&
            (search.distanceColumns || columnX === Math.floor(search.forwardStartNode.x));

        if (checkPriority && search.deferScan(origin, deltaX, ymax, ymin, top, bottom, quadrant)) {
            // Confirm deferred center rows now so heuristic requests can use them before corner expansion.
            if (recordCenters)
                this.scanDeferredCenterRows(search, origin, columnX, bottom, top, stepX, stepY);
            return;
        }

        // Corner rows have integer offsets; a center origin shifts them by half a cell.
        const offset = origin.y % 1;
        ymax = roundNearGridInteger(ymax + offset) - offset;
        ymin = roundNearGridInteger(ymin + offset) - offset;

        const corners = this.geometry.isCorner[realX];
        if (!corners) return;

        const rightDown = this.rightDown[quadrant][realX];
        const rightUp = this.rightUp[quadrant][realX];
        const ymaxNext = ymax + top;
        const maxRealY = (corners.length << 5) - 1;
        const yEnd = Math.min(Math.ceil(ymaxNext - offset) + offset, up ? maxRealY - origin.y : origin.y);
        const yStart = Math.ceil(ymin - offset) + offset;

        if (yEnd < yStart) return;
        const realEnd = origin.y + stepY * yEnd;

        const originColumn = deltaX === 0;
        const firstY = originColumn && ymin === 0 ? 1 : yStart;
        const realStart = origin.y + stepY * firstY;
        let wasBlocked = false, scanned = 0;
        for (let realY = findNextColumnBit(realStart, realEnd, up, corners, rightDown, rightUp); Number.isFinite(realY);
            realY = findNextColumnBit(realY + stepY, realEnd, up, corners, rightDown, rightUp)) {
            scanned++;
            const y = Math.abs(realY - origin.y);
            const blocked = getColumnBit(rightDown, realY);

            // In the origin's column, stop when an obstacle blocks the vertical ray.
            if (originColumn && blocked) {
                if (recordCenters) this.recordVisibleCenterRows(search, origin, columnX, bottom, Math.min(top, 2 * (y - 1)), stepY);
                this.stats.scannedNodes += scanned;
                this.scanCorners(search, origin, 1, y - 1, ymin + bottom, y - 1, bottom, quadrant, true);
                return;
            }
            if (y <= ymax && getColumnBit(corners, realY)) search.recordVisibleCorner(origin, realX, realY);
            if (originColumn || y === 0) continue;

            if (blocked) {
                if (!wasBlocked) {
                    if (recordCenters)
                        this.recordVisibleCenterRows(search, origin, columnX, bottom, Math.min(top, (y - 1) / (deltaX + 0.5)), stepY);
                    this.scanCorners(search, origin, deltaX + 1, y - 1, ymin + bottom,
                        (y - 1) / (deltaX + 1), bottom, quadrant, true);
                }
                ymin = y;
            }
            else if (wasBlocked) bottom = ymin / deltaX;
            wasBlocked = blocked;
        }
        this.stats.scannedNodes += scanned;
        if (wasBlocked) bottom = ymin / deltaX;
        if (recordCenters) this.recordVisibleCenterRows(search, origin, columnX, bottom, top, stepY);

        const high = Math.min(ymaxNext, yEnd);
        if (high < ymaxNext) top = high / (deltaX + 1);

        this.scanCorners(search, origin, deltaX + 1, high, ymin + bottom, top, bottom, quadrant, true);
    }

    // Confirm center rows while scanning; distance updates only consume these intervals.
    recordVisibleCenterRows(search, origin, x, low, high, stepY) {
        if (low > high + EPS) return;

        // Convert inclusive boundary slopes to center rows.
        const distanceX = Math.abs(x + 0.5 - origin.x), up = stepY > 0;
        const baseY = origin.y - 0.5, maxRow = this.geometry.height - 1;
        const bottom = up ? low : -high, top = up ? high : -low;
        const rowMin = baseY + bottom * distanceX, rowMax = baseY + top * distanceX;
        let first = Math.max(0, Math.ceil(rowMin - EPS));
        let last = Math.min(maxRow, Math.floor(rowMax + EPS));

        // Upward scans own the horizontal axis.
        if (!up) last = Math.min(last, Math.ceil(baseY) - 1);

        // Only boundary rays can pass through a diagonal gap left by obstacle clipping.
        if (last > first && Math.abs(last - rowMax) <= EPS && this.isDiagonalBlocked(origin, x + 0.5, last + 0.5)) last--;
        if (first <= last && (Math.abs(first - rowMin) <= EPS || Math.abs(first - rowMax) <= EPS) &&
            this.isDiagonalBlocked(origin, x + 0.5, first + 0.5)) first++;
        if (first <= last) search.recordVisibleRows(origin, x, first, last);
    }

    // Find the first and last visible center rows above and below the origin.
    findVisibleRowsInOriginColumn(origin) {
        const x = Math.floor(origin.x), originY = Math.floor(origin.y);
        const blocked = this.geometry.rightUp[x];
        const upBlock = findNextColumnBit(originY + 1, this.geometry.height - 1, true, blocked);
        const downBlock = findNextColumnBit(originY - 1, 0, false, blocked);
        const blockedAbove = Number.isFinite(upBlock), blockedBelow = Number.isFinite(downBlock);
        const low = blockedBelow ? downBlock + 1 : 0;
        const high = blockedAbove ? upBlock - 1 : this.geometry.height - 1;
        this.stats.scannedNodes += high - low + blockedAbove + blockedBelow;
        return [low, high];
    }

    // Check only grid vertices on the segment for two opposite blocked cells.
    isDiagonalBlocked(origin, x, y) {
        const dx = x - origin.x, dy = y - origin.y;
        if (!dx || !dy) return false;

        // Doubled offsets give integer steps for both corners and centers.
        const divisor = greatestCommonDivisor(Math.abs(2 * dx), Math.abs(2 * dy));
        const stepX = dx / divisor, stepY = dy / divisor;
        const center = !Number.isInteger(origin.x);
        // A center-origin ray reaches grid vertices only when both reduced offsets are odd.
        if (center && (!(Math.abs(2 * stepX) & 1) || !(Math.abs(2 * stepY) & 1))) return false;

        const rising = dx * dy > 0;
        const sideA = rising ? this.geometry.leftUp : this.geometry.leftDown;
        const sideB = rising ? this.geometry.rightDown : this.geometry.rightUp;

        // Every other lattice point is a grid vertex; omit the segment endpoints.
        for (let i = center ? 1 : 2; i < divisor; i += 2) {
            const vertexX = origin.x + i * stepX, vertexY = origin.y + i * stepY;
            this.stats.scannedNodes++;
            if (getColumnBit(sideA[vertexX], vertexY) && getColumnBit(sideB[vertexX], vertexY)) return true;
        }
        return false;
    }

    // Clip center rows in a deferred column; corner scanning will resume separately.
    scanDeferredCenterRows(search, origin, x, low, high, stepX, stepY) {
        const up = stepY > 0, originAtCenter = origin.y % 1 !== 0;
        const originRow = up ? Math.floor(origin.y) : Math.ceil(origin.y) - 1;
        const offset = originAtCenter ? 0.5 : 0;
        const nearX = stepX > 0 ? x - origin.x : origin.x - x - 1;
        let lastRow = up ? this.geometry.height - originRow - 1 : originRow;
        if (!originAtCenter && Number.isFinite(high)) lastRow = Math.min(lastRow, Math.ceil(high * (nearX + 1)) + 1);
        if (lastRow < 0) return;

        // Reject irrelevant obstacle runs in row coordinates, before dividing by distance.
        const centerX = nearX + 0.5;
        const minFarY = low * nearX + offset - 1 - EPS * (originAtCenter ? Math.min(1, nearX) : nearX);
        const maxNearY = high * centerX + offset + EPS * (originAtCenter ? 1 : centerX);

        const column = this.geometry.rightUp[x], end = originRow + stepY * lastRow;
        for (let blocked = findNextColumnBit(originRow, end, up, column); Number.isFinite(blocked);) {
            const open = findNextColumnBit(blocked, end, up, column, null, null, true);
            const nearY = (blocked - originRow) * stepY;
            const farY = Number.isFinite(open) ? (open - originRow) * stepY - 1 : lastRow;
            this.stats.scannedNodes += farY - nearY + 1;
            if (nearY > maxNearY) break;

            if (farY >= minFarY) {
                // Emit the visible rows before this obstacle, then advance the lower ray.
                const cutNear = nearY - offset;
                if (cutNear >= 0)
                    this.recordVisibleCenterRows(search, origin, x, low, Math.min(cutNear / centerX, high), stepY);
                if (nearX === 0) return;
                low = Math.max((farY + 1 - offset) / nearX, low);
                if (low > high + EPS) return;
            }
            if (farY === lastRow) break;
            blocked = findNextColumnBit(open + stepY, end, up, column);
        }
        this.recordVisibleCenterRows(search, origin, x, low, high, stepY);
    }
}

// Scan visible cell centers for forward search until it must pause.
// Initial origin columns and ranges selected from SCAN skip the priority check.
// Origin-column scans start with ymax = top = Infinity.
function scanCenters(search, origin, deltaX, ymax, ymin, top, bottom, quadrant, endNode, checkPriority) {
    if (checkPriority && search.deferScan(origin, deltaX, ymax, ymin, top, bottom, quadrant, endNode)) return;

    const originX = Math.floor(origin.x), originY = Math.floor(origin.y);
    const up = quadrant < 2;
    const x = quadrant === 0 || quadrant === 3 ? originX + deltaX : originX - deltaX;
    const bounds = origin.scanBounds;
    if (x < bounds.xMin || x > bounds.xMax) return;
    const columnNodes = search.graph.nodes[x];

    // The path-bound rectangle uses integer cell indices clipped to the map.
    const scanYMin = Math.max(0, up ? bounds.yMin - originY : originY - bounds.yMax);
    let scanYMax = up ? bounds.yMax - originY : originY - bounds.yMin;
    if (scanYMin > scanYMax) return;

    const originColumn = deltaX === 0, recordAxis = quadrant === 0 || quadrant === 2;
    const first = Math.max(originColumn ? 1 : Math.floor(ymin), scanYMin);
    const scanEnd = Math.ceil(ymax + top) - 1;
    const last = Math.min(scanEnd, scanYMax);
    const nearX = deltaX - 0.5, farX = deltaX + 0.5;

    // Include centers on either boundary ray, allowing for rounding.
    let intervalMin = originColumn ? 0 : Math.ceil(bottom * deltaX - EPS);
    const intervalMax = originColumn ? Infinity : Math.floor(top * deltaX + EPS);
    let wasBlocked = !originColumn && scanYMin > ymin;
    if (wasBlocked) ymin = scanYMin;

    let y = first;
    for (; y <= last; y++) {
        const node = columnNodes[up ? originY + y : originY - y];
        if (!search.graph.weights[node.id]) {
            if (originColumn) {
                scanYMax = y - 1;
                y++;  // Include the blocking cell in the scan count.
                break;
            }

            // Split off the visible slopes before the blocked run.
            if (!wasBlocked) {
                const newTop = (y - 0.5) / farX;
                if (newTop > bottom) scanCenters(search, origin, deltaX + 1, y, ymin + bottom, newTop, bottom, quadrant, endNode, true);
            }
            ymin = y + 1;
            wasBlocked = true;
            if (ymin >= ymax) {
                search.stats.scannedNodes += y - first + 1;
                return;
            }
            continue;
        }

        if (wasBlocked) {
            bottom = (ymin - 0.5) / nearX;
            if (intervalMax >= intervalMin) intervalMin = Math.ceil(bottom * deltaX - EPS);
        }

        // Coprime offsets skip intermediate centers; always allow the visible goal.
        const visible = originColumn ? recordAxis : intervalMin <= y && y <= intervalMax && (y !== 0 || recordAxis);
        if (visible && (greatestCommonDivisor(deltaX, y) === 1 || node === endNode))
            search.record(origin, node, deltaX, y, endNode);
        wasBlocked = false;
    }
    search.stats.scannedNodes += y - first;

    // Apply the upper row bound, including in the origin column.
    if (scanYMax < scanEnd) {
        const nextTop = (scanYMax + 0.5) / farX;
        if (!wasBlocked && nextTop > bottom) {
            scanCenters(search, origin, deltaX + 1, scanYMax + 1, ymin + bottom, nextTop, bottom, quadrant, endNode, true);
            if (originColumn) return { ymax: scanYMax + 1, top: nextTop };
        }
        return;
    }

    if (wasBlocked) bottom = (ymin - 0.5) / nearX;
    if (top > bottom)
        scanCenters(search, origin, deltaX + 1, ymax + top, ymin + bottom, top, bottom, quadrant, endNode, true);
}

module.exports = { VisibilityScanner, scanCenters };
