const { EPS } = require("./function");

// Cell-center endpoints have equal residence times along the dominant direction.
function calculateEndpointResidenceTime(pathTime, maxGridDistance) {
    return pathTime / (2 * maxGridDistance);
}

// Pad closed risks by EPS; the nonnegative wait must be less than maxWait.
function calculateEndpointWaitWindow(originMaxWait, targetMaxWait, entryTime, safeStart) {
    const maxWait = Math.min(originMaxWait, targetMaxWait) - EPS;
    const waitTime = Math.max(0, safeStart - entryTime + EPS);
    return { maxWait, waitTime };
}

// Record crossed cells and relative times when generating obstacle trajectories.
function traceGridTransition(x0, y0, x1, y1, pathTime, cells, stats) {
    stats.losChecks++;
    const trace = [];
    const departure = calculateGridTransition(x0, y0, x1, y1, pathTime, cells, stats, true, trace, null);
    return departure === Infinity ? null : trace;
}

// Allow a few machine rounding steps when reconstructing times.
const roundingEPS = 4 * Number.EPSILON;

// Check a visible backward corner-path segment without adding waits.
// Endpoints are cell centers or grid corners.
function hasRiskConflict(origin, target, startTime, pathTime, graph) {
    const width = graph.cells.length, height = graph.height;
    const dx = target.x - origin.x, dy = target.y - origin.y;
    const stepX = Math.sign(dx), stepY = Math.sign(dy);

    // Select the first occupied cell without perturbing the endpoint.
    let x = dx > 0 ? Math.floor(origin.x) : Math.ceil(origin.x) - 1;
    let y = dy > 0 ? Math.floor(origin.y) : Math.ceil(origin.y) - 1;
    const dtX = 1 / Math.abs(dx), dtY = 1 / Math.abs(dy);
    let nextX = dx ? (x + (stepX > 0) - origin.x) / dx : Infinity;
    let nextY = dy ? (y + (stepY > 0) - origin.y) / dy : Infinity;

    // A segment along a grid boundary also occupies the cell on the other side.
    const sideX = dx === 0 && Number.isInteger(origin.x), sideY = dy === 0 && Number.isInteger(origin.y);
    const checkOtherSide = sideX || sideY;

    // Use the same departure rounding allowance in every crossed cell.
    const rounding = roundingEPS * Math.max(1, Math.abs(startTime), pathTime);

    const conflicts = (x, y, startFraction, endFraction) => {
        if (x < 0 || y < 0 || x >= width || y >= height) return false;

        graph.backwardStats.scannedNodes++;
        // Risk-free cells need no entry or exit time calculation.
        const risks = graph.cells[x][y].riskInterval;
        if (!risks.length) return false;

        if (endFraction - startFraction <= EPS) return false;
        const entryTime = startTime + startFraction * pathTime, exitTime = startTime + endFraction * pathTime;

        // Pad closed risks by EPS; entry at the padded end is allowed.
        // Zero-duration spatial touches were excluded above.
        for (let i = 0; i < risks.length; i += 2) {
            // Sorted risks after this cell's exit cannot conflict.
            if (exitTime < risks[i] - EPS) break;
            if (entryTime < risks[i + 1] + EPS - rounding) return true;
        }
        return false;
    };

    // Follow the segment in time order, including horizontal and vertical segments.
    let entryFraction = 0;
    while (true) {
        const exitFraction = Math.min(nextX, nextY, 1);
        if (conflicts(x, y, entryFraction, exitFraction) ||
            checkOtherSide && conflicts(x + sideX, y + sideY, entryFraction, exitFraction)) return true;
        if (exitFraction >= 1 - EPS) return false;

        entryFraction = exitFraction;
        const corner = Math.abs(nextX - nextY) < EPS;
        const crossY = corner || nextY < nextX;
        if (corner || nextX < nextY) { x += stepX; nextX += dtX; }
        if (crossY) { y += stepY; nextY += dtY; }
    }
}

// Traverse a center-to-center segment for a timed trace or temporal evaluation.
// Temporal evaluation skips endpoints already covered by the wait window.
function calculateGridTransition(x0, y0, x1, y1, pathTime, cells, stats,
    checkVisibility, trace, window) {
    const dx = Math.abs(x1 - x0), dy = Math.abs(y1 - y0);
    let x = x0 - 0.5, y = y0 - 0.5;
    const stepX = Math.sign(x1 - x0), stepY = Math.sign(y1 - y0);
    let remaining = 1 + dx + dy;
    const dtX = 1 / dx, dtY = 1 / dy;
    let nextX = 0.5 * dtX, nextY = 0.5 * dtY;

    // Integer arithmetic orders crossings and skips zero-duration corner touches.
    let error = dy - dx;
    const errorX = 2 * dy, errorY = 2 * dx;
    let entryTime = pathTime * Math.min(nextX, nextY, 1);
    let gridCount = 0, blocked = false;
    if (trace) {
        stats.scannedNodes++;
        if (!cells[x][y].weight) return Infinity;
        trace.push({ x, y, entryTime: 0, exitTime: entryTime });
    }

    while (remaining > 1) {
        const crossX = error <= 0;
        if (error === 0 && checkVisibility && !cells[x + stepX][y].weight && !cells[x][y + stepY].weight) {
            blocked = true;
            break;
        }
        if (error >= 0) {
            y += stepY;
            nextY += dtY;
            error -= errorY;
            remaining--;
        }
        if (crossX) {
            x += stepX;
            nextX += dtX;
            error += errorX;
            remaining--;
        }
        if (remaining <= 1 && window) break;

        if (checkVisibility && !cells[x][y].weight) {
            stats.scannedNodes++;
            blocked = true;
            break;
        }
        gridCount++;
        const exitTime = pathTime * Math.min(nextX, nextY, 1);
        if (trace) trace.push({ x, y, entryTime, exitTime });
        else {
            const risks = cells[x][y].riskInterval;
            if (risks.length && !window.updateDeparture(risks, entryTime, exitTime)) {
                blocked = true;
                break;
            }
        }
        entryTime = exitTime;
    }

    // Count each cell once for the visibility and temporal checks performed here.
    if (checkVisibility) stats.scannedNodes += gridCount;
    if (window) stats.sippGrids += gridCount;
    return blocked ? Infinity : window ? window.calculateDeparture() : 0;
}

// Find the earliest feasible arrival below arrivalLimit, or return Infinity.
// If checkVisibility is false, the segment must already be known to be visible.
function calculateArrivalTime(planner, origin, target, pathTime, endpointResidence, arrivalLimit, checkVisibility) {
    planner.stats.temporalDDA++;
    planner.stats.sippGrids += 2;
    const originG = origin.g;
    const { maxWait, waitTime } = calculateEndpointWaitWindow(origin.safeInterval[1] - originG - endpointResidence,
        target.safeInterval[1] - originG - pathTime, originG + pathTime - endpointResidence, target.safeInterval[0]);

    const minDeparture = originG + waitTime;
    const maxDeparture = Math.min(originG + maxWait, arrivalLimit - pathTime);

    // The departure bounds also reject an empty endpoint wait window.
    if (minDeparture >= maxDeparture) return Infinity;
    if (checkVisibility) planner.stats.losChecks++;

    // Adjacent centers have no intermediate cell; endpoint timing already suffices.
    if (pathTime === 2 * endpointResidence) {
        const cells = planner.graph.cells;
        if (checkVisibility && origin.x !== target.x && origin.y !== target.y &&
            !cells[origin.x - 0.5][target.y - 0.5].weight && !cells[target.x - 0.5][origin.y - 0.5].weight)
            return Infinity;
        return minDeparture + pathTime;
    }

    const window = planner.departureWindow;
    window.init(minDeparture, maxDeparture);
    const departure = calculateGridTransition(origin.x, origin.y, target.x, target.y, pathTime, planner.graph.cells, planner.stats,
        checkVisibility, null, window);
    return departure + pathTime;
}

// Track feasible departure time while retaining conflicts that later waits may activate.
class DepartureWindow {
    constructor() {
        this.intervals = [];
    }

    // Reuse the interval buffer for the next transition.
    init(departure, maxDeparture) {
        this.departure = departure;
        this.maxDeparture = maxDeparture;
        this.intervalCount = 0;
        this.earliestPendingStart = Infinity;
    }

    // Apply this cell's risks; return false when departure reaches the limit.
    updateDeparture(risks, entryTime, exitTime) {
        for (let i = 0; i < risks.length; i += 2) {
            const end = risks[i + 1] - entryTime + EPS;
            if (end <= this.departure) continue;

            const start = risks[i] - exitTime - EPS;
            if (start > this.maxDeparture) break;
            if (!this.applyInterval(start, end)) return false;
        }
        return true;
    }

    // Apply a forbidden interval that ends after the current departure.
    applyInterval(start, end) {
        if (start <= this.departure) {
            this.departure = end;
            return end < this.maxDeparture;
        }

        this.intervals[this.intervalCount++] = start;
        this.intervals[this.intervalCount++] = end;
        if (start < this.earliestPendingStart) this.earliestPendingStart = start;
        return true;
    }

    // Recheck retained conflicts only if a wait may have reached one of them.
    calculateDeparture() {
        const intervals = this.intervals;
        while (this.departure >= this.earliestPendingStart) {
            const count = this.intervalCount;
            this.intervalCount = 0;
            this.earliestPendingStart = Infinity;

            for (let i = 0; i < count; i += 2) {
                const end = intervals[i + 1];
                if (end <= this.departure) continue;
                if (!this.applyInterval(intervals[i], end)) return Infinity;
            }
        }
        return this.departure;
    }
}

module.exports = {
    DepartureWindow, calculateEndpointResidenceTime, calculateEndpointWaitWindow,
    traceGridTransition, hasRiskConflict, calculateArrivalTime
};
