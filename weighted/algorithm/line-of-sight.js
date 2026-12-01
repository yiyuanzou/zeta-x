const { euclidean } = require("./function");

// Integrate a visible connection without repeating static obstacle checks.
function calculateVisibleCost(graph, node1, node2, limit, distance = euclidean(node1.x, node1.y, node2.x, node2.y)) {
    if (graph.minWeight === graph.maxWeight) return distance * graph.minWeight;
    return calculateLineOfSightCost(node1.x, node1.y, node2.x, node2.y, distance, graph, limit, graph, false);
}

// Integrate terrain cost along a segment between cell centers.
// Return Infinity if blocked or over limit; finite costs cover the full segment.
function calculateLineOfSightCost(x0, y0, x1, y1, distance, graph, limit, stats, checkVisibility = true) {
    stats.losChecks++;
    const { weights, height } = graph;
    const dx = Math.abs(x1 - x0), dy = Math.abs(y1 - y0);
    let x = x0 - 0.5, y = y0 - 0.5;
    const stepX = Math.sign(x1 - x0), stepY = Math.sign(y1 - y0);

    if (!dx || !dy) {
        // Axis-aligned: half a unit at each endpoint, one unit per intermediate cell.
        const gridDistance = dx + dy;
        if (!gridDistance) {
            stats.scannedNodes++;
            return !checkVisibility || weights[x * height + y] ? 0 : Infinity;
        }

        let weightSum = 0, i = 0;
        for (; i <= gridDistance; i++, x += stepX, y += stepY) {
            const weight = weights[x * height + y];
            if (checkVisibility && !weight) {
                weightSum = Infinity;
                break;
            }

            weightSum += (i === 0 || i === gridDistance ? 0.5 : 1) * weight;

            // Include the cheapest possible cost of the unvisited segment.
            if (weightSum + Math.max(0, gridDistance - i - 0.5) * graph.minWeight > limit) {
                weightSum = Infinity;
                break;
            }
        }
        stats.scannedNodes += Math.min(i + 1, gridDistance + 1);
        return weightSum;
    }

    // Scale segment progress by 2 * dx * dy to order crossings with integer arithmetic.
    // The first crossings are dy and dx; later crossings are twice that far apart.
    const endParameter = 2 * dx * dy;
    const crossingStepX = 2 * dy, crossingStepY = 2 * dx;
    const unitLength = distance / endParameter;
    let nextX = dy, nextY = dx, previousCrossing = 0, cost = 0;

    let scanned = 0;
    for (; ;) {
        scanned++;
        const weight = weights[x * height + y];
        if (checkVisibility && !weight) {
            cost = Infinity;
            break;
        }

        const nextCrossing = Math.min(nextX, nextY, endParameter);
        // Convert the interval to length before applying the terrain weight.
        cost += ((nextCrossing - previousCrossing) * unitLength) * weight;

        // Include the cheapest possible cost of the unvisited segment.
        if (cost + (endParameter - nextCrossing) * unitLength * graph.minWeight > limit) {
            cost = Infinity;
            break;
        }
        if (nextCrossing === endParameter) break;

        previousCrossing = nextCrossing;
        if (nextX === nextY) {
            // A diagonal cannot pass between two blocked side cells.
            if (checkVisibility && !weights[(x + stepX) * height + y] && !weights[x * height + y + stepY]) {
                cost = Infinity;
                break;
            }
            x += stepX;
            y += stepY;
            nextX += crossingStepX;
            nextY += crossingStepY;
        }
        else if (nextX < nextY) {
            x += stepX;
            nextX += crossingStepX;
        }
        else {
            y += stepY;
            nextY += crossingStepY;
        }
    }
    stats.scannedNodes += scanned;
    return cost;
}

module.exports = { calculateLineOfSightCost, calculateVisibleCost };
