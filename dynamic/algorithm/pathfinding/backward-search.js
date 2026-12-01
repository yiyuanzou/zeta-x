const { EPS, pathTo } = require("../function");
const { hasLineOfSight } = require("../line-of-sight");
const { DepartureWindow, calculateEndpointResidenceTime,
    calculateArrivalTime, hasRiskConflict } = require("../transition-time");
const { AstarBackwardSearch } = require("./backward-astar");
const { ZetastarBackwardSearch } = require("./backward-zetastar");

// Convert backward distances to forward time heuristics; backward h points toward the start.
// Tentative route costs may still decrease and cannot be used as pruning lower bounds.
class BackwardSearchController {
    constructor(graph, speed, { mode, backwardAlgorithm, corner }) {
        this.graph = graph;
        this.backwardAlgorithms = new Map([
            ["astar", AstarBackwardSearch], ["zetastar", ZetastarBackwardSearch]
        ]);
        this.speed = speed;
        this.mode = mode;
        this.corner = backwardAlgorithm === "zetastar" && corner;
        this.backwardAlgorithm = backwardAlgorithm;
        this.backwardPlanner = null;
        this.upperBound = Infinity;
        this.feasiblePath = [];
        this.cornerPath = null;
        this.usesHeuristic = false;
        this.onDistanceBoundUpdate = null;
    }

    // Find the initial path, then prepare the selected forward heuristic.
    // Return false only if no static path exists; a missing upper bound is allowed.
    init(start, goal) {
        this.forwardGoal = { x: goal[0], y: goal[1] };
        if (this.mode === "none") return true;
        const startedAt = performance.now();

        const projectCorners = this.backwardAlgorithm === "zetastar";
        const collectHeuristicData = this.mode === "heuristic" || this.mode === "lazy";
        const BackwardSearch = this.backwardAlgorithms.get(this.backwardAlgorithm);
        this.backwardPlanner = new BackwardSearch(this.graph, collectHeuristicData);
        const path = this.backwardPlanner.searchStaticPath(start, goal);

        if (!path.length) {
            this.graph.backwardRuntime += performance.now() - startedAt;
            return false;
        }

        // An optimal Zeta* corner path remains optimal if no waiting is needed.
        this.cornerPath = this.corner ? schedulePathWithoutWaiting(path, this.graph, this.speed) : null;
        this.feasiblePath = this.cornerPath || buildFeasiblePath(path, this.graph, this.speed, projectCorners);
        this.upperBound = this.feasiblePath.length ? this.feasiblePath.at(-1).g : Infinity;

        this.usesHeuristic = !this.cornerPath && collectHeuristicData;
        if (this.usesHeuristic) this.initHeuristic();
        this.graph.backwardRuntime += performance.now() - startedAt;
        return true;
    }

    // Prepare static goal-distance bounds for forward heuristics.
    initHeuristic() {
        this.backwardPlanner.onDistanceBoundUpdate = this.onDistanceBoundUpdate;
        this.backwardPlanner.prepareDistanceBounds(this.upperBound * this.speed);
        if (this.mode === "heuristic") this.backwardPlanner.completeDistanceBounds();
    }

    // Refine forward h within the current upper bound; return true if this arrival is pruned.
    // Otherwise, forward search rechecks its queues after updating h.
    refineHeuristic(x, y, arrivalLowerBound, upperBound) {
        const startedAt = performance.now();

        // Retain equal-cost paths and offset the backward frontier's distance tolerance.
        const distanceLimit = (upperBound + EPS) * this.speed + EPS;
        const distance = this.backwardPlanner.refineHeuristic(x, y, arrivalLowerBound * this.speed, distanceLimit);
        if (distance !== null) this.onDistanceBoundUpdate?.(this.graph.cells[x][y], distance, false);

        this.graph.backwardRuntime += performance.now() - startedAt;
        return distance !== null;
    }
}

// Project corners to centers if needed, then schedule the path.
function buildFeasiblePath(path, graph, speed, projectCorners) {
    const cells = projectCorners ? projectCornerPath(path, graph) :
        path.map(point => graph.getCellFromNode(point));
    if (!cells.length) return [];

    // Count temporal checks for this initial path as backward preparation work.
    const planner = { graph, stats: { sippGrids: 0, temporalDDA: 0 }, departureWindow: new DepartureWindow() };
    const result = scheduleCenterPath(cells, planner, speed);
    graph.backwardStats.scannedNodes += planner.stats.sippGrids;
    return result;
}

// Find one static route through passable centers adjacent to each corner.
function projectCornerPath(path, graph) {
    let states = [{ cell: graph.getCellFromNode(path[0]), previous: null }];
    for (let cornerIndex = 1; cornerIndex < path.length; cornerIndex++) {
        const cells = cornerIndex === path.length - 1 ? [graph.getCellFromNode(path[cornerIndex])] :
            graph.getCornerCells(path[cornerIndex]);
        const reachedCenters = new Array(cells.length);
        const queue = states;

        for (let i = 0; i < queue.length; i++) {
            const previous = queue[i];
            for (let j = 0; j < cells.length; j++) {
                const cell = cells[j];
                if (reachedCenters[j]) continue;

                // Reuse the predecessor when adjacent corners select the same center.
                if (previous.cell === cell) reachedCenters[j] = previous;
                else if (hasLineOfSight(previous.cell, cell, graph.cells, graph.backwardStats)) {
                    reachedCenters[j] = { cell, previous };

                    // Explore newly reached centers around the same corner.
                    queue.push(reachedCenters[j]);
                }
            }
        }
        states = reachedCenters.filter(Boolean);
        if (!states.length) return [];
    }

    const centers = [];
    for (let state = states[0]; state; state = state.previous) centers.push(state.cell);
    return centers.reverse();
}

// Check whether the optimal Zeta* corner path is safe without waiting.
function schedulePathWithoutWaiting(path, graph, speed) {
    const result = [{ x: path[0].x, y: path[0].y, g: 0, waitTime: 0, parent: null }];
    let time = 0;

    for (let i = 0; i < path.length - 1; i++) {
        const from = path[i], to = path[i + 1];
        const pathTime = graph.baseLowerBound(from, to, speed);

        // Reject the route if this segment conflicts with a dynamic obstacle.
        if (hasRiskConflict(from, to, time, pathTime, graph)) return null;

        // Accumulate travel time and link the next waypoint without waiting.
        time += pathTime;
        result.push({ x: to.x, y: to.y, g: time, waitTime: 0, parent: result[result.length - 1] });
    }
    return result;
}

// Schedule a nontrivial, statically visible route using temporary safe-interval states.
function scheduleCenterPath(cells, planner, speed) {
    let states = [{ x: cells[0].x, y: cells[0].y, g: 0, safeInterval: cells[0].nodes[0].safeInterval, waitTime: 0, parent: null }];

    for (let i = 1; i < cells.length; i++) {
        // Travel and endpoint residence times are shared by all safe-interval combinations.
        const from = cells[i - 1], cell = cells[i];
        const pathTime = planner.graph.baseLowerBound(from, cell, speed);
        const endpointResidence = calculateEndpointResidenceTime(pathTime,
            Math.max(Math.abs(cell.x - from.x), Math.abs(cell.y - from.y)));

        const next = [];
        for (const node of cell.nodes) {
            const [safeStart, safeEnd] = node.safeInterval;
            if (safeEnd <= safeStart + EPS) continue;

            // Predecessor intervals are ordered: the first feasible departure is earliest.
            for (const state of states) {
                // The selected center path is already statically visible.
                const g = calculateArrivalTime(planner, state, node, pathTime, endpointResidence, Infinity, false);
                if (g === Infinity) continue;
                const arrival = { x: cell.x, y: cell.y, g, safeInterval: node.safeInterval,
                    waitTime: Math.max(0, g - (state.g + pathTime)), parent: state };

                // Any feasible goal arrival is enough to establish an upper bound.
                if (i === cells.length - 1) return pathTo(arrival);
                next.push(arrival);
                break;
            }
        }

        // This center path fails if no safe interval can be reached.
        if (!next.length) return [];
        states = next;
    }
}

module.exports = { BackwardSearchController };
