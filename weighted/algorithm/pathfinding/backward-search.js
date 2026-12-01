const { EPS, scaledTolerance } = require("../function");
const { AstarBackwardSearch } = require("./backward-astar");
const { ZetastarBackwardSearch } = require("./backward-zetastar");

// Convert backward distances or costs to forward cost heuristics; backward h points toward the start.
// Tentative route costs may still decrease and cannot be used as pruning lower bounds.
class BackwardSearchController {
    constructor(graph, { mode, backwardAlgorithm }) {
        this.graph = graph;
        this.backwardAlgorithms = new Map([
            ["astar", AstarBackwardSearch], ["zetastar", ZetastarBackwardSearch]
        ]);
        this.mode = mode;
        this.backwardAlgorithm = backwardAlgorithm;
        this.usesGeometricDistances = backwardAlgorithm === "zetastar";
        this.backwardPlanner = null;
        this.heuristicComplete = false;
        this.upperBound = Infinity;
        this.onHeuristicUpdate = null;
    }

    // Find the initial path, then prepare the selected forward heuristic.
    init(startNode, goalNode) {
        const collectHeuristicData = this.mode === "heuristic" || this.mode === "lazy";
        const BackwardSearch = this.backwardAlgorithms.get(this.backwardAlgorithm);
        this.backwardPlanner = new BackwardSearch(this.graph, collectHeuristicData);
        this.backwardPlanner.searchStaticPath(startNode, goalNode);

        if (!this.backwardPlanner.isClosed(startNode.id)) {
            this.upperBound = null;
            return;
        }
        this.upperBound = this.backwardPlanner.calculateUpperBound();

        if (collectHeuristicData) this.initHeuristic(goalNode);
    }

    // Prepare backward goal-cost bounds for forward heuristics.
    initHeuristic(goalNode) {
        const graph = this.graph;

        // Convert backward distances or costs to weighted-cost heuristics.
        this.heuristicScale = graph.minWeight * (1 - EPS);
        if (!this.usesGeometricDistances) {
            // Scale eight-neighbor costs down to an any-angle lower bound.
            // The weight ratio interpolates between uniform and weighted stretch factors.
            const uniformStretch = Math.sqrt(4 - 2 * Math.SQRT2), weightedStretch = (1 + Math.SQRT2) / 2;
            const weightRatio = graph.minWeight / graph.maxWeight;
            this.heuristicScale = (1 - EPS) / (uniformStretch + (1 - weightRatio) * (weightedStretch - uniformStretch));
        }

        // Only prepare distances that can contribute to the initial feasible bound.
        this.searchCutoff = (this.upperBound + scaledTolerance(this.upperBound)) / this.heuristicScale;
        if (this.usesGeometricDistances) this.backwardPlanner.prepareDistanceBounds(this.searchCutoff);

        // The forward goal has a zero tight heuristic.
        goalNode.hBound = 0;
        goalNode.hReady = true;
        graph.backwardSearch = this;

        // Apply initial results once; later confirmations update forward h immediately.
        this.backwardPlanner.onDistanceBoundUpdate = (node, distance, hReady) => {
            if (hReady) this.updateForwardHeuristic(node);
            else if (!node.hReady) node.hBound = Math.max(node.hBound, distance * this.heuristicScale);
        };
        for (const node of this.backwardPlanner.closedNodes) this.updateForwardHeuristic(node);
        this.backwardPlanner.closedNodes = null;
        if (this.mode === "heuristic")
            this.heuristicComplete = this.backwardPlanner.advance(-1, this.searchCutoff);
    }

    // Combine a verified forward arrival with any discovered backward A* route.
    tightenUpperBound(node, upperBound) {
        // Zero marks an unseen node or the goal, whose forward g is checked directly.
        const cost = !this.usesGeometricDistances ? node.hTemp : 0;
        return cost > 0 ? Math.min(upperBound, node.g + cost) : upperBound;
    }

    // Prepare a node once on its first forward visit; candidate edges only read its bounds.
    prepareNodeHeuristic(node) {
        if (node.hReady) return;

        const startedAt = performance.now();
        this.updatePruningLowerBound(node);
        this.graph.backwardRuntime += performance.now() - startedAt;
    }

    // Bound forward goal cost for a node still lacking tight h.
    // Timing belongs to the first-visit or OPEN-top operation that calls this method.
    updatePruningLowerBound(node) {
        if (node.hReady) return;
        const backwardPlanner = this.backwardPlanner;
        const frontier = backwardPlanner.calculateFrontierLowerBound();
        if (this.usesGeometricDistances && !this.heuristicComplete) {
            // Account for discovered corner-to-center routes before using the frontier.
            backwardPlanner.updateNodeDistance(node, frontier);
            if (node.hReady) return;
        }

        // Keep an unconfirmed distance as a provisional goal bound.
        const startLowerBound = backwardPlanner.calculateStartLowerBound(node);
        node.hBound = Math.max(node.hBound,
            (Math.min(frontier, this.searchCutoff) - startLowerBound) * this.heuristicScale);
    }

    // Publish a confirmed backward distance once, preserving its full scaled value.
    updateForwardHeuristic(node) {
        if (node.hReady) return;

        const cost = this.usesGeometricDistances ? -node.hTemp - 1 : node.hTemp;
        node.hBound = cost * this.heuristicScale;

        node.hReady = true;
        this.onHeuristicUpdate(node);
    }

    // Refine forward h within the current upper bound; return true if this arrival is pruned.
    // Otherwise, forward search rechecks its queues after updating h.
    refineHeuristic(node, upperBound) {
        const startedAt = performance.now();

        if (!node.hReady) {
            if (!this.heuristicComplete) {
                // Shrink this request's budget without changing existing tight heuristics.
                const searchLimit = Math.min(this.searchCutoff,
                    (upperBound + scaledTolerance(upperBound) - node.g) / this.heuristicScale +
                    this.backwardPlanner.calculateStartLowerBound(node));
                this.heuristicComplete = this.backwardPlanner.advance(node.id, this.searchCutoff, searchLimit);
            }
            // Retain a provisional bound even if it only rejects the current arrival.
            // A later, cheaper arrival at this node can reuse it before refinement.
            this.updatePruningLowerBound(node);
        }

        this.graph.backwardRuntime += performance.now() - startedAt;
        return !node.hReady;
    }
}

// Return an upper bound, Infinity if unavailable, or null if no route exists.
function initSearchBounds(graph, startNode, goalNode, mode, backwardAlgorithm, onHeuristicUpdate) {
    if (mode === "none") return Infinity;
    const startedAt = performance.now();

    // Include initial path checks, backward search and heuristic preparation.
    const controller = new BackwardSearchController(graph, { mode, backwardAlgorithm });
    controller.onHeuristicUpdate = onHeuristicUpdate;
    controller.init(startNode, goalNode);
    graph.backwardRuntime += performance.now() - startedAt;
    return controller.upperBound;
}

module.exports = { initSearchBounds };
