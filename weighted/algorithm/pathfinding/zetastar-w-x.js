const { pathTo, trivialPath, exceedsUpperBound, calculateEdgeCostLimit, calculateEllipseBounds, calculateScanCostLowerBound } = require("../function");
const { calculateVisibleCost } = require("../line-of-sight");
const { initSearchBounds } = require("./backward-search");
const { OpenHeap, MinHeap } = require("../binaryHeap");
const { scanCenters } = require("../scanning");

// Forward Zeta* with configurable backward search.
// Construct a fresh planner after Graph.init() for each search.
class ZetastarWX {
    constructor(graph, { mode, backwardAlgorithm }) {
        this.graph = graph;
        this.stats = graph;
        this.pathUpperBound = Infinity;
        this.openHeap = new OpenHeap();
        this.scanHeap = new MinHeap("fLow");

        this.treeNodes = 0;                                        // Distinct forward states reached.
        this.searchSteps = 0;                                      // Forward OPEN pops, including rejected candidates.
        this.sortedElements = 0;                                   // Distinct OPEN nodes and generated SCAN entries.

        this.backwardAlgorithm = backwardAlgorithm;                // none, astar, or zetastar.
        this.mode = mode;                                          // none, bound, heuristic, or lazy.
    }

    // Initialize search after Graph.init().
    init(start, end) {
        const startNode = this.graph.nodes[Math.floor(start[0])][Math.floor(start[1])];
        const endNode = this.graph.nodes[Math.floor(end[0])][Math.floor(end[1])];
        this.endNode = endNode;

        // Build the selected bounds before initializing forward search state.
        this.pathUpperBound = initSearchBounds(this.graph, startNode, endNode, this.mode, this.backwardAlgorithm,
            node => this.updateForwardHeuristic(node));
        this.initialUpperBound = this.pathUpperBound === null ? Infinity : this.pathUpperBound;

        // Expand the start directly, without inserting it into OPEN.
        startNode.g = 0;
        startNode.closed = true;

        startNode.h = this.graph.calculateHeuristic(startNode, endNode);
        this.initialLowerBound = startNode.h;
        if (this.pathUpperBound === null) return endNode;
        startNode.f = startNode.h;
        startNode.visited = true;
        this.treeNodes++;

        this.forwardExpansion(startNode, endNode);
        return endNode;
    }

    // Search for an optimal center-to-center path.
    search(start, end) {
        const terminalPath = trivialPath(this.graph, start, end);
        if (terminalPath !== null) {
            const bound = terminalPath.length ? 0 : Infinity;
            this.initialUpperBound = this.initialLowerBound = bound;
            return terminalPath;
        }

        const endNode = this.init(start, end);
        if (this.pathUpperBound === null) return [];

        while (this.openHeap.content.length > 0) {
            const currentNode = this.findNextClosedNode();

            if (currentNode === endNode)
                return pathTo(currentNode);

            // If no node was closed, process only queued scans.
            this.forwardExpansion(currentNode, endNode);
        }

        return [];
    }

    // Refine forward h in OPEN; remove the node only when closing or pruning it.
    findNextClosedNode() {
        const currentNode = this.openHeap.content[0];
        if (this.mode === "lazy") {
            if (!currentNode.hReady && this.graph.backwardSearch.refineHeuristic(currentNode, this.pathUpperBound)) {
                this.discardNextNode();
                return null;
            }
            this.pathUpperBound = this.graph.backwardSearch.tightenUpperBound(currentNode, this.pathUpperBound);

            if (this.openHeap.content[0] !== currentNode ||
                (this.scanHeap.content.length && currentNode.f >= this.scanHeap.content[0].fLow)) return null;
        }

        if (this.graph.backwardSearch && this.isPrunedByUpperBound(currentNode)) {
            this.discardNextNode();
            return null;
        }

        this.openHeap.shift();
        this.searchSteps++;
        currentNode.closed = true;
        return currentNode;
    }

    // Discard this arrival so a cheaper one can reopen the node.
    discardNextNode() {
        const node = this.openHeap.shift();
        this.searchSteps++;
        node.f = node.g = Infinity;
        node.parent = null;
    }

    // Update forward h from a tight backward bound.
    // Only tight h changes OPEN priorities.
    updateForwardHeuristic(node) {
        if (node.hBound <= node.h) return;
        node.h = node.hBound;
        node.f = node.g + node.h;
        if (node.heapIndex >= 0) this.openHeap.raiseElement(node);
    }

    // Scan from the closed node, then process queued scans that must precede OPEN.
    // When currentNode is null, process only the queued scans.
    forwardExpansion(currentNode, endNode) {
        if (currentNode) this.initScanRange(currentNode, endNode);
        this.forwardScan(endNode);
    }

    // Keep states that can reach the goal at or below the current path bound.
    isPrunedByUpperBound(node) {
        return exceedsUpperBound(node.g + Math.max(node.h, node.hBound), this.pathUpperBound);
    }

    // Initialize the four quadrant scans from a closed node.
    initScanRange(origin, endNode) {
        this.updateScanBounds(origin, endNode);
        for (let quadrant = 0; quadrant < 4; quadrant += 2) {
            // Both horizontal directions share the origin column's visible rows.
            const range = scanCenters(this, origin, 0, Infinity, 0, Infinity, 0, quadrant, endNode, false);
            if (range) scanCenters(this, origin, 1, range.ymax, 0, range.top, 0, quadrant + 1, endNode, true);
        }
    }

    // Process scans with a lower bound no greater than the best OPEN f.
    forwardScan(endNode) {
        while (this.scanHeap.content.length > 0 && (this.openHeap.content.length === 0 ||
            this.scanHeap.content[0].fLow <= this.openHeap.content[0].f)) {
            const range = this.scanHeap.shift();
            this.updateScanBounds(range.origin, endNode);
            scanCenters(this, range.origin, range.deltaX, range.ymax, range.ymin, range.top, range.bottom, range.quadrant, endNode, false);
        }
    }

    // Cache the buffered ellipse bounds for this query and upper bound.
    updateScanBounds(origin, endNode) {
        const upperBound = this.pathUpperBound;
        if (origin.scanBounds && origin.scanUpperBound === upperBound) return;

        const distanceBound = (upperBound - origin.g) / this.graph.minWeight;
        origin.scanBounds = calculateEllipseBounds(origin, endNode, distanceBound, this.graph.nodes.length, this.graph.height, Math.SQRT2);
        origin.scanUpperBound = upperBound;
    }

    // Return true if this range is pruned or must wait behind OPEN.
    deferScan(origin, deltaX, ymax, ymin, top, bottom, quadrant, endNode) {
        let fLow = calculateScanCostLowerBound(origin, deltaX, ymax, ymin, quadrant, this.graph.minWeight, endNode, 0.5);
        if (fLow !== -1) {
            // Use the same weighted bound for pruning and scan ordering.
            fLow = Math.max(fLow, origin.g + origin.h);
            if (exceedsUpperBound(fLow, this.pathUpperBound)) return true;
            if (this.openHeap.content.length > 0 && fLow > this.openHeap.content[0].f) {
                this.scanHeap.push({ origin, deltaX, ymax, ymin, top, bottom, quadrant, fLow });
                this.sortedElements++;
                return true;
            }
        }

        return false;
    }

    // Filter a visible connection before computing its terrain cost.
    record(parent, child, deltaX, deltaY, endNode) {
        if (child.closed) return;

        // Convert the cost budget to distance using the minimum terrain weight.
        const distanceSquared = deltaX * deltaX + deltaY * deltaY, budget = (child.g - parent.g) / this.graph.minWeight;
        if (budget <= 0 || distanceSquared >= budget * budget) return;

        // Cache the child's lower bound to the goal.
        if (child.h === Infinity) {
            this.graph.backwardSearch?.prepareNodeHeuristic(child);
            child.h = this.graph.calculateHeuristic(child, endNode);
        }

        // Reject connections that cannot improve the route.
        const distance = Math.sqrt(distanceSquared);
        const gLow = parent.g + this.graph.edgeLowerBound(parent, child, distance, Math.max(deltaX, deltaY));
        if (gLow >= child.g) return;

        // Read the cached goal bounds without querying backward search; keep equal-cost paths.
        const upperBound = this.pathUpperBound;
        const goalLowerBound = Math.max(child.h, child.hBound);
        if (exceedsUpperBound(gLow + goalLowerBound, upperBound)) return;

        const limit = calculateEdgeCostLimit(parent, child, upperBound, goalLowerBound);
        const g = parent.g + calculateVisibleCost(this.graph, parent, child, limit, distance);
        if (g >= child.g) return;

        this.updatePathCost(parent, child, g);
        child.f = g + child.h;
        this.updateOpenNode(child);
    }

    // Insert a newly reached node or lower its OPEN priority.
    updateOpenNode(node) {
        if (node.heapIndex < 0) {
            this.openHeap.push(node);
            if (!node.visited) {
                node.visited = true;
                this.treeNodes++;
                this.sortedElements++;
            }
        }
        else this.openHeap.sortElement(node);
    }

    // Save a verified route and tighten the bound through the goal or a backward A* path.
    updatePathCost(parent, node, cost) {
        node.g = cost;
        node.parent = parent;
        if (node === this.endNode) this.pathUpperBound = Math.min(this.pathUpperBound, cost);
        else if (this.graph.backwardSearch)
            this.pathUpperBound = this.graph.backwardSearch.tightenUpperBound(node, this.pathUpperBound);
    }
}

module.exports = { ZetastarWX };
