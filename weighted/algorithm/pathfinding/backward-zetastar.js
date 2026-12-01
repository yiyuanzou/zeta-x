const { calculateLineOfSightCost } = require("../line-of-sight");
const { OpenHeap, MinHeap } = require("../binaryHeap");
const { VisibilityScanner } = require("../scanning");
const { getColumnBit } = require("../graph");
const { EPS, scaledTolerance, euclidean, calculateEllipseBounds, calculateScanCostLowerBound } = require("../function");

// Search obstacle corners by geometric distance, using the scanner for visibility.
// g measures distance from the forward goal; h bounds distance to the forward start.
class ZetastarBackwardSearch {
    constructor(graph, collectHeuristicData) {
        this.graph = graph;
        this.scanner = new VisibilityScanner(graph.geometry, graph.backwardStats);
        this.cornerNodes = new Array(graph.geometry.width + 1);
        this.openHeap = new OpenHeap();
        this.scanHeap = new MinHeap("fLow");
        this.frontierLimit = Infinity;

        this.nodes = graph.nodes;
        this.distanceColumns = collectHeuristicData ? Array.from({ length: this.nodes.length }, (_, x) =>
            ({ x, ranges: [] })) : null;

        // Hold initial tight results until the controller has prepared its bounds.
        this.closedNodes = collectHeuristicData ? [] : null;
        this.onDistanceBoundUpdate = null;
    }

    // Seed goal visibility, then find an initial route from the goal to the start.
    searchStaticPath(startNode, goalNode) {
        this.startNode = startNode;
        this.goalNode = goalNode;
        this.markHeuristicTight(goalNode, 0);

        // Keep backward endpoint states separate from the graph's start and goal nodes.
        const forwardStartNode = this.forwardStartNode = new BackwardNode(startNode.x, startNode.y);
        const forwardGoalNode = this.forwardGoalNode = new BackwardNode(goalNode.x, goalNode.y);
        forwardGoalNode.g = 0;
        forwardGoalNode.h = forwardGoalNode.f = this.calculateStartLowerBound(goalNode);
        forwardGoalNode.closed = true;
        this.graph.backwardTreeNodes++;  // The backward root is expanded without entering OPEN.

        // Record vertical goal visibility before scanning all four quadrants.
        const [first, last] = this.scanner.findVisibleRowsInOriginColumn(forwardGoalNode);
        this.recordVisibleRows(forwardGoalNode, Math.floor(forwardGoalNode.x), first, last);

        this.scanner.startScanFromGoal(this, forwardGoalNode, first, last);

        this.advanceFrontier(Infinity);
        if (!Number.isFinite(forwardStartNode.g)) return;
        this.markHeuristicTight(startNode, forwardStartNode.g);
    }

    // Closed nodes have already left OPEN; return min(OPEN.f, SCAN.fLow).
    calculateFrontierLowerBound() {
        return Math.min(this.openHeap.content[0]?.f ?? Infinity, this.scanHeap.content[0]?.fLow ?? Infinity);
    }

    // Resume below the distance limit; empty OPEN/SCAN bounds are Infinity.
    // Closing the forward start ends initial path search; later calls resume the remaining work.
    // canStop lets heuristic refinement pause earlier.
    advanceFrontier(searchLimit, canStop = null) {
        const frontierLimit = this.frontierLimit = searchLimit - EPS;
        const openNodes = this.openHeap.content, scanRanges = this.scanHeap.content;

        while (true) {
            const openBound = openNodes[0]?.f ?? Infinity, scanBound = scanRanges[0]?.fLow ?? Infinity;
            if (Math.min(openBound, scanBound) >= frontierLimit) break;

            // Process SCAN first when its lower bound is no greater than OPEN's.
            if (scanBound <= openBound) {
                const range = this.scanHeap.shift();
                this.scanner.scanCorners(this, range.origin, range.deltaX, range.ymax, range.ymin, range.top, range.bottom,
                    range.quadrant, false);
            }
            else {
                const node = this.openHeap.shift();
                this.graph.backwardSearchSteps++;
                node.closed = true;
                if (node === this.forwardStartNode) return;
                this.scanner.startScanFromCorner(this, node);
            }

            // Stop when the requested distance becomes tight.
            if (canStop?.()) break;
        }
    }

    // Save confirmed visibility by column and connect the start until it is closed.
    recordVisibleRows(origin, x, first, last) {
        if (this.distanceColumns) this.distanceColumns[x].ranges.push({ origin, first, last });

        const start = this.forwardStartNode;
        if (start.closed || x !== Math.floor(start.x)) return;
        const startY = Math.floor(start.y);
        // Backward h already measures this visible connection to the start.
        if (first <= startY && startY <= last) this.updateParent(origin, start, origin.g + origin.h);
    }

    // Queue this corner range if OPEN or the current cutoff takes priority.
    deferScan(origin, deltaX, ymax, ymin, top, bottom, quadrant) {
        // Scan the origin column immediately; later columns use their cost lower bound.
        const fLow = deltaX === 0 ? -1 : calculateScanCostLowerBound(origin, deltaX, ymax, ymin, quadrant, 1, this.forwardStartNode);

        // Queue work beyond the cutoff; it may be needed by a later refinement.
        if (fLow === -1 || fLow < this.frontierLimit &&
            (this.openHeap.content.length === 0 || fLow <= this.openHeap.content[0].f)) return false;

        this.scanHeap.push({ origin, deltaX, ymax, ymin, top, bottom, quadrant, fLow });
        this.graph.backwardSortedElements++;
        return true;
    }

    // Accept visible corners from the goal. Between corners, also require a taut turn.
    recordVisibleCorner(origin, x, y) {
        const column = this.cornerNodes[x] ||= [];
        let node = column[y];
        if (!node) {
            node = column[y] = new BackwardNode(x, y);

            // Cache the blocked cell direction: +1 for right/up, -1 for left/down.
            const rightUp = getColumnBit(this.graph.geometry.rightUp[x], y);
            node.blockedX = rightUp || getColumnBit(this.graph.geometry.rightDown[x], y) ? 1 : -1;
            node.blockedY = rightUp || getColumnBit(this.graph.geometry.leftUp[x], y) ? 1 : -1;
        }

        if (node.closed) return;

        const dx = origin.x - x, dy = origin.y - y;
        if (origin === this.forwardGoalNode || dx * node.blockedX > 0 || dy * node.blockedY > 0)
            this.updateParent(origin, node, origin.g + Math.sqrt(dx * dx + dy * dy));
    }

    // Save an improved geometric cost; the heuristic to the start stays fixed.
    updateParent(parent, node, g) {
        if (g >= node.g) return;

        const isNewNode = node.g === Infinity;
        node.parent = parent;
        if (isNewNode) node.h = euclidean(node.x, node.y, this.forwardStartNode.x, this.forwardStartNode.y);
        node.g = g;
        node.f = g + node.h;

        if (isNewNode) {
            this.openHeap.push(node);
            this.graph.backwardTreeNodes++;
            this.graph.backwardSortedElements++;
        }
        else this.openHeap.sortElement(node);
    }

    // Minimize weighted cost through cell-center layers along the corner path.
    calculateUpperBound() {
        let previousNodes = [this.startNode], costs = [0];

        for (let node = this.forwardStartNode.parent; node; node = node.parent) {
            const nodes = node === this.forwardGoalNode ? [this.goalNode] : this.graph.getNodesAroundCorner(node);
            costs = this.calculateCenterCosts(previousNodes, costs, nodes);
            previousNodes = nodes;
        }
        return costs[0];
    }

    // Connect the preceding centers and allow turns around this corner.
    calculateCenterCosts(previousNodes, previousCosts, nodes) {
        const edgeCosts = nodes.map((node1, j) => nodes.map((node2, k) => k > j ? this.calculateCenterCost(node1, node2) : 0));
        const costs = new Array(nodes.length).fill(Infinity);

        // First enter this corner's adjacent centers from the preceding centers.
        for (let j = 0; j < previousNodes.length; j++) {
            if (!Number.isFinite(previousCosts[j])) continue;
            const fromIndex = nodes.indexOf(previousNodes[j]);

            // Reuse an edge only in the direction already evaluated.
            for (let k = 0; k < nodes.length; k++) {
                const cost = fromIndex >= 0 && fromIndex < k ? edgeCosts[fromIndex][k] :
                    this.calculateCenterCost(previousNodes[j], nodes[k]);
                costs[k] = Math.min(costs[k], previousCosts[j] + cost);
            }
        }

        // Then allow turns between centers around the same corner.
        for (let pass = 1; pass < nodes.length; pass++)
            for (let j = 0; j < nodes.length; j++)
                for (let k = j + 1; k < nodes.length; k++) {
                    costs[k] = Math.min(costs[k], costs[j] + edgeCosts[j][k]);
                    costs[j] = Math.min(costs[j], costs[k] + edgeCosts[j][k]);
                }

        return costs;
    }

    // One traversal checks visibility and integrates terrain cost.
    calculateCenterCost(node1, node2) {
        if (node1 === node2) return 0;

        const distance = euclidean(node1.x, node1.y, node2.x, node2.y);
        return calculateLineOfSightCost(node1.x, node1.y, node2.x, node2.y, distance,
            this.graph, Infinity, this.graph.backwardStats);
    }

    // Check whether this node's geometric distance to the goal is tight.
    isClosed(id) {
        return this.nodes[Math.floor(id / this.graph.height)][id % this.graph.height].hTemp < 0;
    }

    // Store the tight geometric distance and notify forward search.
    markHeuristicTight(node, distance) {
        node.hTemp = -(distance + 1);
        if (this.onDistanceBoundUpdate) this.onDistanceBoundUpdate(node, distance, true);
        else this.closedNodes?.push(node);
        return true;
    }

    // Cache backward h: Euclidean distance toward the forward start.
    calculateStartLowerBound(node) {
        return node.hStart ||= euclidean(this.forwardStartNode.x, this.forwardStartNode.y, node.x, node.y);
    }

    // Set the distance limit and center bounds for heuristic preparation.
    prepareDistanceBounds(upperBoundDistance) {
        const start = this.forwardStartNode, goal = this.forwardGoalNode;
        this.upperBoundDistance = upperBoundDistance;
        this.width = this.nodes.length;
        this.height = this.nodes[0].length;

        this.pathBounds = calculateEllipseBounds(start, goal, this.upperBoundDistance, this.width, this.height);
    }

    // Apply pending visible ranges to every unresolved row, then discard them.
    updateColumnDistances(column) {
        const bounds = this.pathBounds;
        if (column.x < bounds.xMin || column.x > bounds.xMax) {
            column.ranges.length = 0;
            return;
        }

        const nodes = this.nodes[column.x];
        for (const { origin, first, last } of column.ranges) {
            const direct = origin === this.forwardGoalNode;
            let yLow = Math.max(first, bounds.yMin), yHigh = Math.min(last, bounds.yMax);
            if (!direct) {
                // Cache the rectangle where a route through this corner can improve the bound.
                const bounds = origin.centerBounds ||= calculateEllipseBounds(this.forwardStartNode, origin,
                    this.upperBoundDistance - origin.g, this.width, this.height);
                if (column.x < bounds.xMin || column.x > bounds.xMax) continue;
                yLow = Math.max(yLow, bounds.yMin);
                yHigh = Math.min(yHigh, bounds.yMax);
                if (yHigh < yLow) continue;
            }

            const dx = column.x + 0.5 - origin.x, dxSquared = dx * dx;
            for (let y = yLow; y <= yHigh; y++) {
                const node = nodes[y], previous = node.hTemp;
                if (previous < 0) continue;
                const dy = y + 0.5 - origin.y;
                const distanceSquared = dxSquared + dy * dy;
                if (!direct) {
                    // Allow for rounding before rejecting a non-improving distance.
                    const distanceLimit = (previous || Infinity) - origin.g + EPS;
                    if (distanceLimit <= 0 || distanceSquared >= distanceLimit * distanceLimit) continue;
                }

                // A direct goal connection is tight; a corner route may not be shortest.
                const tempHeuristic = origin.g + Math.sqrt(distanceSquared);
                if (direct) this.markHeuristicTight(node, tempHeuristic);
                else node.hTemp = Math.min(previous || Infinity, tempHeuristic);
            }
        }
        column.ranges.length = 0;
    }

    // Update bounds after applying this column's pending visible connections.
    updateColumnHeuristics(column, frontier) {
        if (column.x < this.pathBounds.xMin || column.x > this.pathBounds.xMax) return;
        const nodes = this.nodes[column.x];
        for (let y = this.pathBounds.yMin; y <= this.pathBounds.yMax; y++) {
            const node = nodes[y];
            // Direct goal visibility may have already made this distance tight.
            if (!this.graph.weights[node.id] || node.hTemp < 0) continue;

            if (this.tryMarkHeuristicTight(node, frontier)) continue;
            // Only a confirmed distance may update forward h; provisional bounds prune arrivals.
            const lowerBound = Math.max(0,
                Math.min(frontier, this.upperBoundDistance) - this.calculateStartLowerBound(node));
            this.onDistanceBoundUpdate?.(node, lowerBound, false);
        }
    }

    // Confirm this node once no pending node or scan can improve its distance.
    tryMarkHeuristicTight(node, frontier) {
        const value = node.hTemp;
        if (value < 0) return true;
        if (!(value > 0)) return false;

        // Routes outside the prepared region may have been omitted.
        const bound = Math.min(frontier, this.upperBoundDistance);
        const tolerance = scaledTolerance(Math.max(value, bound));
        return value + this.calculateStartLowerBound(node) <= bound + tolerance && this.markHeuristicTight(node, value);
    }

    // Apply new connections once per column; otherwise check only this node.
    updateNodeDistance(node, frontier) {
        if (node.hTemp < 0) return -node.hTemp - 1;
        const column = this.distanceColumns[Math.floor(node.x)];
        if (column.ranges.length) {
            this.updateColumnDistances(column);
            this.updateColumnHeuristics(column, frontier);
        }
        else this.tryMarkHeuristicTight(node, frontier);
        return node.hTemp < 0 ? -node.hTemp - 1 : node.hTemp || Infinity;
    }

    // Resume a node without tight h; -1 runs to the cutoff.
    // Stop when the requested distance is tight; only searchCutoff completes preparation.
    advance(requestedNodeId, searchCutoff, searchLimit = searchCutoff) {
        const node = requestedNodeId >= 0 ?
            this.nodes[Math.floor(requestedNodeId / this.graph.height)][requestedNodeId % this.graph.height] : null;
        const column = node ? this.distanceColumns[Math.floor(node.x)] : null;
        // A finite node distance already has its start bound cached.
        const threshold = node ? Math.min(searchLimit,
            this.updateNodeDistance(node, this.calculateFrontierLowerBound()) + node.hStart) : searchLimit;

        // Check this node after each step; new routes still update the column in a batch.
        let hasNewConnections = false;
        // Offset the frontier's absolute tolerance, then allow for scaled boundary rounding.
        if (!node || node.hTemp >= 0)
            this.advanceFrontier(threshold + EPS + scaledTolerance(threshold), node ? () => {
                if (column.ranges.length) {
                    this.updateColumnDistances(column);
                    hasNewConnections = true;
                }
                return this.tryMarkHeuristicTight(node, this.calculateFrontierLowerBound());
            } : null);
        const frontier = this.calculateFrontierLowerBound();

        const complete = frontier >= searchCutoff;
        if (complete) {
            // Only unresolved nodes inside the fixed upper-bound rectangle need finishing.
            for (let x = this.pathBounds.xMin; x <= this.pathBounds.xMax; x++) {
                const column = this.distanceColumns[x];
                this.updateColumnDistances(column);
                this.updateColumnHeuristics(column, frontier);
            }
        }
        else if (hasNewConnections) this.updateColumnHeuristics(column, frontier);
        return complete;
    }
}

// Corner and endpoint search state, separate from forward cell-center states.
// g measures distance from the forward goal; h estimates distance to the forward start.
class BackwardNode {
    constructor(x, y) {
        this.x = x;
        this.y = y;
        this.f = Infinity;
        this.g = Infinity;
        this.h = 0;
        this.closed = false;
        this.parent = null;
        this.heapIndex = -1;
    }
}

module.exports = { ZetastarBackwardSearch };
