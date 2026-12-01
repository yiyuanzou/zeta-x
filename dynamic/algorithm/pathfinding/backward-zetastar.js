const { OpenHeap, MinHeap } = require("../binaryHeap");
const { EPS, scaledTolerance, calculateEllipseBounds, calculateScanCostLowerBound,
    pathTo, euclidean } = require("../function");
const { getColumnBit } = require("../graph");
const { VisibilityScanner } = require("../scanning");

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

        this.cells = graph.cells;
        this.distanceColumns = collectHeuristicData ? Array.from({ length: this.cells.length }, (_, x) =>
            ({ x, ranges: [] })) : null;

        // Hold initial tight results until the controller has prepared its bounds.
        this.closedCells = collectHeuristicData ? [] : null;
        this.onDistanceBoundUpdate = null;
    }

    // Seed goal visibility, then find an initial route from the goal to the start.
    searchStaticPath(start, goal) {
        const forwardStartNode = this.forwardStartNode = new BackwardNode(start[0], start[1]);
        const forwardGoalNode = this.forwardGoalNode = new BackwardNode(goal[0], goal[1]);
        const goalCell = this.graph.getCellFromNode(forwardGoalNode);
        this.markHeuristicTight(goalCell, 0);
        forwardGoalNode.g = 0;
        forwardGoalNode.h = forwardGoalNode.f = this.calculateStartLowerBound(goalCell);
        forwardGoalNode.closed = true;
        this.graph.backwardTreeNodes++;  // The backward root is expanded without entering OPEN.

        // Record vertical goal visibility before scanning all four quadrants.
        const [first, last] = this.scanner.findVisibleRowsInOriginColumn(forwardGoalNode);
        this.recordVisibleRows(forwardGoalNode, Math.floor(forwardGoalNode.x), first, last);

        this.scanner.startScanFromGoal(this, forwardGoalNode, first, last);

        this.advanceFrontier(Infinity);
        if (!Number.isFinite(forwardStartNode.g)) return [];
        this.markHeuristicTight(this.graph.getCellFromNode(forwardStartNode), forwardStartNode.g);
        return pathTo(forwardStartNode, false);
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

            // Stop when the requested distance is tight or the arrival is pruned.
            if (canStop?.()) break;
        }
    }

    // Closed nodes have already left OPEN; return min(OPEN.f, SCAN.fLow).
    calculateFrontierLowerBound() {
        return Math.min(this.openHeap.content[0]?.f ?? Infinity, this.scanHeap.content[0]?.fLow ?? Infinity);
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

    // Save confirmed visibility by column and connect the start until it is closed.
    recordVisibleRows(origin, x, first, last) {
        if (this.distanceColumns) this.distanceColumns[x].ranges.push({ origin, first, last });

        const start = this.forwardStartNode;
        if (start.closed || x !== Math.floor(start.x)) return;
        const startY = Math.floor(start.y);
        // Backward h already measures this visible connection to the start.
        if (first <= startY && startY <= last) this.updateParent(origin, start, origin.g + origin.h);
    }

    // Set the distance limit and center bounds for heuristic preparation.
    prepareDistanceBounds(upperBoundDistance) {
        const start = this.forwardStartNode, goal = this.forwardGoalNode;
        this.upperBoundDistance = upperBoundDistance;
        this.width = this.cells.length;
        this.height = this.cells[0].length;

        this.pathBounds = calculateEllipseBounds(start, goal, this.upperBoundDistance, this.width, this.height);

        // Apply initial results once; later confirmations update forward h immediately.
        for (const cell of this.closedCells)
            this.onDistanceBoundUpdate?.(cell, -cell.hTemp - 1, true);
        this.closedCells = null;
    }

    // Finish heuristic preparation within the upper bound and update cell-distance bounds.
    completeDistanceBounds() {
        this.advanceFrontier(this.upperBoundDistance);
        const frontier = this.calculateFrontierLowerBound();

        // Update cell distances only inside the upper-bound rectangle.
        for (let x = this.pathBounds.xMin; x <= this.pathBounds.xMax; x++) {
            const column = this.distanceColumns[x];
            this.updateColumnDistances(column);
            this.updateColumnHeuristics(column, frontier, true);
        }
    }

    // Update column distances and notify forward search; return this cell's tight distance or NaN.
    prepareCellHeuristic(x, y) {
        const column = this.distanceColumns[x];
        if (column.ranges.length) {
            const startedAt = performance.now();
            this.updateColumnDistances(column);
            this.updateColumnHeuristics(column, this.calculateFrontierLowerBound(), true);
            this.graph.backwardRuntime += performance.now() - startedAt;
        }

        const value = this.cells[x][y].hTemp;
        return value < 0 ? -value - 1 : NaN;
    }

    // Resume a cell without tight h within the current distance bound.
    // Return a pruning bound, or null when tight or still awaiting refinement.
    refineHeuristic(x, y, arrivalDistance, upperBoundDistance) {
        const cell = this.cells[x][y];
        const column = this.distanceColumns[x];
        const startLowerBound = this.calculateStartLowerBound(cell);

        const pruningThreshold = Math.min(upperBoundDistance, upperBoundDistance - arrivalDistance + startLowerBound);
        let frontier = this.calculateFrontierLowerBound();

        // Apply new visible connections before using the frontier to confirm tight h.
        if (column.ranges.length) {
            this.updateColumnDistances(column);
            // An infinite UB cannot prune a forward arrival.
            this.updateColumnHeuristics(column, frontier, upperBoundDistance < Infinity);
            if (cell.hTemp < 0) return null;
        }
        else if (this.tryMarkHeuristicTight(cell, frontier)) return null;

        if (frontier >= pruningThreshold - EPS)
            return this.calculatePruningLowerBound(cell, frontier, startLowerBound);

        const tempHeuristic = cell.hTemp;
        const searchLimit = Math.min(pruningThreshold, tempHeuristic > 0 ? tempHeuristic + startLowerBound : Infinity);
        if (!(searchLimit > frontier + EPS)) return null;

        // Check this cell after each step; new routes still update the column in a batch.
        let hasNewConnections = false;
        this.advanceFrontier(searchLimit, () => {
            if (column.ranges.length) {
                this.updateColumnDistances(column);
                hasNewConnections = true;
            }
            frontier = this.calculateFrontierLowerBound();
            return this.tryMarkHeuristicTight(cell, frontier) || frontier >= pruningThreshold - EPS;
        });
        if (hasNewConnections) this.updateColumnHeuristics(column, frontier, upperBoundDistance < Infinity);
        if (cell.hTemp < 0) return null;
        return frontier >= pruningThreshold - EPS ? this.calculatePruningLowerBound(cell, frontier, startLowerBound) : null;
    }

    // Cache backward h: Euclidean distance toward the forward start.
    calculateStartLowerBound(cell) {
        return cell.hStart ||= euclidean(this.forwardStartNode.x, this.forwardStartNode.y, cell.x, cell.y);
    }

    // Apply pending visible ranges to every unresolved row, then discard them.
    updateColumnDistances(column) {
        const bounds = this.pathBounds;
        if (column.x < bounds.xMin || column.x > bounds.xMax) {
            column.ranges.length = 0;
            return;
        }

        const cells = this.cells[column.x];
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
                const cell = cells[y], previous = cell.hTemp;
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
                if (direct) this.markHeuristicTight(cell, tempHeuristic);
                else cell.hTemp = Math.min(previous || Infinity, tempHeuristic);
            }
        }
        column.ranges.length = 0;
    }

    // Mark tight distances and optionally update pruning bounds.
    updateColumnHeuristics(column, frontier, updateBounds) {
        if (column.x < this.pathBounds.xMin || column.x > this.pathBounds.xMax) return;
        const cells = this.cells[column.x];

        for (let y = this.pathBounds.yMin; y <= this.pathBounds.yMax; y++) {
            const cell = cells[y];
            // Direct goal visibility may have already made this distance tight.
            if (!cell.weight || cell.hTemp < 0) continue;

            if (this.tryMarkHeuristicTight(cell, frontier)) continue;
            if (updateBounds) this.onDistanceBoundUpdate?.(cell, this.calculatePruningLowerBound(cell, frontier), false);
        }
    }

    // Confirm this cell once no pending node or scan can improve its distance.
    tryMarkHeuristicTight(cell, frontier) {
        const value = cell.hTemp;
        if (value < 0) return true;
        if (!(value > 0)) return false;

        const tolerance = scaledTolerance(Math.max(value, frontier));
        return value + this.calculateStartLowerBound(cell) <= frontier + tolerance && this.markHeuristicTight(cell, value);
    }

    // Store the tight geometric distance and notify forward search.
    markHeuristicTight(cell, distance) {
        cell.hTemp = -(distance + 1);
        if (this.onDistanceBoundUpdate) this.onDistanceBoundUpdate(cell, distance, true);
        else this.closedCells?.push(cell);
        return true;
    }

    // Bound forward goal distance for a cell still lacking tight h.
    calculatePruningLowerBound(cell, frontier, startLowerBound = this.calculateStartLowerBound(cell)) {
        const distHeuristic = euclidean(cell.x, cell.y, this.forwardGoalNode.x, this.forwardGoalNode.y);
        return Math.max(distHeuristic, frontier - startLowerBound);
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
