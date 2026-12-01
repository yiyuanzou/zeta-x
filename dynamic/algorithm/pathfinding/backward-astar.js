const { OpenHeap } = require("../binaryHeap");
const { euclidean, pathTo } = require("../function");

// Resumable backward A* on the eight-neighbor cell-center graph.
// Cell hTemp stores cost from the forward goal; hStart bounds cost to the forward start.
// Forward heuristics convert these distance bounds to time.
class AstarBackwardSearch {
    constructor(graph, collectHeuristicData) {
        this.graph = graph;
        // Hold initial tight results until the controller has prepared its bounds.
        this.closedCells = collectHeuristicData ? [] : null;

        // Convert eight-neighbor distances to any-angle lower bounds (Bailey et al., 2021, Thm. 7).
        this.gridStretch = 2 / Math.sqrt(2 + Math.SQRT2);
        this.onDistanceBoundUpdate = null;

        this.neighborOffsets = [
            [-1, -1], [-1, 0], [-1, 1], [0, -1],
            [0, 1], [1, -1], [1, 0], [1, 1]
        ];
    }

    // Seed the backward frontier, then find an initial route to the start.
    searchStaticPath(start, goal) {
        this.forwardStart = start;
        this.forwardGoal = goal;
        this.width = this.graph.cells.length;
        this.height = this.graph.height;

        // Keep backward OPEN state separate from the graph's forward nodes.
        this.backwardNodes = new Array(this.width * this.height);
        this.openHeap = new OpenHeap();

        const forwardStartNode = this.initNode(Math.floor(start[0]), Math.floor(start[1]));
        const forwardGoalNode = this.initNode(Math.floor(goal[0]), Math.floor(goal[1]));
        const goalCell = this.graph.cells[forwardGoalNode.gridX][forwardGoalNode.gridY];
        goalCell.hTemp = 0;
        forwardGoalNode.f = goalCell.hStart;
        this.openHeap.push(forwardGoalNode);

        this.graph.backwardTreeNodes++;
        this.graph.backwardSortedElements++;

        this.advanceFrontier(Infinity, forwardStartNode);
        return forwardStartNode.closed ? pathTo(forwardStartNode, false) : [];
    }

    // Save the cutoff and apply initial tight results before forward search.
    prepareDistanceBounds(upperBoundDistance) {
        this.upperBoundDistance = upperBoundDistance;
        for (const cell of this.closedCells)
            this.onDistanceBoundUpdate?.(cell, this.calculateForwardHeuristic(cell), true);
        this.closedCells = null;
    }

    // Prepare this cell's forward distance heuristic from closed A* state, or return NaN.
    prepareCellHeuristic(x, y) {
        const node = this.backwardNodes[x * this.height + y];
        return node?.closed ? this.calculateForwardHeuristic(this.graph.cells[x][y]) : NaN;
    }

    // Convert a closed cell's raw eight-neighbor distance to a forward distance bound.
    calculateForwardHeuristic(cell) {
        return Math.max(cell.hTemp / this.gridStretch,
            euclidean(cell.x, cell.y, this.forwardGoal[0], this.forwardGoal[1]));
    }

    // Finish heuristic preparation within the scaled distance bound and update remaining bounds.
    completeDistanceBounds() {
        this.advanceFrontier(this.gridStretch * this.upperBoundDistance);
        const frontier = this.calculateFrontierLowerBound();
        for (let x = 0; x < this.graph.cells.length; x++)
            for (let y = 0; y < this.graph.cells[x].length; y++) {
                const cell = this.graph.cells[x][y];
                if (!cell.weight) continue;
                if (!this.backwardNodes[x * this.height + y]?.closed)
                    this.onDistanceBoundUpdate?.(cell, this.calculatePruningLowerBound(cell, frontier), false);
            }
    }

    // Resume until this cell is closed or its arrival exceeds the current path bound.
    // Return null for a closed cell, or a distance lower bound for pruning.
    refineHeuristic(x, y, arrivalDistance, upperBoundDistance) {
        const requestedNode = this.initNode(x, y);
        const cell = this.graph.cells[x][y], startLowerBound = cell.hStart;
        const searchLimit = this.gridStretch * (upperBoundDistance - arrivalDistance) + startLowerBound;
        this.advanceFrontier(searchLimit, requestedNode);
        if (requestedNode.closed) return null;
        return this.calculatePruningLowerBound(cell, this.calculateFrontierLowerBound(), startLowerBound);
    }

    // Bound forward goal distance for a cell not yet closed by backward A*.
    calculatePruningLowerBound(cell, frontier, startLowerBound = this.calculateStartLowerBound(cell)) {
        const distHeuristic = euclidean(cell.x, cell.y, this.forwardGoal[0], this.forwardGoal[1]);
        return Math.max(distHeuristic, (frontier - startLowerBound) / this.gridStretch);
    }

    // Create backward cell state on first use, separately from forward nodes.
    initNode(x, y) {
        const index = x * this.height + y;
        if (!this.backwardNodes[index]) {
            const cell = this.graph.cells[x][y];
            cell.hTemp = Infinity;
            this.calculateStartLowerBound(cell);
            this.backwardNodes[index] = new BackwardNode(x, y);
        }
        return this.backwardNodes[index];
    }

    // Cache backward h: the eight-neighbor distance toward the forward start.
    calculateStartLowerBound(cell) {
        if (cell.hStart) return cell.hStart;
        const dx = Math.abs(cell.x - this.forwardStart[0]), dy = Math.abs(cell.y - this.forwardStart[1]);
        return cell.hStart = dx > dy ? dx + (Math.SQRT2 - 1) * dy : dy + (Math.SQRT2 - 1) * dx;
    }

    // Return backward OPEN.f_min in distance units, or Infinity when OPEN is empty.
    calculateFrontierLowerBound() {
        return this.openHeap.content[0]?.f ?? Infinity;
    }

    // Resume backward A* until the requested cell is expanded or OPEN reaches the distance limit.
    // Leave nodes at the limit in OPEN for later refinement.
    advanceFrontier(searchLimit, requestedNode = null) {
        while (this.calculateFrontierLowerBound() < searchLimit) {
            const node = this.openHeap.shift();
            this.graph.backwardSearchSteps++;
            node.closed = true;
            const cell = this.graph.cells[node.gridX][node.gridY];
            if (this.onDistanceBoundUpdate)
                this.onDistanceBoundUpdate(cell, this.calculateForwardHeuristic(cell), true);
            else this.closedCells?.push(cell);

            this.nodeExpansion(node, cell.hTemp);
            if (node === requestedNode) return;
        }
    }

    // Relax the eight neighboring cells after closing a backward node.
    nodeExpansion(node, cost) {
        const cells = this.graph.cells;
        let scanned = 0;
        for (const [dx, dy] of this.neighborOffsets) {
            const x = node.gridX + dx, y = node.gridY + dy;
            if (x < 0 || y < 0 || x >= this.width || y >= this.height) continue;
            scanned++;
            let next = this.backwardNodes[x * this.height + y];

            // Only an improving arrival needs a static traversal check.
            const cell = cells[x][y];
            const g = cost + (dx && dy ? Math.SQRT2 : 1);
            if (next && g >= cell.hTemp || !cell.weight) continue;

            // A diagonal cannot pass between two blocked side cells.
            if (dx && dy && !cells[node.gridX][y].weight && !cells[x][node.gridY].weight) continue;
            if (next?.closed) continue;

            next ||= this.initNode(x, y);
            cell.hTemp = g;
            next.f = g + cell.hStart;
            next.parent = node;
            if (next.heapIndex < 0) {
                this.openHeap.push(next);
                this.graph.backwardTreeNodes++;
                this.graph.backwardSortedElements++;
            }
            else this.openHeap.sortElement(next);
        }
        this.graph.backwardStats.scannedNodes += scanned;
    }
}

// Backward cell-center state, including the parent used to reconstruct the static path.
class BackwardNode {
    constructor(x, y) {
        this.gridX = x;
        this.gridY = y;
        this.x = x + 0.5;
        this.y = y + 0.5;
        this.f = Infinity;
        this.closed = false;
        this.parent = null;
        this.heapIndex = -1;
    }
}

module.exports = { AstarBackwardSearch };
