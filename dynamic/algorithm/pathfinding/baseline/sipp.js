const { OpenHeap } = require("../../binaryHeap");
const { pathTo, trivialPath } = require("../../function");
const { calculateEndpointWaitWindow } = require("../../transition-time");

// Safe-Interval Path Planning.
class SIPP {
    constructor(graph, speed) {
        this.graph = graph;
        this.stats = graph;
        this.speed = speed;
        this.initialUpperBound = Infinity;
        this.openHeap = new OpenHeap();                            // Indexed decrease-key for OPEN.
        this.neighborOffsets = [
            [-1, 0], [1, 0], [0, -1], [0, 1],
            [-1, -1], [1, -1], [-1, 1], [1, 1]
        ];

        this.treeNodes = 0;                                        // Distinct forward states reached.
        this.searchSteps = 0;                                      // Forward OPEN pops.
        this.sortedElements = 0;                                   // Distinct nodes inserted into OPEN.
    }

    // Initialize search after Graph.init().
    init(start, end) {
        const startCell = this.graph.cells[Math.floor(start[0])][Math.floor(start[1])];
        const endCell = this.graph.cells[Math.floor(end[0])][Math.floor(end[1])];

        this.visitCell(startCell, endCell);

        // Endpoint validation guarantees that the first interval contains time zero.
        const startNode = startCell.nodes[0];

        startNode.g = 0;
        startNode.f = startNode.h;
        this.initialLowerBound = startNode.h;
        startNode.visited = true;
        this.openHeap.push(startNode);
        this.treeNodes++;
        this.sortedElements++;

        return endCell;
    }

    // Expand the verified arrival with the lowest f in OPEN.
    search(start, end) {
        const terminalPath = trivialPath(this.graph, start, end, this.speed);
        if (terminalPath !== null) {
            const bound = terminalPath.length ? 0 : Infinity;
            this.initialUpperBound = this.initialLowerBound = bound;
            return terminalPath;
        }

        const endCell = this.init(start, end);

        while (this.openHeap.content.length > 0 && this.openHeap.content[0].f < Infinity) {
            const currentNode = this.openHeap.shift();
            this.searchSteps++;

            currentNode.closed = true;
            const currentCell = this.graph.getCellFromNode(currentNode);

            if (currentCell === endCell)
                return pathTo(currentNode);

            this.nodeExpansion(currentNode, currentCell, endCell);
        }

        return [];
    }

    // Visit legal neighbors directly, without allocating a candidate list.
    nodeExpansion(currentNode, currentCell, endCell) {
        const x = Math.floor(currentCell.x), y = Math.floor(currentCell.y);
        const cells = this.graph.cells;
        let scanned = 0;
        for (const [dx, dy] of this.neighborOffsets) {
            const neighbor = cells[x + dx]?.[y + dy];
            if (!neighbor) continue;
            scanned++;
            if (!neighbor.weight) continue;

            // A diagonal cannot pass between two blocked side cells.
            if (dx && dy && !cells[x][y + dy].weight && !cells[x + dx][y].weight) continue;
            if (!neighbor.visited) this.visitCell(neighbor, endCell);
            if (neighbor.nodes.every(node => node.closed)) continue;
            this.updateNeighbor(currentNode, neighbor, dx && dy ? Math.SQRT2 : 1);
        }
        this.stats.scannedNodes += scanned;
    }

    // Initialize the shared heuristic for all safe intervals in this cell.
    visitCell(cell, endCell) {
        cell.visited = true;
        const h = this.calculateHeuristic(cell, endCell);
        for (const node of cell.nodes) node.h = h;
    }

    // Update the neighbor's safe intervals through this parent.
    updateNeighbor(parent, cell, distance) {
        const pathTime = this.graph.baseLowerBound(parent, cell, this.speed, distance);
        for (const node of cell.nodes)
            if (!node.closed && node.parent !== parent) this.updateParent(parent, node, pathTime);
    }

    // Verify waiting time through this parent and update OPEN if the arrival improves.
    updateParent(parent, node, pathTime) {
        // Skip timing checks when even zero waiting cannot improve the arrival.
        if (parent.g + pathTime >= node.g) return;

        const waitTime = this.calculateWaitTime(parent, node, pathTime);
        const g = parent.g + waitTime + pathTime;

        if (g >= node.g) return;

        node.parent = parent;
        node.g = g;
        node.waitTime = waitTime;
        node.f = node.g + node.h;
        if (!node.visited) {
            node.visited = true;
            this.openHeap.push(node);
            this.treeNodes++;
            this.sortedElements++;
        }
        else this.openHeap.sortElement(node);
    }

    // Adjacent centers cross their shared boundary halfway through the transition.
    calculateWaitTime(parent, target, pathTime) {
        this.stats.sippGrids += 2;
        const residence = pathTime / 2;
        const { maxWait, waitTime } = calculateEndpointWaitWindow(parent.safeInterval[1] - parent.g - residence,
            target.safeInterval[1] - parent.g - pathTime, parent.g + residence, target.safeInterval[0]);
        if (waitTime >= maxWait) return Infinity;
        return waitTime;
    }

    // Use octile distance for an eight-neighbor travel-time lower bound.
    calculateHeuristic(node1, node2) {
        const dx = Math.abs(node1.x - node2.x);
        const dy = Math.abs(node1.y - node2.y);
        const distance = dx > dy ? dx + (Math.SQRT2 - 1) * dy : dy + (Math.SQRT2 - 1) * dx;
        return this.graph.baseLowerBound(node1, node2, this.speed, distance);
    }
}

module.exports = { SIPP };
