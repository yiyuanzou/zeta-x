const { pathTo, trivialPath } = require("../../function");
const { OpenHeap } = require("../../binaryHeap");

// A* on the terrain-weighted eight-neighbor graph.
class AstarW {
    constructor(graph) {
        this.graph = graph;
        this.neighborOffsets = [
            [-1, 0], [1, 0], [0, -1], [0, 1],
            [-1, -1], [1, -1], [-1, 1], [1, 1]
        ];
        this.stats = graph;
        this.initialUpperBound = Infinity;
        this.openHeap = new OpenHeap();

        this.treeNodes = 0;                                        // Distinct forward states reached.
        this.searchSteps = 0;                                      // Nodes removed from OPEN.
        this.sortedElements = 0;                                   // Distinct nodes inserted into OPEN.
    }

    // Initialize search after Graph.init().
    init(start, end) {
        const startNode = this.graph.nodes[Math.floor(start[0])][Math.floor(start[1])];
        const endNode = this.graph.nodes[Math.floor(end[0])][Math.floor(end[1])];

        startNode.g = 0;
        startNode.h = this.calculateHeuristic(startNode, endNode);
        startNode.f = startNode.h;
        this.initialLowerBound = startNode.h;

        this.openHeap.push(startNode);
        startNode.visited = true;
        this.treeNodes++;
        this.sortedElements++;

        return endNode;
    }

    // Close nodes in increasing f order until the goal is reached.
    search(start, end) {
        const terminalPath = trivialPath(this.graph, start, end);
        if (terminalPath !== null) {
            const bound = terminalPath.length ? 0 : Infinity;
            this.initialUpperBound = this.initialLowerBound = bound;
            return terminalPath;
        }

        const endNode = this.init(start, end);

        while (this.openHeap.content.length > 0) {
            const currentNode = this.openHeap.shift();
            this.searchSteps++;
            currentNode.closed = true;

            if (currentNode === endNode)
                return pathTo(endNode);

            this.forwardExpansion(currentNode, endNode);
        }
        return [];
    }

    // Visit legal neighbors directly, without allocating a candidate list.
    forwardExpansion(currentNode, endNode) {
        const x = Math.floor(currentNode.x), y = Math.floor(currentNode.y);
        const { nodes, weights, height } = this.graph;
        let scanned = 0;
        for (const [dx, dy] of this.neighborOffsets) {
            const neighbor = nodes[x + dx]?.[y + dy];
            if (!neighbor) continue;
            scanned++;
            if (!weights[neighbor.id] || neighbor.closed) continue;

            // A diagonal cannot pass between two blocked side cells.
            if (dx && dy && !weights[(x + dx) * height + y] && !weights[x * height + y + dy]) continue;
            this.updateParent(currentNode, neighbor, endNode, dx && dy ? Math.SQRT2 : 1);
        }
        this.stats.scannedNodes += scanned;
    }

    // Cache the goal estimate on first improvement; later updates only decrease g.
    updateParent(currentNode, neighbor, endNode, distance) {
        const [parent, g] = this.findParent(currentNode, neighbor, distance);
        if (g >= neighbor.g) return;

        const wasInOpen = neighbor.g !== Infinity;

        neighbor.parent = parent;
        if (neighbor.h === Infinity)
            neighbor.h = this.calculateHeuristic(neighbor, endNode);
        neighbor.g = g;
        neighbor.f = g + neighbor.h;
        if (wasInOpen) this.openHeap.sortElement(neighbor);
        else {
            this.openHeap.push(neighbor);
            neighbor.visited = true;
            this.treeNodes++;
            this.sortedElements++;
        }
    }

    // Return the adjacent parent and the resulting cost to the neighbor.
    findParent(currentNode, neighbor, distance) {
        return [currentNode, currentNode.g + this.calculateAdjacentCost(currentNode, neighbor, distance)];
    }

    // An adjacent step spends half its length in each endpoint cell.
    calculateAdjacentCost(node1, node2, distance) {
        return (this.graph.weights[node1.id] + this.graph.weights[node2.id]) * distance / 2;
    }

    // Use octile distance for an eight-neighbor terrain-cost lower bound.
    calculateHeuristic(node1, node2) {
        const dx = Math.abs(node1.x - node2.x);
        const dy = Math.abs(node1.y - node2.y);
        const distance = dx > dy ? dx + (Math.SQRT2 - 1) * dy : dy + (Math.SQRT2 - 1) * dx;
        return this.graph.baseLowerBound(node1, node2, distance);
    }
}

module.exports = { AstarW };
