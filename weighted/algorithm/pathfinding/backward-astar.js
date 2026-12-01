const { OpenHeap } = require("../binaryHeap");

// Resumable backward A* on the terrain-weighted eight-neighbor graph.
// Node hTemp stores cost from the forward goal; hStart bounds cost to the forward start.
// BackwardSearchController handles modes, scaling and forward heuristics.
class AstarBackwardSearch {
    constructor(graph, collectHeuristicData) {
        this.graph = graph;
        // Hold initial tight results until the controller has prepared its bounds.
        this.closedNodes = collectHeuristicData ? [] : null;
        this.onDistanceBoundUpdate = null;

        this.neighborOffsets = [
            [-1, -1], [-1, 0], [-1, 1], [0, -1],
            [0, 1], [1, -1], [1, 0], [1, 1]
        ];
    }

    // Seed the backward frontier, then find an initial route to the start.
    searchStaticPath(startNode, goalNode) {
        this.startNode = startNode;

        // Keep backward OPEN state separate from the graph's forward nodes.
        this.backwardNodes = new Array(this.graph.weights.length);
        this.openHeap = new OpenHeap();

        this.updateNodeCost(goalNode, 0);
        this.advance(this.startNode.id, Infinity);
    }

    // An eight-neighbor route is already a legal weighted center path.
    calculateUpperBound() {
        return this.startNode.hTemp;
    }

    // Unseen nodes are undefined, OPEN nodes have a heap object, and closed nodes are null.
    isClosed(id) {
        return this.backwardNodes[id] === null;
    }

    // Cache backward h: the eight-neighbor cost bound toward the forward start.
    calculateStartLowerBound(node) {
        if (node.hStart) return node.hStart;
        const dx = Math.abs(node.x - this.startNode.x), dy = Math.abs(node.y - this.startNode.y);
        const distance = dx > dy ? dx + (Math.SQRT2 - 1) * dy : dy + (Math.SQRT2 - 1) * dx;
        return node.hStart = this.graph.minWeight * distance;
    }

    // Return backward OPEN.f_min in cost units, or Infinity when OPEN is empty.
    calculateFrontierLowerBound() {
        return this.openHeap.content[0]?.f ?? Infinity;
    }

    // Save an improved backward cost and insert or update the node in OPEN.
    updateNodeCost(node, cost) {
        const id = node.id;
        let backwardNode = this.backwardNodes[id];
        if (backwardNode && cost >= node.hTemp) return;
        node.hTemp = cost;

        if (!backwardNode) {
            backwardNode = this.backwardNodes[id] = new BackwardNode(id, cost + this.calculateStartLowerBound(node));
            this.openHeap.push(backwardNode);

            this.graph.backwardTreeNodes++;
            this.graph.backwardSortedElements++;
        }
        else {
            backwardNode.f = cost + node.hStart;
            this.openHeap.sortElement(backwardNode);
        }
    }

    // Resume backward A* until the requested node is expanded; -1 has no target.
    // Pause at searchLimit; only searchCutoff or an empty OPEN completes preparation.
    advance(requestedNodeId, searchCutoff, searchLimit = searchCutoff) {
        const { nodes, height } = this.graph;
        while (this.calculateFrontierLowerBound() < searchLimit) {
            const id = this.openHeap.shift().id, x = Math.floor(id / height), y = id % height;
            const node = nodes[x][y];
            this.backwardNodes[id] = null;
            this.graph.backwardSearchSteps++;
            if (this.onDistanceBoundUpdate) this.onDistanceBoundUpdate(node, node.hTemp, true);
            else this.closedNodes?.push(node);

            this.nodeExpansion(node, x, y);
            if (id === requestedNodeId) break;
        }
        return this.calculateFrontierLowerBound() >= searchCutoff;
    }

    // Relax the eight neighboring nodes after closing a backward node.
    nodeExpansion(node, x, y) {
        const { nodes, weights, height } = this.graph;
        const cost = node.hTemp, weight = weights[node.id];
        let scanned = 0;
        for (const [dx, dy] of this.neighborOffsets) {
            const nextX = x + dx, nextY = y + dy;
            if (nextX < 0 || nextX >= nodes.length || nextY < 0 || nextY >= height) continue;
            scanned++;
            const neighborId = nextX * height + nextY, neighborWeight = weights[neighborId];
            if (!neighborWeight || this.isClosed(neighborId)) continue;

            // A diagonal cannot pass between two blocked side cells.
            if (dx && dy && !weights[nextX * height + y] && !weights[x * height + nextY]) continue;
            const edgeCost = (weight + neighborWeight) * (dx && dy ? Math.SQRT2 : 1) / 2;
            this.updateNodeCost(nodes[nextX][nextY], cost + edgeCost);
        }
        this.graph.backwardStats.scannedNodes += scanned;
    }
}

// Backward OPEN state; the graph node retains hTemp after this state is discarded.
class BackwardNode {
    constructor(id, f) {
        this.id = id;
        this.f = f;
        this.heapIndex = -1;
    }
}

module.exports = { AstarBackwardSearch };
