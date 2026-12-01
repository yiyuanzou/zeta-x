const { euclidean } = require("./function");

// A rectangular grid with 0 for obstacles and finite terrain weights >= 1.
// Search bounds assume minWeight >= 1.
class Graph {
    // Call init() before each query; rebuild the graph if the grid changes.
    constructor(grid) {
        this.height = grid[0].length;
        this.weights = new Float64Array(grid.length * this.height);
        this.backwardStats = { scannedNodes: 0, losChecks: 0 };
        this.nodes = [];                                           // Node grid; weights live only in the flat array.
        this.backwardSearch = null;

        // Use the smallest and largest passable weights to scale the bounds.
        this.minWeight = Infinity;
        this.maxWeight = 0;

        this.losChecks = 0;

        this.cornerMaskNames = ["leftDown", "leftUp", "rightUp", "rightDown", "isCorner"];

        this.initNodes(grid);
        this.initStaticGridGeometry(grid);
    }

    // Build the node grid once; init() resets query state before each search.
    // Store terrain weights and the minimum and maximum among passable cells.
    initNodes(grid) {
        for (let x = 0; x < grid.length; x++) {
            this.nodes[x] = [];
            for (let y = 0; y < grid[x].length; y++) {
                const id = x * this.height + y, weight = grid[x][y];
                this.weights[id] = weight;
                if (weight) {
                    this.minWeight = Math.min(this.minWeight, weight);
                    this.maxWeight = Math.max(this.maxWeight, weight);
                }
                this.nodes[x][y] = new Node(x + 0.5, y + 0.5, id);
            }
        }
    }

    // Build static obstacle masks once. Rebuild the graph if the grid changes.
    initStaticGridGeometry(grid) {
        const width = grid.length, height = this.height;

        // Include the outer vertex row in the four adjacent-cell masks.
        const words = Math.ceil((height + 1) / 32);
        const geometry = this.geometry = { width, height };
        for (const name of this.cornerMaskNames) geometry[name] = new Array(width + 1);

        for (let x = 0; x <= width; x++) {
            const leftColumn = grid[x - 1], rightColumn = grid[x];
            const columns = this.cornerMaskNames.map(() => new Uint32Array(words));
            let leftDown = true, rightDown = true;
            for (let y = 0; y <= height; y++) {
                const word = y >> 5, mask = 1 << (y & 31);
                const leftUp = !leftColumn?.[y], rightUp = !rightColumn?.[y];
                if (leftDown) columns[0][word] |= mask;
                if (leftUp) columns[1][word] |= mask;
                if (rightUp) columns[2][word] |= mask;
                if (rightDown) columns[3][word] |= mask;

                // A vertex with exactly one blocked adjacent cell is an obstacle corner.
                if (leftDown + leftUp + rightUp + rightDown === 1) columns[4][word] |= mask;

                // Reuse the upper cells as lower cells at the next vertex.
                leftDown = leftUp;
                rightDown = rightUp;
            }

            for (let i = 0; i < this.cornerMaskNames.length; i++) geometry[this.cornerMaskNames[i]][x] = columns[i];
        }
    }

    // Return passable centers around an interior obstacle corner.
    getNodesAroundCorner(corner) {
        const nodes = [];
        for (let x = corner.x - 1; x <= corner.x; x++)
            for (let y = corner.y - 1; y <= corner.y; y++) {
                const node = this.nodes[x][y];
                if (this.weights[node.id]) nodes.push(node);
            }
        return nodes;
    }

    // Lower bound for paths that may turn. A* can supply its octile distance.
    // Use half a cell at each endpoint and minWeight for the remaining distance.
    baseLowerBound(node1, node2, distance = euclidean(node1.x, node1.y, node2.x, node2.y)) {
        if (node1 === node2) return 0;
        return distance * this.minWeight + (this.weights[node1.id] + this.weights[node2.id]) / 2 - this.minWeight;
    }

    // Use differences only between tight endpoint heuristics.
    heuristicDifference(node1, node2) {
        return node1.hReady && node2.hReady ?
            Math.abs(node1.hBound - node2.hBound) : 0;
    }

    // Path lower bound for h and region pruning; the route may change direction.
    calculateHeuristic(node1, node2, distance = euclidean(node1.x, node1.y, node2.x, node2.y)) {
        const distHeuristic = this.baseLowerBound(node1, node2, distance);
        return Math.max(distHeuristic, this.heuristicDifference(node1, node2));
    }

    // Lower bound for a fixed straight edge between distinct cell centers.
    // Use exact endpoint lengths and the minimum terrain weight in between.
    // Do not use this straight-edge bound as h for paths that can turn.
    edgeLowerBound(node1, node2, distance = euclidean(node1.x, node1.y, node2.x, node2.y),
        maxGridDistance = Math.max(Math.abs(node2.x - node1.x), Math.abs(node2.y - node1.y))) {
        const endpointLength = distance / (2 * maxGridDistance);
        const terrainCost = this.minWeight * distance +
            (this.weights[node1.id] + this.weights[node2.id] - 2 * this.minWeight) * endpointLength;

        // Geometric heuristic differences cannot exceed minWeight * distance on a visible edge.
        if (this.backwardSearch?.usesGeometricDistances) return terrainCost;
        return Math.max(terrainCost, this.heuristicDifference(node1, node2));
    }

    // Reset query state and statistics before search timing.
    init() {
        this.reset();
        this.scannedNodes = this.losChecks = 0;
        this.backwardStats.scannedNodes = this.backwardStats.losChecks = 0;
        this.backwardTreeNodes = 0;
        this.backwardSearchSteps = 0;
        this.backwardSortedElements = 0;
        this.backwardRuntime = 0;
    }

    // Reset passable nodes; use init() to prepare the full query.
    reset() {
        this.backwardSearch = null;

        for (let x = 0; x < this.nodes.length; x++) {
            for (let y = 0; y < this.height; y++) {
                if (!this.weights[x * this.height + y]) continue;
                this.nodes[x][y].reset();
            }
        }
    }
}

// One search node per grid cell, located at its center.
class Node {
    constructor(x, y, id) {
        this.x = x;
        this.y = y;
        this.id = id;

        // Initialize as floating point for later heuristic updates.
        this.hBound = NaN;
        this.hTemp = NaN;
        this.hStart = NaN;
        this.reset();
    }

    // Clear search state while retaining the node coordinates.
    reset() {
        this.heapIndex = -1;
        this.hTemp = 0;                                           // Raw backward cost; Zeta* encodes tight values as -(cost + 1).
        this.hStart = 0;                                          // Backward heuristic toward the forward start.
        this.hBound = 0;                                          // Forward pruning bound from tight h or the backward frontier.
        this.hReady = false;                                      // hBound is tight under the backward model.
        this.f = Infinity;
        this.g = Infinity;
        this.h = Infinity;                                        // Forward heuristic toward the goal.

        this.scanBounds = null;
        this.scanUpperBound = Infinity;

        this.parent = null;
        this.closed = false;
        this.visited = false;
    }
}

// Read a geometry bit, treating missing columns and negative rows as blocked.
function getColumnBit(column, y) {
    return !column || y < 0 ? 1 : column[y >> 5] >>> (y & 31) & 1;
}

const maskFrom = Array.from({ length: 32 }, (_, bit) => 0xffffffff << bit);
const maskUpTo = Array.from({ length: 32 }, (_, bit) => 0xffffffff >>> (31 - bit));

// Find the next set bit in the inclusive range. Set invert to search for free cells.
function findNextColumnBit(y, end, up, columnA, columnB = null, columnC = null, invert = false) {
    const endWord = end >> 5;
    while (up ? y <= end : y >= end) {
        const word = y >> 5, bit = y & 31;
        // Bitwise OR treats missing words as zero.
        let bits = columnA?.[word] | columnB?.[word] | columnC?.[word];
        if (invert) bits = ~bits;

        let mask = bits & (up ? maskFrom[bit] : maskUpTo[bit]);
        if (word === endWord) mask &= up ? maskUpTo[end & 31] : maskFrom[end & 31];
        if (mask) return (word << 5) + (up ? 31 - Math.clz32(mask & -mask) : 31 - Math.clz32(mask));
        y = up ? (word + 1) << 5 : (word << 5) - 1;
    }
    return Infinity;
}

module.exports = { Graph, getColumnBit, findNextColumnBit };
