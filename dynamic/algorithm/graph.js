const { EPS, euclidean } = require("./function");

// A rectangular grid with 0 for obstacles and 1 for free cells.
class Graph {
    // Call init() before each query; rebuild the graph if the grid changes.
    constructor(grid) {
        this.height = grid[0].length;
        this.backwardStats = { scannedNodes: 0, losChecks: 0 };
        this.cells = [];
        this.nodes = [];

        // Each Graph supports one search at a time and reuses its candidate buffers.
        this.potentialParentPool = null;

        this.cornerMaskNames = ["leftDown", "leftUp", "rightUp", "rightDown", "isCorner"];

        this.initCells(grid);
        this.initStaticGridGeometry(grid);
    }

    // Build the cell grid once; init() resets query state before each search.
    initCells(grid) {
        for (let x = 0; x < grid.length; x++) {
            this.cells[x] = [];
            for (let y = 0; y < grid[x].length; y++)
                this.cells[x][y] = new Cell(x + 0.5, y + 0.5, grid[x][y]);
        }
    }

    // Build static obstacle masks once. Rebuild the graph if the grid changes.
    // Dynamic risk intervals are separate and can be reset between searches.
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
    getCornerCells(corner) {
        const cells = [];
        for (let x = corner.x - 1; x <= corner.x; x++)
            for (let y = corner.y - 1; y <= corner.y; y++) {
                const cell = this.cells[x][y];
                if (cell.weight) cells.push(cell);
            }
        return cells;
    }

    // Travel-time lower bound without waiting. SIPP can supply its octile distance.
    // With the default distance, this is also the duration of a straight transition.
    baseLowerBound(node1, node2, speed, distance = euclidean(node1.x, node1.y, node2.x, node2.y)) {
        return distance / speed;
    }

    // Bound arrival using the minimum endpoint wait; intermediate risks are checked later.
    // Keep the bound below rounded endpoint timing without preceding the safe interval.
    arrivalLowerBound(node, arrivalWithoutWaiting, minWait) {
        return Math.max(arrivalWithoutWaiting, node.safeInterval[0], arrivalWithoutWaiting + minWait - EPS);
    }

    // The scenario supplies sorted, disjoint risk intervals with both endpoints included.
    initNodes(cell, nodeCount) {
        const riskInterval = cell.riskInterval;
        let safeStart = 0;

        for (let i = 0; i <= riskInterval.length; i += 2) {
            const safeEnd = i < riskInterval.length ? riskInterval[i] : Infinity;
            let node = cell.nodes[i / 2];
            if (node) node.reset(nodeCount, safeStart, safeEnd);
            else node = cell.nodes[i / 2] = new Node(cell, nodeCount, safeStart, safeEnd);

            this.nodes[nodeCount++] = node;
            safeStart = riskInterval[i + 1];
        }

        cell.nodes.length = riskInterval.length / 2 + 1;
        return nodeCount;
    }

    // Rebuild safe intervals and reset query statistics before search timing.
    init() {
        this.reset();
        this.scannedNodes = this.sippGrids = this.losChecks = this.temporalDDA = 0;
        this.backwardStats.scannedNodes = this.backwardStats.losChecks = 0;
        this.backwardTreeNodes = 0;
        this.backwardSearchSteps = 0;
        this.backwardSortedElements = 0;
        this.backwardRuntime = 0;
    }

    // Reset passable cells; use init() to prepare the full query.
    reset() {
        let nodeCount = 0;
        for (let x = 0; x < this.cells.length; x++) {
            for (let y = 0; y < this.cells[x].length; y++) {
                const cell = this.cells[x][y];
                if (!cell.weight) continue;
                cell.visited = false;
                cell.hTemp = 0;
                cell.hStart = 0;
                nodeCount = this.initNodes(cell, nodeCount);
            }
        }
        this.nodes.length = nodeCount;
    }

    // Reuse passable cells' risk arrays when loading another obstacle scenario.
    resetIntervals() {
        for (let x = 0; x < this.cells.length; x++)
            for (let y = 0; y < this.cells[x].length; y++)
                if (this.cells[x][y].weight) this.cells[x][y].riskInterval.length = 0;
    }

    // Return the cell containing this forward node's center.
    getCellFromNode(node) {
        return this.cells[Math.floor(node.x)][Math.floor(node.y)];
    }
}

// One grid cell owns its risk intervals and per-search safe-interval nodes.
class Cell {
    constructor(x, y, weight) {
        this.x = x;
        this.y = y;
        this.weight = weight;
        this.riskInterval = [];
        this.nodes = [];
        this.visited = false;
        this.hTemp = 0;                                           // Raw backward cost; Zeta* encodes tight values as -(cost + 1).
        this.hStart = 0;                                          // Backward heuristic toward the forward start.
    }
}

// One node represents arrival within one cell's safe interval.
class Node {
    constructor(cell, id, safeStart, safeEnd) {
        this.x = cell.x;
        this.y = cell.y;
        this.safeInterval = [safeStart, safeEnd];
        this.reset(id, safeStart, safeEnd);
    }

    // Reset search state while retaining the node and its interval array.
    reset(id, safeStart, safeEnd) {
        this.f = Infinity;
        this.g = Infinity;
        this.h = 0;                                               // Forward heuristic toward the goal.
        this.visited = false;
        this.closed = false;
        this.parent = null;
        this.heapIndex = -1;

        this.scanBounds = null;
        this.scanUpperBound = Infinity;

        this.id = id;
        this.safeInterval[0] = safeStart;
        this.safeInterval[1] = safeEnd;
        this.gLow = Infinity;                                      // Best pending arrival lower bound.
        this.hBound = 0;                                           // Forward pruning bound, including the base heuristic.
        this.hReady = false;                                       // hBound is tight under the backward model.
        this.waitTime = 0;
        this.potentialParentHead = -1;                             // Head index in the potential-parent list.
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
