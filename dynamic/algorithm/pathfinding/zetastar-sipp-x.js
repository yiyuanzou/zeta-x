const { OpenHeap, MinHeap } = require("../binaryHeap");
const { EPS, euclidean, pathTo, exceedsUpperBound,
    calculateScanCostLowerBound, calculateEllipseBounds, trivialPath } = require("../function");
const { DepartureWindow, calculateEndpointResidenceTime, calculateArrivalTime } = require("../transition-time");
const { scanCenters } = require("../scanning");
const { BackwardSearchController } = require("./backward-search");

// Forward Zeta*-SIPP with configurable backward search.
// Construct a fresh planner after Graph.init() for each search.
class ZetastarSIPPX {
    constructor(graph, speed, { mode, backwardAlgorithm, corner }) {
        this.graph = graph;
        this.stats = graph;
        this.speed = speed;
        this.speedSquared = speed * speed;
        this.backwardSearch = new BackwardSearchController(graph, speed, { mode, backwardAlgorithm, corner });
        this.backwardSearch.onDistanceBoundUpdate = (cell, distance, hReady) => this.updateForwardHeuristic(cell, distance, hReady);
        this.initialUpperBound = Infinity;
        this.pathUpperBound = Infinity;
        this.cornerUsed = false;

        this.openHeap = new OpenHeap();                            // Nodes ordered by gLow + h.
        this.scanHeap = new MinHeap("fLow");                       // Deferred visible ranges.

        // Reuse forbidden departure intervals between transition checks.
        this.departureWindow = new DepartureWindow();

        this.treeNodes = 0;                                        // Distinct forward states reached.
        this.searchSteps = 0;                                      // Forward OPEN pops, including rejected candidates.
        this.sortedElements = 0;                                   // Distinct OPEN nodes and generated SCAN entries.

        // Reuse Graph's candidate pool and reset its record count.
        this.potentialParentPool = graph.potentialParentPool ||=
            new PotentialParentPool(Math.max(4096, graph.cells.length * graph.height * 4));
        this.potentialParentPool.count = 0;
    }

    // Initialize the start state and its four visibility scans.
    init(start, end) {
        const startCell = this.graph.cells[Math.floor(start[0])][Math.floor(start[1])];
        const endCell = this.graph.cells[Math.floor(end[0])][Math.floor(end[1])];
        this.endCell = endCell;

        // Endpoint validation guarantees that the first interval contains time zero.
        const startNode = startCell.nodes[0];

        startNode.g = 0;
        startNode.gLow = 0;
        startNode.closed = true;
        startNode.visited = true;

        this.treeNodes++;
        this.visitCell(startCell);
        startNode.f = startNode.h;
        this.initialLowerBound = startNode.h;

        this.nodeExpansion(startNode, endCell);
        return endCell;
    }

    // Find the earliest feasible arrival at the goal.
    search(start, end) {
        const terminalPath = trivialPath(this.graph, start, end, this.speed);
        if (terminalPath !== null) {
            const bound = terminalPath.length ? 0 : Infinity;
            this.initialUpperBound = this.initialLowerBound = bound;
            return terminalPath;
        }

        // Use a feasible backward path as the initial upper bound.
        if (!this.backwardSearch.init(start, end)) {
            this.initialLowerBound = this.visitCell(this.graph.cells[Math.floor(start[0])][Math.floor(start[1])]);
            return [];
        }
        this.pathUpperBound = this.initialUpperBound = this.backwardSearch.upperBound;

        // Return the optimal corner path when allowed and no waiting is needed.
        if (this.backwardSearch.cornerPath) {
            this.initialLowerBound = this.visitCell(this.graph.cells[Math.floor(start[0])][Math.floor(start[1])]);
            this.cornerUsed = true;
            return this.backwardSearch.cornerPath;
        }
        const endCell = this.init(start, end);

        // Node expansion combines inverted expansion with forward scanning.
        while (this.openHeap.content.length > 0 && this.openHeap.content[0].f < Infinity) {
            const currentNode = this.findNextClosedNode();
            if (currentNode && this.graph.getCellFromNode(currentNode) === endCell)
                return pathTo(currentNode);
            this.nodeExpansion(currentNode, endCell);
        }
        return this.backwardSearch.feasiblePath;
    }

    // Run forward expansion; validateNextNode() handles inverted expansion.
    nodeExpansion(currentNode, endCell) {
        if (currentNode && !this.isPrunedByUpperBound(currentNode))
            this.initScanRange(currentNode, endCell);
        this.forwardScan(endCell);
    }

    // Keep states that can reach the goal at or below the current path bound.
    isPrunedByUpperBound(node, g = node.g) {
        return g + node.hBound > this.pathUpperBound + EPS;
    }

    // Limit exact arrivals by both the node's verified g and the current path bound.
    calculateArrivalLimit(node) {
        return Math.min(node.g, this.pathUpperBound - node.hBound + EPS);
    }

    // Cache the buffered ellipse bounds for this query and upper bound.
    updateScanBounds(origin, endCell) {
        const upperBound = this.pathUpperBound;
        if (origin.scanBounds && origin.scanUpperBound === upperBound) return;

        // Costs are arrival times; waiting can only reduce the available travel distance.
        const distanceBound = (upperBound - origin.g) * this.speed;
        origin.scanBounds = calculateEllipseBounds(origin, endCell, distanceBound,
            this.graph.cells.length, this.graph.height, Math.SQRT2);
        origin.scanUpperBound = upperBound;
    }

    // Initialize the four quadrant scans from a closed node.
    initScanRange(origin, endCell) {
        this.updateScanBounds(origin, endCell);
        for (let quadrant = 0; quadrant < 4; quadrant += 2) {
            // Both horizontal directions share the origin column's visible rows.
            const range = scanCenters(this, origin, 0, Infinity, 0, Infinity, 0, quadrant, endCell, false);
            if (range) scanCenters(this, origin, 1, range.ymax, 0, range.top, 0, quadrant + 1, endCell, true);
        }
    }

    // Process scans with a lower bound no greater than the best OPEN f.
    forwardScan(endCell) {
        while (this.scanHeap.content.length > 0 && (this.openHeap.content.length === 0 ||
            this.scanHeap.content[0].fLow <= this.openHeap.content[0].f)) {
            const range = this.scanHeap.shift();
            this.updateScanBounds(range.origin, endCell);
            scanCenters(this, range.origin, range.deltaX, range.ymax, range.ymin, range.top, range.bottom, range.quadrant, endCell, false);
        }
    }

    // Return true if this range is pruned or must wait behind OPEN.
    deferScan(origin, deltaX, ymax, ymin, top, bottom, quadrant, endCell) {
        let fLow = calculateScanCostLowerBound(origin, deltaX, ymax, ymin, quadrant, this.speed, endCell, 0.5);
        if (fLow !== -1) {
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

    // Prepare timing once per visible cell, then record its reachable interval nodes.
    record(origin, cell, deltaX, deltaY) {
        const nodes = cell.nodes;
        const distanceSquared = deltaX * deltaX + deltaY * deltaY;
        if (nodes.length === 1) {
            const node = nodes[0], availableTime = node.g - origin.g;
            if (node.closed || availableTime <= 0 || distanceSquared >= availableTime * availableTime * this.speedSquared) return;
        }

        // All safe intervals share this connection's travel and endpoint residence times.
        const pathTime = this.graph.baseLowerBound(origin, cell, this.speed, Math.sqrt(distanceSquared));
        const arrivalWithoutWaiting = origin.g + pathTime;
        if (arrivalWithoutWaiting + nodes[0].hBound > this.pathUpperBound + EPS) return;

        const maxGridDistance = Math.max(deltaX, deltaY);
        const endpointResidence = calculateEndpointResidenceTime(pathTime, maxGridDistance);
        const originMaxWait = origin.safeInterval[1] - origin.g - endpointResidence;
        if (originMaxWait <= 0) return;

        const earliestEntryTime = arrivalWithoutWaiting - endpointResidence;
        const latestEntryTime = earliestEntryTime + originMaxWait;
        const adjacent = maxGridDistance <= 1;

        // Skip expired intervals and stop when waiting at the origin cannot reach the next one.
        for (let i = 0; i < nodes.length; i++) {
            const node = nodes[i], safeStart = node.safeInterval[0], safeEnd = node.safeInterval[1];
            if (safeStart >= latestEntryTime) break;
            if (node.closed || safeEnd <= arrivalWithoutWaiting) continue;

            // Check this node's endpoint timing before storing a potential parent.
            const requiredWait = safeStart - earliestEntryTime, minWait = Math.max(0, requiredWait);
            const maxWait = Math.min(originMaxWait, safeEnd - arrivalWithoutWaiting);
            if (minWait >= maxWait) continue;
            const gLow = this.graph.arrivalLowerBound(node, arrivalWithoutWaiting, minWait);
            if (gLow >= node.g || gLow >= safeEnd) continue;

            if (!cell.visited) this.visitCell(cell);
            if (adjacent) {
                const arrivalLimit = this.calculateArrivalLimit(node);
                if (gLow < arrivalLimit) this.recordAdjacentArrival(origin, node, pathTime, requiredWait, maxWait, arrivalLimit);
            }
            else if (!this.isPrunedByUpperBound(node, gLow)) this.addPotentialParent(origin, node, gLow);
        }
    }

    // Evaluate a surviving adjacent connection from its endpoint timing and update OPEN.
    recordAdjacentArrival(origin, node, pathTime, requiredWait, maxWait, arrivalLimit) {
        this.stats.temporalDDA++;
        this.stats.sippGrids += 2;
        const departure = origin.g + Math.max(0, requiredWait + EPS);
        const maxDeparture = Math.min(origin.g + (maxWait - EPS), arrivalLimit - pathTime);
        if (departure >= maxDeparture) return;

        const arrival = departure + pathTime;
        if (arrival >= node.g) return;
        this.updateArrival(origin, node, arrival, pathTime);
        if (arrival < node.gLow) this.updateOpenNodeLowerBound(node, arrival);
    }

    // Convert the backward distance bound to time and update forward nodes.
    // Only tight h changes OPEN priorities.
    updateForwardHeuristic(cell, distance, hReady) {
        const h = this.graph.baseLowerBound(cell, this.backwardSearch.forwardGoal, this.speed, distance);

        // All safe intervals in a cell share the same goal bound.
        if (!hReady && h <= cell.nodes[0].hBound) return;
        for (const node of cell.nodes) {
            node.hBound = h;
            if (!hReady) continue;
            node.hReady = true;
            node.h = h;

            // OPEN nodes are unclosed and have finite arrival bounds.
            if (node.heapIndex >= 0) {
                const previousF = node.f;
                node.f = node.gLow + h;
                if (node.f > previousF) this.openHeap.raiseElement(node);
            }
        }
    }

    // Initialize cell heuristics only if backward updates have not already done so.
    visitCell(cell) {
        cell.visited = true;
        const firstNode = cell.nodes[0];
        if (firstNode.hReady) return firstNode.h;

        const backward = this.backwardSearch;
        const tightHeuristic = backward.usesHeuristic ?
            backward.backwardPlanner.prepareCellHeuristic(Math.floor(cell.x), Math.floor(cell.y)) : NaN;
        const hReady = tightHeuristic >= 0;
        const h = this.graph.baseLowerBound(cell, backward.forwardGoal, this.speed,
            hReady ? tightHeuristic : euclidean(cell.x, cell.y, backward.forwardGoal.x, backward.forwardGoal.y));

        // Reuse callback updates unless decoding the cached distance changes rounding.
        if (firstNode.hReady && firstNode.h === h) return h;
        const hBound = hReady ? h : Math.max(h, firstNode.hBound);
        for (const node of cell.nodes) {
            node.h = h;
            node.hBound = hBound;
            node.hReady = hReady;
        }
        return h;
    }

    // Store a surviving candidate and update OPEN when its lower bound improves.
    addPotentialParent(parent, child, gLow) {

        // The head stores the smallest lower bound; other candidates follow it.
        const pool = this.potentialParentPool;
        const oldHead = child.potentialParentHead;
        const index = pool.add(parent.id, gLow);

        // With no pending parent, child.gLow is its verified g or Infinity.
        if (gLow < child.gLow) {
            pool.next[index] = oldHead;
            child.potentialParentHead = index;
            this.updateOpenNodeLowerBound(child, gLow);
        }
        else {
            pool.next[index] = pool.next[oldHead];
            pool.next[oldHead] = index;
        }
    }

    // Update gLow, then insert the node into OPEN or lower its priority.
    updateOpenNodeLowerBound(node, gLow) {
        node.gLow = gLow;
        node.f = gLow + node.h;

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

    // Refine forward h in OPEN before validating potential parents.
    findNextClosedNode() {
        while (this.openHeap.content.length > 0) {
            const node = this.openHeap.content[0];
            const pruned = this.isPrunedByUpperBound(node, node.gLow);
            if (!pruned && (this.backwardSearch.mode !== "lazy" || node.hReady)) return this.validateNextNode();

            if (pruned || this.backwardSearch.refineHeuristic(Math.floor(node.x), Math.floor(node.y), node.gLow, this.pathUpperBound)) {
                // Pruning leaves this node's OPEN priority unchanged.
                this.openHeap.shift();
                this.searchSteps++;

                // Keep verified arrivals when discarding pending candidates.
                node.f = node.gLow = Infinity;
                node.potentialParentHead = -1;
            }

            // Both refinement and pruning may let a pending scan precede OPEN.
            this.forwardScan(this.endCell);
        }
        return null;
    }

    // Validate potential parents while this node precedes both OPEN and SCAN.
    // Return a closed node, or null if validation discards or requeues it.
    validateNextNode() {
        const node = this.openHeap.shift();
        this.searchSteps++;

        // Check the OPEN candidate before selecting any remaining parents.
        const head = node.potentialParentHead;
        if (head >= 0 && node.gLow < node.g) this.validatePotentialParent(node, head, this.calculateArrivalLimit(node));
        else node.potentialParentHead = -1;

        while (true) {
            const arrivalLimit = this.calculateArrivalLimit(node);
            const hasPendingParents = this.newBestPotentialParentExists(node, arrivalLimit);
            const nextBound = Math.min(this.openHeap.content[0]?.f ?? Infinity, this.scanHeap.content[0]?.fLow ?? Infinity);

            if (hasPendingParents) {
                // Reuse the selected parent's limit while it precedes both queues.
                if (node.f < nextBound) {
                    this.validatePotentialParent(node, node.potentialParentHead, arrivalLimit);
                    continue;
                }
            }
            else if (node.g === Infinity) return null;
            else if (node.f <= nextBound) {
                // With no improving parent left, the verified arrival can be closed.
                node.closed = true;
                return node;
            }

            this.openHeap.push(node);
            return null;
        }
    }

    // Check one potential parent with Temporal DDA and retain an improved arrival.
    validatePotentialParent(node, head, arrivalLimit) {
        const pool = this.potentialParentPool;
        node.potentialParentHead = pool.next[head];
        if (pool.gLow[head] >= arrivalLimit) return;

        const parent = this.graph.nodes[pool.parentId[head]];
        const dx = node.x - parent.x;
        const dy = node.y - parent.y;
        const maxGridDistance = Math.max(Math.abs(dx), Math.abs(dy));

        // Visibility scans supply connections between distinct cells.
        const pathTime = this.graph.baseLowerBound(parent, node, this.speed, Math.sqrt(dx * dx + dy * dy));
        const endpointResidence = calculateEndpointResidenceTime(pathTime, maxGridDistance);
        const arrival = calculateArrivalTime(this, parent, node, pathTime, endpointResidence, arrivalLimit, false);
        if (arrival < node.g) this.updateArrival(parent, node, arrival, pathTime);
    }

    // Save a verified arrival and tighten the path bound when it reaches the goal.
    updateArrival(parent, node, arrival, pathTime) {
        node.g = arrival;
        node.parent = parent;
        node.waitTime = Math.max(0, arrival - (parent.g + pathTime));
        if (node.x === this.endCell.x && node.y === this.endCell.y)
            this.pathUpperBound = Math.min(this.pathUpperBound, arrival);
    }

    // Discard dominated parents and move the best remaining candidate to the head.
    newBestPotentialParentExists(node, arrivalLimit) {
        const pool = this.potentialParentPool;
        let previous = -1, bestPrevious = -1;
        node.gLow = node.g;

        for (let candidate = node.potentialParentHead, next; candidate >= 0; candidate = next) {
            next = pool.next[candidate];
            const candidateGLow = pool.gLow[candidate];

            if (candidateGLow >= arrivalLimit) {
                if (previous < 0) node.potentialParentHead = next;
                else pool.next[previous] = next;
                continue;
            }

            if (candidateGLow < node.gLow) {
                node.gLow = candidateGLow;
                bestPrevious = previous;
            }
            previous = candidate;
        }

        // Move the selected candidate to the head without sorting the list.
        if (bestPrevious >= 0) {
            const best = pool.next[bestPrevious];
            pool.next[bestPrevious] = pool.next[best];
            pool.next[best] = node.potentialParentHead;
            node.potentialParentHead = best;
        }

        node.f = node.gLow + node.h;
        return node.potentialParentHead >= 0;
    }
}

// Shared storage for per-node singly linked potential-parent lists.
class PotentialParentPool {
    constructor(initialCapacity) {
        this.parentId = new Int32Array(initialCapacity);
        this.gLow = new Float64Array(initialCapacity);
        this.next = new Int32Array(initialCapacity);
        this.capacity = initialCapacity;
        this.count = 0;
    }

    // Append one record; the owning node links it through next.
    add(parentId, gLow) {
        const index = this.count++;
        if (index >= this.capacity) {
            this.capacity *= 2;
            for (const key of ["parentId", "gLow", "next"]) {
                const array = new this[key].constructor(this.capacity);
                array.set(this[key]);
                this[key] = array;
            }
        }

        this.parentId[index] = parentId;
        this.gLow[index] = gLow;
        return index;
    }
}

module.exports = { ZetastarSIPPX };
