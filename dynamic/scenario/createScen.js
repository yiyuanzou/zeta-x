const fs = require("fs");

const { ZetastarSIPPX } = require("../algorithm/pathfinding/zetastar-sipp-x");
const { SIPP } = require("../algorithm/pathfinding/baseline/sipp");
const { traceGridTransition } = require("../algorithm/transition-time");
const { EPS, euclidean, sortedIndex } = require("../algorithm/function");

// Use scenarios from the front of the list for obstacles and from the back for queries.
// Smaller obstacle counts reuse trajectories and queries verified at the maximum count.
function createScen(cacheFilePath, scenarios, graph, requestedDynamicObs, dynamicObsMax, speed, queryCount) {
    graph.resetIntervals();

    let cache;
    if (fs.existsSync(cacheFilePath)) {
        cache = JSON.parse(fs.readFileSync(cacheFilePath, "utf8"));
    } else {
        cache = generateScenarios(scenarios, graph, dynamicObsMax, speed, queryCount);
        fs.writeFileSync(cacheFilePath, JSON.stringify(cache));
        graph.resetIntervals();
    }

    const obstacles = cache.obstacles;
    const actualDynamicObs = Math.min(requestedDynamicObs, obstacles.length);
    for (let i = 0; i < actualDynamicObs; i++)
        addObstacleRiskIntervals(graph, obstacles[i].path, obstacles[i].speed);

    return { queries: cache.queries, dynamicObs: actualDynamicObs };
}

// Generate obstacle trajectories first, then select queries that remain feasible.
function generateScenarios(scenarios, graph, dynamicObsMax, speed, queryCount) {
    const obstacles = [];
    let nextScenarioIndex = 0;

    while (obstacles.length < dynamicObsMax && nextScenarioIndex < scenarios.length) {
        const scenarioIndex = nextScenarioIndex++;
        const query = scenarios[scenarioIndex];
        if (!isValidQuery(query, graph, speed)) continue;

        graph.init();
        const planner = new ZetastarSIPPX(graph, speed, { mode: "lazy", backwardAlgorithm: "zetastar", corner: false });
        const path = searchQuery(query, planner);
        if (path.length < 2) continue;

        // Copy path data before the next query resets the Graph nodes.
        const obstacle = { id: obstacles.length, scenarioIndex, speed, path: path.map(node => [node.x, node.y, node.waitTime]) };
        obstacles.push(obstacle);
        addObstacleRiskIntervals(graph, obstacle.path, obstacle.speed);
    }

    // Use SIPP to find feasible queries; every smaller obstacle prefix reuses them.
    const queries = [];
    for (let i = scenarios.length - 1; i >= nextScenarioIndex && queries.length < queryCount; i--) {
        const query = scenarios[i];
        if (!isValidQuery(query, graph, speed)) continue;

        graph.init();
        const planner = new SIPP(graph, speed);
        if (searchQuery(query, planner).length < 2) continue;

        queries.push({ ...query, scenarioIndex: i });
    }

    queries.reverse();

    return { speed, dynamicObsMax, nextScenarioIndex, obstacles, queries };
}

// Convert scenario grid coordinates to cell centers and run the supplied planner.
function searchQuery(query, planner) {
    const start = [query.start[0] + 0.5, query.start[1] + 0.5];
    const end = [query.end[0] + 0.5, query.end[1] + 0.5];
    return planner.search(start, end);
}

// A benchmark starts at time zero and must move to a different free cell.
function isValidQuery(query, graph, speed) {
    const startX = Math.floor(query.start[0]), startY = Math.floor(query.start[1]);
    const endX = Math.floor(query.end[0]), endY = Math.floor(query.end[1]);
    if (startX === endX && startY === endY) return false;

    const start = graph.cells[startX]?.[startY], end = graph.cells[endX]?.[endY];
    if (!start?.weight || !end?.weight) return false;

    // Leaving a cell center takes at least half a cell, even without waiting.
    const firstRiskStart = start.riskInterval.length ? start.riskInterval[0] : Infinity;
    if (firstRiskStart <= 0.5 / speed + EPS) return false;

    return true;
}

// Fixed spatial clearance, converted to time at the obstacle speed.
const riskDistanceBuffer = 1;

// Add risks from an obstacle's waits and movement, with clearance around each segment.
function addObstacleRiskIntervals(graph, path, speed) {
    const riskTimeBuffer = riskDistanceBuffer / speed;
    let startTime = 0;

    for (let i = 1; i < path.length; i++) {
        const previous = path[i - 1];
        const current = path[i];

        // Waiting occupies the previous waypoint's cell before this segment begins.
        if (current[2] > 0) {
            const cell = graph.cells[Math.floor(previous[0])][Math.floor(previous[1])];
            addRiskInterval(cell, startTime, startTime + current[2]);
            startTime += current[2];
        }

        // Mark every grid cell traversed by the moving obstacle.
        const pathTime = euclidean(previous[0], previous[1], current[0], current[1]) / speed;
        const trace = traceGridTransition(previous[0], previous[1], current[0], current[1], pathTime, graph.cells, graph);

        for (const crossedCell of trace) {
            const cell = graph.cells[crossedCell.x][crossedCell.y];
            addRiskInterval(cell, Math.max(0, crossedCell.entryTime + startTime - riskTimeBuffer),
                crossedCell.exitTime + startTime + riskTimeBuffer);
        }

        startTime += pathTime;
    }
}

// Merge a closed risk interval with any overlapping or touching intervals.
function addRiskInterval(cell, start, end) {
    const intervals = cell.riskInterval;
    let first = sortedIndex(intervals, start);

    // An odd insertion index places start inside an existing risk interval.
    if (first % 2) start = intervals[--first];

    let last = first;
    while (last < intervals.length && intervals[last] <= end) {
        end = Math.max(end, intervals[last + 1]);
        last += 2;
    }

    intervals.splice(first, last - first, start, end);
}

module.exports = { createScen };
