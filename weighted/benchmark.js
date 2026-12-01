const { Graph } = require("./algorithm/graph");
const { AstarW } = require("./algorithm/pathfinding/baseline/astar-w");
const { ThetastarW } = require("./algorithm/pathfinding/baseline/thetastar-w");
const { ZetastarWX } = require("./algorithm/pathfinding/zetastar-w-x");
const { euclidean } = require("./algorithm/function");

const filepath = require("path");
const fs = require("fs");
const { parseMap } = require("./scenario/parseMap");
const { parseScen } = require("./scenario/parseScen");

// Warm up each configuration before collecting results.
const warmupCount = 5;

// Report search() time in milliseconds, including backward preparation and refinement.
// Reference lengths exclude terrain weights; NA marks inapplicable fields.
const header = ["costMap", "scenarioIndex", "algorithm", "refLength", "pathLength", "pathCost",
    "initialUpperBound", "initialUpperBoundRatio", "initialLowerBound", "mode", "backwardAlgorithm",
    "forwardTreeNodes", "forwardSearchSteps", "forwardSortedElements", "forwardScannedNodes", "forwardLOSChecks", "forwardRuntime",
    "backwardTreeNodes", "backwardSearchSteps", "backwardSortedElements", "backwardScannedNodes",
    "backwardLOSChecks", "backwardRuntime", "runtimeOverall"];

// Choose the backward-search mode and backend.
const backwardModes = ["none", "bound", "heuristic", "lazy"];
const backwardAlgorithms = ["astar", "zetastar"];

const backwardOptions = [];
for (const mode of backwardModes) for (const backwardAlgorithm of mode === "none" ? ["none"] : backwardAlgorithms)
    backwardOptions.push({ mode, backwardAlgorithm });

const algorithms = new Map([
    ["AstarW", [null]],
    ["ThetastarW", [null]],
    ["ZetastarWX", backwardOptions],
]);

// Maps included in the benchmark.
const maps = ["empty-48-48", "room-64-64-16", "maze-128-128-10", "random-64-64-10",
    "warehouse-10-20-10-2-2", "Berlin_1_256", "brc202d", "den520d"];

const mapFolder = filepath.join(__dirname, "./dataset/map");
const scenarioFolder = filepath.join(__dirname, "./dataset/scen");
const outputFolder = filepath.join(__dirname, "./output");
const resultsFolder = filepath.join(__dirname, "./output/results");

if (!fs.existsSync(outputFolder)) fs.mkdirSync(outputFolder);
if (!fs.existsSync(resultsFolder)) fs.mkdirSync(resultsFolder);

const mapOutputPaths = [];
for (const map of maps) {
    const resultPaths = [];

    // All cost variants share the scenarios loaded from this map's .scen file.
    const scenarioPath = filepath.join(scenarioFolder, map + ".scen");
    const scenarios = parseScen(scenarioPath);

    const costMapFolder = filepath.join(mapFolder, map);
    for (const costMap of fs.readdirSync(costMapFolder).filter(name => name.endsWith(".map")).sort()) {
        const grid = parseMap(filepath.join(costMapFolder, costMap));
        const graph = new Graph(grid);

        for (const [algorithm, configurations] of algorithms) {
            for (const options of configurations) {
                const mode = options === null ? "NA" : options.mode;
                const backwardAlgorithm = options === null ? "NA" : options.backwardAlgorithm;
                const suffix = options === null ? "" : `_${mode}_${backwardAlgorithm}`;
                const outputPath = filepath.join(resultsFolder, `benchmarks_${algorithm}${suffix}_${costMap}.csv`);
                resultPaths.push(outputPath);

                if (fs.existsSync(outputPath)) continue;

                warmupSearches(graph, algorithm, options, scenarios, warmupCount);

                const rows = [header];
                for (let scenarioIndex = 0; scenarioIndex < scenarios.length; scenarioIndex++) {
                    const query = scenarios[scenarioIndex];
                    const startId = query.start[0] * graph.height + query.start[1];
                    const endId = query.end[0] * graph.height + query.end[1];
                    if (!graph.weights[startId] || !graph.weights[endId]) continue;

                    graph.init();
                    const planner = initPlanner(graph, algorithm, options);

                    // Convert scenario indices to cell-center coordinates.
                    const start = [query.start[0] + 0.5, query.start[1] + 0.5];
                    const end = [query.end[0] + 0.5, query.end[1] + 0.5];

                    const startedAt = process.hrtime.bigint();
                    const path = planner.search(start, end);
                    const finishedAt = process.hrtime.bigint();

                    const runtimeOverall = Number(finishedAt - startedAt) / 1e6;
                    const forwardRuntime = runtimeOverall - graph.backwardRuntime;
                    const pathLength = path.length ? pathDistance(path) : Infinity;
                    const pathCost = path.length ? path[path.length - 1].g : Infinity;
                    const initialUpperBound = planner.initialUpperBound;
                    const initialUpperBoundRatio = Number.isFinite(initialUpperBound) && Number.isFinite(pathCost) && pathCost > 0
                        ? initialUpperBound / pathCost : "";

                    const backwardStats = [graph.backwardTreeNodes, graph.backwardSearchSteps, graph.backwardSortedElements,
                    graph.backwardStats.scannedNodes, graph.backwardStats.losChecks, graph.backwardRuntime];
                    if (options === null) backwardStats.fill("NA");

                    rows.push([costMap, scenarioIndex, algorithm, query.shortest, pathLength, pathCost,
                        initialUpperBound, initialUpperBoundRatio, planner.initialLowerBound, mode, backwardAlgorithm,
                        planner.treeNodes, planner.searchSteps, planner.sortedElements, planner.stats.scannedNodes, planner.stats.losChecks, forwardRuntime,
                        ...backwardStats, runtimeOverall]);
                    console.log(costMap.slice(0, 4) + "_" + costMap.slice(-8, -4), scenarioIndex, algorithm, mode, backwardAlgorithm, pathCost.toFixed(2), runtimeOverall.toFixed(2));
                }

                fs.writeFileSync(outputPath, rows.join("\n"));
            }
        }
    }

    const mapOutputPath = filepath.join(outputFolder, `benchmarks_${map}.csv`);
    mapOutputPaths.push(mapOutputPath);
    mergeCsv(resultPaths, mapOutputPath);
}

mergeCsv(mapOutputPaths, filepath.join(outputFolder, `benchmarks_weighted.csv`));

// Warm up with the first few queries; do not time or record them.
function warmupSearches(graph, algorithm, options, queries, count) {
    for (const query of queries.slice(0, count)) {
        graph.init();
        const planner = initPlanner(graph, algorithm, options);
        const start = [query.start[0] + 0.5, query.start[1] + 0.5];
        const end = [query.end[0] + 0.5, query.end[1] + 0.5];
        planner.search(start, end);
    }
}

// Append one result file at a time, keeping the CSV header only once.
function mergeCsv(filePaths, outputPath) {
    fs.writeFileSync(outputPath, "");
    for (let i = 0; i < filePaths.length; i++) {
        let csv = fs.readFileSync(filePaths[i], "utf8");
        if (i > 0) {
            const headerEnd = csv.indexOf("\n");
            csv = "\n" + (headerEnd < 0 ? "" : csv.slice(headerEnd + 1));
        }

        fs.appendFileSync(outputPath, csv);
    }
}

// Sum segment lengths, without terrain weights.
function pathDistance(path) {
    let distance = 0;
    for (let i = 1; i < path.length; i++)
        distance += euclidean(path[i - 1].x, path[i - 1].y, path[i].x, path[i].y);
    return distance;
}

// Construct the selected algorithm, passing backward options only to variants that use them.
function initPlanner(graph, algorithm, options) {
    switch (algorithm) {
        case "AstarW": return new AstarW(graph);
        case "ThetastarW": return new ThetastarW(graph);
        case "ZetastarWX": return new ZetastarWX(graph, options);
    }
}
