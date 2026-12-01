const { Graph } = require("./algorithm/graph");
const { SIPP } = require("./algorithm/pathfinding/baseline/sipp");
const { AASIPP } = require("./algorithm/pathfinding/baseline/aa-sipp");
const { ZetastarSIPPX } = require("./algorithm/pathfinding/zetastar-sipp-x");

const filepath = require("path");
const fs = require("fs");
const { parseMap } = require("./scenario/parseMap");
const { parseScen } = require("./scenario/parseScen");
const { createScen } = require("./scenario/createScen");

// Agent and dynamic-obstacle speed.
const speed = 0.1;

// All obstacle counts share the trajectories generated for the maximum count.
const dynamicObsCounts = [32, 64, 96, 128, 256];
const dynamicObsMax = Math.max(...dynamicObsCounts);
const queryCount = 200;

// Warm up each configuration before collecting results.
const warmupCount = 5;

// Report search() time in milliseconds, including backward preparation and refinement.
// Reference times are static; NA marks inapplicable fields.
const header = ["map", "scenarioSetId", "actualDynamicObs", "requestedDynamicObs", "speed", "scenarioIndex", "algorithm",
    "scenarioRefTime", "pathTime", "initialUpperBound", "initialUpperBoundRatio", "initialLowerBound",
    "mode", "backwardAlgorithm", "backwardCornerPathEnabled", "backwardCornerPathUsed",
    "forwardTreeNodes", "forwardSearchSteps", "forwardSortedElements", "forwardScannedNodes",
    "forwardSIPPGrids", "forwardLOSChecks", "forwardTemporalDDA", "forwardRuntime",
    "backwardTreeNodes", "backwardSearchSteps", "backwardSortedElements", "backwardScannedNodes",
    "backwardLOSChecks", "backwardRuntime", "runtimeOverall"];

// Choose the backward-search mode and backend.
const backwardModes = ["none", "bound", "heuristic", "lazy"];
const backwardAlgorithms = ["astar", "zetastar"];

// Test Zeta* with and without returning its corner path; A* uses cell centers.
const backwardOptions = [];
for (const mode of backwardModes) {
    for (const backwardAlgorithm of mode === "none" ? ["none"] : backwardAlgorithms) {
        for (const corner of backwardAlgorithm === "zetastar" ? [true, false] : [false])
            backwardOptions.push({ mode, backwardAlgorithm, corner });
    }
}

// Baselines have no backward-search options; ZetastarSIPPX uses every configuration.
const algorithms = new Map([
    ["SIPP", [null]],
    ["AASIPP", [null]],
    ["ZetastarSIPPX", backwardOptions]
]);

// Maps included in the benchmark.
const maps = ["empty-48-48.map", "room-64-64-16.map", "maze-128-128-10.map", "random-64-64-10.map",
    "warehouse-10-20-10-2-2.map", "Berlin_1_256.map", "brc202d.map", "den520d.map"];

const mapFolder = filepath.join(__dirname, "./dataset/map");
const scenarioFolder = filepath.join(__dirname, "./dataset/scen");
const outputFolder = filepath.join(__dirname, "./output");
const resultsFolder = filepath.join(__dirname, "./output/results");

if (!fs.existsSync(outputFolder)) fs.mkdirSync(outputFolder);
if (!fs.existsSync(resultsFolder)) fs.mkdirSync(resultsFolder);

const mapOutputPaths = [];
for (const map of maps) {
    const resultPaths = [];

    const grid = parseMap(filepath.join(mapFolder, map));
    const graph = new Graph(grid);

    // Load each random scenario set.
    const scenarioSetFolder = filepath.join(scenarioFolder, map.slice(0, -4) + "-random");
    const scenarioSets = fs.readdirSync(scenarioSetFolder).filter(name => name.endsWith(".scen"))
        .map(file => ({ file, id: Number(file.slice(0, -5).split("-").at(-1)) }))
        .sort((a, b) => a.id - b.id);
    for (const { file: scenarioFile, id: scenarioSetId } of scenarioSets) {
        const scenarios = parseScen(filepath.join(scenarioSetFolder, scenarioFile));

        // Cache obstacle trajectories and feasible queries for this scenario set.
        const trajectoryCacheFolder = filepath.join(scenarioSetFolder, "./dynamicScen");
        if (!fs.existsSync(trajectoryCacheFolder)) fs.mkdirSync(trajectoryCacheFolder);

        const trajectoryCachePath = filepath.join(trajectoryCacheFolder, `${scenarioFile.slice(0, -5)}_${dynamicObsMax}.json`);

        for (const requestedDynamicObs of dynamicObsCounts) {
            // Load this obstacle prefix and reuse queries verified under maximum risk.
            const { queries, dynamicObs: actualDynamicObs } = createScen(trajectoryCachePath, scenarios, graph,
                requestedDynamicObs, dynamicObsMax, speed, queryCount);
            if (actualDynamicObs < requestedDynamicObs || queries.length < queryCount)
                console.log(`${scenarioFile}: obstacles ${actualDynamicObs}/${requestedDynamicObs}, queries ${queries.length}/${queryCount}`);

            for (const [algorithm, configurations] of algorithms) {
                for (const options of configurations) {
                    const mode = options === null ? "NA" : options.mode;
                    const backwardAlgorithm = options === null ? "NA" : options.backwardAlgorithm;
                    const cornerApplicable = mode !== "none" && backwardAlgorithm === "zetastar";
                    const corner = cornerApplicable ? options.corner : "NA";
                    let suffix = options === null ? "" : `_${mode}_${backwardAlgorithm}`;
                    if (cornerApplicable && corner) suffix += "_corner";
                    const outputPath = filepath.join(resultsFolder, `benchmarks_${algorithm}${suffix}_${scenarioFile.slice(0, -5)}_${requestedDynamicObs}_${speed}.csv`);
                    resultPaths.push(outputPath);

                    if (fs.existsSync(outputPath)) continue;

                    warmupSearches(graph, speed, algorithm, options, queries, warmupCount);

                    const rows = [header];
                    for (let scenarioIndex = 0; scenarioIndex < queries.length; scenarioIndex++) {
                        const query = queries[scenarioIndex];
                        const startCell = graph.cells[query.start[0]][query.start[1]];
                        const endCell = graph.cells[query.end[0]][query.end[1]];
                        if (!startCell.weight || !endCell.weight) continue;

                        graph.init();
                        const planner = initPlanner(graph, speed, algorithm, options);

                        // Convert scenario indices to cell-center coordinates.
                        const start = [query.start[0] + 0.5, query.start[1] + 0.5];
                        const end = [query.end[0] + 0.5, query.end[1] + 0.5];

                        const startedAt = process.hrtime.bigint();
                        const path = planner.search(start, end);
                        const finishedAt = process.hrtime.bigint();

                        const runtimeOverall = Number(finishedAt - startedAt) / 1e6;
                        const forwardRuntime = runtimeOverall - graph.backwardRuntime;
                        const pathTime = path.length ? path[path.length - 1].g : Infinity;

                        // Use the bound saved before forward search.
                        const initialUpperBound = planner.initialUpperBound;
                        const initialUpperBoundRatio = Number.isFinite(initialUpperBound) && Number.isFinite(pathTime) && pathTime > 0
                            ? initialUpperBound / pathTime : "";

                        const backwardStats = [graph.backwardTreeNodes, graph.backwardSearchSteps, graph.backwardSortedElements,
                        graph.backwardStats.scannedNodes, graph.backwardStats.losChecks, graph.backwardRuntime];
                        if (options === null) backwardStats.fill("NA");
                        const cornerUsed = cornerApplicable ? planner.cornerUsed : "NA";

                        rows.push([map, scenarioSetId, actualDynamicObs, requestedDynamicObs, speed, scenarioIndex, algorithm,
                            query.shortest / speed, pathTime, initialUpperBound, initialUpperBoundRatio, planner.initialLowerBound,
                            mode, backwardAlgorithm, corner, cornerUsed,
                            planner.treeNodes, planner.searchSteps, planner.sortedElements, planner.stats.scannedNodes,
                            planner.stats.sippGrids, planner.stats.losChecks, planner.stats.temporalDDA, forwardRuntime,
                            ...backwardStats, runtimeOverall]);
                        console.log(map.slice(0, 4), scenarioIndex, algorithm, mode, backwardAlgorithm, corner, pathTime.toFixed(2), runtimeOverall.toFixed(2));
                    }

                    fs.writeFileSync(outputPath, rows.join("\n"));
                }
            }
        }
    }

    const mapOutputPath = filepath.join(outputFolder, `benchmarks_${map}_${speed}.csv`);
    mapOutputPaths.push(mapOutputPath);
    mergeCsv(resultPaths, mapOutputPath);
}

mergeCsv(mapOutputPaths, filepath.join(outputFolder, `benchmarks_dynamic_${speed}.csv`));

// Warm up with the first few queries; do not time or record them.
function warmupSearches(graph, speed, algorithm, options, queries, count) {
    for (const query of queries.slice(0, count)) {
        graph.init();
        const planner = initPlanner(graph, speed, algorithm, options);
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

// Construct the selected algorithm, passing backward options only to variants that use them.
function initPlanner(graph, speed, algorithm, options) {
    switch (algorithm) {
        case "SIPP": return new SIPP(graph, speed);
        case "AASIPP": return new AASIPP(graph, speed);
        case "ZetastarSIPPX": return new ZetastarSIPPX(graph, speed, options);
    }
}
