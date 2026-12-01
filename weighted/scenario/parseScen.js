const fs = require("fs");

// Read start, goal and reference length after the scenario header.
function parseScen(filePath) {
    const lines = fs.readFileSync(filePath, "utf8").split(/\r?\n/);
    const scenarios = [];
    for (let i = 1; i < lines.length; i++) {
        const line = lines[i].trim();
        if (!line) continue;

        // Swap x/y coordinates to match the row-first map layout.
        const fields = line.split(/\s+/);
        scenarios.push({ start: [Number(fields[5]), Number(fields[4])], end: [Number(fields[7]), Number(fields[6])], shortest: Number(fields[8]) });
    }
    return scenarios;
}

module.exports = { parseScen };
