const fs = require("fs");

const passable = [".", "G", "S"];

// MovingAI maps have four header lines; the grid is stored by row.
function parseMap(filePath) {
    const lines = fs.readFileSync(filePath, "utf8").split(/\r?\n/);
    const grid = [];
    for (let i = 4; i < lines.length; i++) {
        const text = lines[i].trim();
        if (!text) continue;

        grid.push(text.split("").map(value => passable.includes(value) ? 1 : 0));
    }

    return grid;
}

module.exports = { parseMap };
