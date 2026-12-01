const fs = require("fs");

const passable = [".", "G", "S"];

// MovingAI maps have four header lines; the grid is stored by row.
function parseMap(filePath) {
    const lines = fs.readFileSync(filePath, "utf8").split(/\r?\n/);
    const width = Number(lines[2].trim().split(/\s+/)[1]);
    const grid = [];
    for (let i = 4; i < lines.length; i++) {
        const text = lines[i].trim();
        if (!text) continue;

        // A multi-digit weight in a one-column map is still one cell.
        const values = width === 1 || /\s/.test(text) ? text.split(/\s+/) : text.split("");
        grid.push(values.map(value => {
            const weight = Number(value);
            return Number.isNaN(weight) ? passable.includes(value) ? 1 : 0 : weight;
        }));
    }

    return grid;
}

module.exports = { parseMap };
