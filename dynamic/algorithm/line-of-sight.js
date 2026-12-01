// Check a cell-center segment using only integer grid crossings.
function hasLineOfSight(origin, target, cells, stats) {
    stats.losChecks++;
    const dx = Math.abs(target.x - origin.x), dy = Math.abs(target.y - origin.y);
    const stepX = Math.sign(target.x - origin.x), stepY = Math.sign(target.y - origin.y);
    let x = origin.x - 0.5, y = origin.y - 0.5;
    let remaining = 1 + dx + dy, error = dy - dx;
    const errorX = 2 * dy, errorY = 2 * dx;
    let scanned = 0, visible = false;

    while (true) {
        scanned++;
        if (!cells[x][y].weight) break;
        if (remaining === 1) {
            visible = true;
            break;
        }

        // A diagonal cannot pass between two blocked side cells.
        if (error === 0 && !cells[x + stepX][y].weight && !cells[x][y + stepY].weight) break;

        const crossX = error <= 0;
        if (error >= 0) {
            y += stepY;
            error -= errorY;
            remaining--;
        }
        if (crossX) {
            x += stepX;
            error += errorX;
            remaining--;
        }
    }

    stats.scannedNodes += scanned;
    return visible;
}

module.exports = { hasLineOfSight };
