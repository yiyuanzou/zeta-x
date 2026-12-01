const { euclidean } = require("../../function");
const { calculateLineOfSightCost } = require("../../line-of-sight");
const { AstarW } = require("./astar-w");

// Theta* with terrain costs along any-angle connections.
class ThetastarW extends AstarW {
    // Use Euclidean distance for an any-angle terrain-cost lower bound.
    calculateHeuristic(node1, node2) {
        return this.graph.baseLowerBound(node1, node2);
    }

    // Compare the adjacent route with a shortcut through the current node's parent.
    findParent(currentNode, neighbor, distance) {
        let parent = currentNode;
        let g = currentNode.g + this.calculateAdjacentCost(currentNode, neighbor, distance);

        // Same-parent long edges already have this LOS cost; adjacent costs can round differently.
        if (currentNode.parent && (currentNode.parent !== neighbor.parent ||
            Math.abs(currentNode.parent.x - neighbor.x) <= 1 && Math.abs(currentNode.parent.y - neighbor.y) <= 1)) {
            const shortcutParent = currentNode.parent;
            const shortcutDistance = euclidean(shortcutParent.x, shortcutParent.y, neighbor.x, neighbor.y);
            const shortcutCost = shortcutParent.g + calculateLineOfSightCost(shortcutParent.x, shortcutParent.y,
                neighbor.x, neighbor.y, shortcutDistance, this.graph, Infinity, this.graph);
            if (shortcutCost <= g) {
                parent = currentNode.parent;
                g = shortcutCost;
            }
        }

        return [parent, g];
    }
}

module.exports = { ThetastarW };
