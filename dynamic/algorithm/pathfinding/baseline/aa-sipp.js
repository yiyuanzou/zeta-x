const { DepartureWindow, calculateEndpointResidenceTime, calculateArrivalTime } = require("../../transition-time");
const { euclidean } = require("../../function");
const { SIPP } = require("./sipp");

// Any-Angle Safe-Interval Path Planning.
class AASIPP extends SIPP {
    constructor(graph, speed) {
        super(graph, speed);
        this.departureWindow = new DepartureWindow();
    }

    // Use Euclidean distance for an any-angle travel-time lower bound.
    calculateHeuristic(node1, node2) {
        return this.graph.baseLowerBound(node1, node2, this.speed);
    }

    // Check the adjacent parent before the optional shortcut parent.
    updateNeighbor(currentNode, cell, distance) {
        for (let i = 0; i < 2; i++) {
            const parent = i === 0 ? currentNode : currentNode.parent;
            if (!parent) break;
            const pathTime = this.graph.baseLowerBound(parent, cell, this.speed,
                i === 0 ? distance : euclidean(parent.x, parent.y, cell.x, cell.y));
            for (const node of cell.nodes)
                if (!node.closed && node.parent !== parent) this.updateParent(parent, node, pathTime);
        }
    }

    // Find the required wait while checking static visibility and dynamic risks.
    calculateWaitTime(parent, node, pathTime) {
        const maxGridDistance = Math.max(Math.abs(node.x - parent.x), Math.abs(node.y - parent.y));
        if (!maxGridDistance) return Infinity;
        const residence = calculateEndpointResidenceTime(pathTime, maxGridDistance);
        const arrivalWithoutWaiting = parent.g + pathTime;

        const arrival = calculateArrivalTime(this, parent, node, pathTime, residence, Infinity, true);
        return arrival === Infinity ? Infinity : Math.max(0, arrival - arrivalWithoutWaiting);
    }
}

module.exports = { AASIPP };
