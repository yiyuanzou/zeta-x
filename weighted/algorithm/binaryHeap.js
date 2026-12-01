// OPEN stores each node once and supports both increases and decreases in f.
// A node can belong to only one active OpenHeap.
class OpenHeap {
    constructor() {
        this.content = [];
    }

    // Insert a node and record its heap index.
    push(node) {
        this.content.push(node);
        this.bubbleUp(this.content.length - 1);
    }

    // Restore heap order after decreasing a node's f.
    sortElement(node) {
        const index = node.heapIndex;
        if (index >= 0 && this.content[index] === node) this.bubbleUp(index);
    }

    // Restore heap order after increasing a node's f.
    raiseElement(node) {
        const index = node.heapIndex;
        if (index >= 0 && this.content[index] === node) this.sinkDown(index);
    }

    // Remove the minimum node and clear its heap index.
    shift() {
        const content = this.content;
        const first = content[0];
        if (first === undefined) return undefined;

        const end = content.pop();
        first.heapIndex = -1;
        if (content.length) {
            content[0] = end;
            this.sinkDown(0);
        }
        return first;
    }

    // Restore heap order above this index and update the moved nodes' heap indices.
    bubbleUp(index) {
        const content = this.content, node = content[index];
        const score = node.f;

        // Move parents down, then place the node once.
        while (index > 0) {
            const parentIndex = (index - 1) >> 1, parent = content[parentIndex];
            if (score >= parent.f) break;

            content[index] = parent;
            parent.heapIndex = index;
            index = parentIndex;
        }

        content[index] = node;
        node.heapIndex = index;
    }

    // Restore heap order below this index and update the moved nodes' heap indices.
    sinkDown(index) {
        const content = this.content, node = content[index];
        const score = node.f, length = content.length;

        for (let child = index * 2 + 1; child < length; child = index * 2 + 1) {
            let childScore = content[child].f;

            // Equal child keys keep the left child first.
            if (child + 1 < length && content[child + 1].f < childScore) {
                child++;
                childScore = content[child].f;
            }
            if (childScore >= score) break;

            content[index] = content[child];
            content[index].heapIndex = index;
            index = child;
        }

        content[index] = node;
        node.heapIndex = index;
    }
}

// Entries have fixed priorities, so they need no heap indices.
class MinHeap {
    constructor(scoreKey) {
        this.content = [];
        this.scoreKey = scoreKey;
    }

    // Insert the entry by moving larger parents down.
    push(element) {
        const content = this.content, key = this.scoreKey;
        let index = content.length;
        content.push(element);
        const score = element[key];

        while (index > 0) {
            const parentIndex = (index - 1) >> 1, parent = content[parentIndex];
            if (score >= parent[key]) break;

            content[index] = parent;
            index = parentIndex;
        }
        content[index] = element;
    }

    // Remove the minimum and fill its position by moving smaller children up.
    shift() {
        const content = this.content;
        const first = content[0];
        if (first === undefined) return undefined;

        const end = content.pop();
        if (content.length) {
            const key = this.scoreKey, score = end[key], length = content.length;
            let index = 0;
            for (let child = index * 2 + 1; child < length; child = index * 2 + 1) {
                let childScore = content[child][key];
                // Equal child keys keep the left child first.
                if (child + 1 < length && content[child + 1][key] < childScore) {
                    child++;
                    childScore = content[child][key];
                }
                if (childScore >= score) break;

                content[index] = content[child];
                index = child;
            }
            content[index] = end;
        }
        return first;
    }
}

module.exports = { OpenHeap, MinHeap };
