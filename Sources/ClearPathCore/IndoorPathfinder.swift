import Foundation
import simd

/// Compact occupancy grid snapshot passed to `IndoorPathfinder` for fast lock-free A* planning.
public struct PathfindingGrid: Sendable {
    public let cellSize: Float
    public let occupiedCells: Set<MapCellKey>
    public let floor: Int

    public init(cellSize: Float, occupiedCells: Set<MapCellKey>, floor: Int) {
        self.cellSize = cellSize
        self.occupiedCells = occupiedCells
        self.floor = floor
    }
}

/// Fast 2D A* pathfinder over the live occupancy grid with wall-clearance cost inflation,
/// line-of-sight waypoint simplification, heading-error computation, and verbal guidance formatting.
public enum IndoorPathfinder {
    /// On-heading silence deadzone (~14° each side).
    public static let onHeadingToleranceRadians: Float = 14.0 * .pi / 180.0
    public static let arrivalRadiusMeters: Float = 0.72

    /// Plans a smooth walkable route from `startXZ` to `destination` avoiding occupied cells.
    public static func planRoute(
        from startXZ: SIMD2<Float>,
        userForwardXZ: SIMD2<Float>,
        userRightXZ: SIMD2<Float>,
        to destination: SavedPin,
        grid: PathfindingGrid
    ) -> ActiveNavigationState {
        let destXZ = destination.positionXZ
        let directDist = simd_distance(startXZ, destXZ)

        if directDist <= arrivalRadiusMeters {
            return ActiveNavigationState(
                destination: destination,
                waypoints: [startXZ, destXZ],
                remainingDistanceMeters: directDist,
                headingErrorRadians: 0,
                nextWaypoint: destXZ,
                isOnHeading: true,
                verbalInstruction: "You have arrived at \(destination.name).",
                hasArrived: true
            )
        }

        let rawPath = runAStar(from: startXZ, to: destXZ, grid: grid)
        let smoothed = simplifyWaypoints(rawPath, grid: grid)

        // Pick a lookahead waypoint at least ~0.55m ahead of the user so small wobbles don't swing the heading.
        var targetWaypoint = smoothed.last ?? destXZ
        for pt in smoothed.dropFirst() {
            if simd_distance(startXZ, pt) >= 0.55 {
                targetWaypoint = pt
                break
            }
        }

        // Compute remaining polyline distance.
        var totalDist: Float = 0
        for i in 0 ..< max(0, smoothed.count - 1) {
            totalDist += simd_distance(smoothed[i], smoothed[i + 1])
        }
        if totalDist < 0.01 { totalDist = directDist }

        let headingError = signedHeadingError(
            from: startXZ,
            to: targetWaypoint,
            userForwardXZ: userForwardXZ,
            userRightXZ: userRightXZ
        )
        let onHeading = abs(headingError) <= onHeadingToleranceRadians

        let verbal = formatVerbalGuidance(
            headingErrorRadians: headingError,
            remainingMeters: totalDist,
            destinationName: destination.name,
            waypoints: smoothed,
            userForwardXZ: userForwardXZ,
            userRightXZ: userRightXZ
        )

        return ActiveNavigationState(
            destination: destination,
            waypoints: smoothed,
            remainingDistanceMeters: totalDist,
            headingErrorRadians: headingError,
            nextWaypoint: targetWaypoint,
            isOnHeading: onHeading,
            verbalInstruction: verbal,
            hasArrived: false
        )
    }

    /// Computes signed horizontal angle error in radians:
    /// negative = turn LEFT, positive = turn RIGHT, 0 = dead ahead.
    public static func signedHeadingError(
        from startXZ: SIMD2<Float>,
        to targetXZ: SIMD2<Float>,
        userForwardXZ: SIMD2<Float>,
        userRightXZ: SIMD2<Float>
    ) -> Float {
        let delta = targetXZ - startXZ
        let len = simd_length(delta)
        guard len > 1e-4 else { return 0 }
        let dir = delta / len
        let forwardComp = dir.x * userForwardXZ.x + dir.y * userForwardXZ.y
        let rightComp = dir.x * userRightXZ.x + dir.y * userRightXZ.y
        return atan2(rightComp, forwardComp)
    }

    // MARK: - 2D A* Search

    private struct GridCoord: Hashable {
        let x: Int
        let z: Int
    }

    private struct HeapNode {
        let coord: GridCoord
        let fScore: Float
    }

    private static func runAStar(
        from startXZ: SIMD2<Float>,
        to goalXZ: SIMD2<Float>,
        grid: PathfindingGrid
    ) -> [SIMD2<Float>] {
        let cs = grid.cellSize
        let start = GridCoord(x: Int(Foundation.floor(startXZ.x / cs)), z: Int(Foundation.floor(startXZ.y / cs)))
        let goal = GridCoord(x: Int(Foundation.floor(goalXZ.x / cs)), z: Int(Foundation.floor(goalXZ.y / cs)))

        if start == goal {
            return [startXZ, goalXZ]
        }

        // Convert occupied cells to a fast local set & build a 1-cell clearance penalty halo
        // so routes stay centered in hallways and doorways instead of hugging walls.
        var blocked = Set<GridCoord>()
        blocked.reserveCapacity(grid.occupiedCells.count)
        for key in grid.occupiedCells where key.floor == grid.floor {
            blocked.insert(GridCoord(x: key.gx, z: key.gz))
        }
        // Always allow starting and goal cells so the search can start/finish even near furniture.
        blocked.remove(start)
        blocked.remove(goal)

        var nearWall = Set<GridCoord>()
        for b in blocked {
            for dx in -1 ... 1 {
                for dz in -1 ... 1 where (dx != 0 || dz != 0) {
                    let n = GridCoord(x: b.x + dx, z: b.z + dz)
                    if !blocked.contains(n) {
                        nearWall.insert(n)
                    }
                }
            }
        }

        // Bound search box generously around start & goal so A* finishes in < 3ms even in large houses.
        let margin = 28 // ~4.5m margin beyond bounding box
        let minX = min(start.x, goal.x) - margin
        let maxX = max(start.x, goal.x) + margin
        let minZ = min(start.z, goal.z) - margin
        let maxZ = max(start.z, goal.z) + margin

        func heuristic(_ a: GridCoord, _ b: GridCoord) -> Float {
            hypot(Float(a.x - b.x), Float(a.z - b.z))
        }

        var openHeap: [HeapNode] = [HeapNode(coord: start, fScore: heuristic(start, goal))]
        var cameFrom: [GridCoord: GridCoord] = [:]
        var gScore: [GridCoord: Float] = [start: 0]
        var closed = Set<GridCoord>()

        // Simple binary min-heap helpers for O(log N) A* performance.
        func heapPush(_ node: HeapNode) {
            openHeap.append(node)
            var idx = openHeap.count - 1
            while idx > 0 {
                let parent = (idx - 1) / 2
                if openHeap[idx].fScore < openHeap[parent].fScore {
                    openHeap.swapAt(idx, parent)
                    idx = parent
                } else {
                    break
                }
            }
        }

        func heapPop() -> HeapNode? {
            guard !openHeap.isEmpty else { return nil }
            let top = openHeap[0]
            let last = openHeap.removeLast()
            if !openHeap.isEmpty {
                openHeap[0] = last
                var idx = 0
                let count = openHeap.count
                while true {
                    let left = 2 * idx + 1
                    let right = 2 * idx + 2
                    var smallest = idx
                    if left < count && openHeap[left].fScore < openHeap[smallest].fScore { smallest = left }
                    if right < count && openHeap[right].fScore < openHeap[smallest].fScore { smallest = right }
                    if smallest != idx {
                        openHeap.swapAt(idx, smallest)
                        idx = smallest
                    } else {
                        break
                    }
                }
            }
            return top
        }

        let neighbors: [(Int, Int, Float)] = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)
        ]

        var expanded = 0
        let maxExpansions = 4_500
        var bestReached = start
        var bestH = heuristic(start, goal)

        while let current = heapPop()?.coord {
            if current == goal {
                bestReached = goal
                break
            }
            if closed.contains(current) { continue }
            closed.insert(current)

            let h = heuristic(current, goal)
            if h < bestH {
                bestH = h
                bestReached = current
            }

            expanded += 1
            if expanded >= maxExpansions { break }

            let currentG = gScore[current] ?? .greatestFiniteMagnitude

            for (dx, dz, stepCost) in neighbors {
                let next = GridCoord(x: current.x + dx, z: current.z + dz)
                guard next.x >= minX, next.x <= maxX, next.z >= minZ, next.z <= maxZ else { continue }
                guard !closed.contains(next), !blocked.contains(next) else { continue }

                // Prevent diagonal corner-cutting through two touching wall cells.
                if dx != 0 && dz != 0 {
                    if blocked.contains(GridCoord(x: current.x + dx, z: current.z))
                        && blocked.contains(GridCoord(x: current.x, z: current.z + dz)) {
                        continue
                    }
                }

                let wallPenalty: Float = nearWall.contains(next) ? 1.8 : 0.0
                let tentativeG = currentG + stepCost + wallPenalty
                if tentativeG < (gScore[next] ?? .greatestFiniteMagnitude) {
                    cameFrom[next] = current
                    gScore[next] = tentativeG
                    heapPush(HeapNode(coord: next, fScore: tentativeG + heuristic(next, goal)))
                }
            }
        }

        // Reconstruct path from bestReached back to start.
        var reversed: [SIMD2<Float>] = []
        var cur: GridCoord? = bestReached
        while let c = cur {
            reversed.append(SIMD2<Float>((Float(c.x) + 0.5) * cs, (Float(c.z) + 0.5) * cs))
            cur = cameFrom[c]
        }
        var path = Array(reversed.reversed())
        if path.isEmpty {
            return [startXZ, goalXZ]
        }
        path[0] = startXZ
        if bestReached == goal {
            path[path.count - 1] = goalXZ
        } else {
            path.append(goalXZ)
        }
        return path
    }

    /// String-pulls the grid path using line-of-sight checks so the user gets clean straight hallways and corners.
    private static func simplifyWaypoints(_ raw: [SIMD2<Float>], grid: PathfindingGrid) -> [SIMD2<Float>] {
        guard raw.count > 2 else { return raw }
        var result: [SIMD2<Float>] = [raw[0]]
        var anchorIdx = 0

        while anchorIdx < raw.count - 1 {
            var farthest = anchorIdx + 1
            for probe in stride(from: raw.count - 1, through: anchorIdx + 2, by: -1) {
                if hasClearLineOfSight(from: raw[anchorIdx], to: raw[probe], grid: grid) {
                    farthest = probe
                    break
                }
            }
            result.append(raw[farthest])
            anchorIdx = farthest
        }
        return result
    }

    private static func hasClearLineOfSight(from a: SIMD2<Float>, to b: SIMD2<Float>, grid: PathfindingGrid) -> Bool {
        let delta = b - a
        let dist = simd_length(delta)
        guard dist > 0.05 else { return true }
        let steps = max(2, Int(ceil(dist / (grid.cellSize * 0.5))))
        for i in 1 ..< steps {
            let t = Float(i) / Float(steps)
            let p = a + delta * t
            let gx = Int(Foundation.floor(p.x / grid.cellSize))
            let gz = Int(Foundation.floor(p.y / grid.cellSize))
            if grid.occupiedCells.contains(MapCellKey(gx: gx, gz: gz, floor: grid.floor)) {
                return false
            }
        }
        return true
    }

    private static func formatVerbalGuidance(
        headingErrorRadians: Float,
        remainingMeters: Float,
        destinationName: String,
        waypoints: [SIMD2<Float>],
        userForwardXZ: SIMD2<Float>,
        userRightXZ: SIMD2<Float>
    ) -> String {
        let deg = headingErrorRadians * 180.0 / .pi
        let distText = CueFormatter.formattedMeters(remainingMeters)

        if abs(deg) >= 135 {
            return "Turn around for \(destinationName), \(distText) away."
        } else if deg <= -55 {
            return "Turn left, \(distText) to \(destinationName)."
        } else if deg >= 55 {
            return "Turn right, \(distText) to \(destinationName)."
        } else if deg <= -18 {
            return "Bear slightly left, \(distText) to \(destinationName)."
        } else if deg >= 18 {
            return "Bear slightly right, \(distText) to \(destinationName)."
        }

        // On heading! Check if a turn is coming up within ~1.4m at the next corner waypoint.
        if waypoints.count >= 3 {
            let seg1Dist = simd_distance(waypoints[0], waypoints[1])
            if seg1Dist <= 1.5 {
                let nextErr = signedHeadingError(
                    from: waypoints[1],
                    to: waypoints[2],
                    userForwardXZ: userForwardXZ,
                    userRightXZ: userRightXZ
                ) * 180.0 / .pi
                if nextErr <= -35 {
                    return "Straight, then turn left in \(CueFormatter.formattedMeters(seg1Dist))."
                } else if nextErr >= 35 {
                    return "Straight, then turn right in \(CueFormatter.formattedMeters(seg1Dist))."
                }
            }
        }

        return "Keep straight, \(distText) to \(destinationName)."
    }
}
