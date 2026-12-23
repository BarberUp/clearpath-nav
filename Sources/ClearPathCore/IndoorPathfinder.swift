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

/// Fast 2D A* pathfinder over the live occupancy grid with body-clearance wall inflation,
/// line-of-sight waypoint simplification, heading-error math, and hazard-aware verbal guidance.
public enum IndoorPathfinder {
    /// On-heading silence deadzone (~14° each side).
    public static let onHeadingToleranceRadians: Float = 14.0 * .pi / 180.0
    public static let arrivalRadiusMeters: Float = 0.72

    /// Converts an ARKit landscape-right camera transform into a SceneKit upright portrait camera transform
    /// (exact 6-DOF simulation of the real iPhone camera orientation: +X right, +Y up, -Z forward).
    public static func portraitSceneKitCameraTransform(from arkitCameraTransform: simd_float4x4) -> simd_float4x4 {
        let portraitRotation = simd_float4x4(columns: (
            SIMD4<Float>(0, 1, 0, 0),   // Portrait +X (Right) <- ARKit +Y
            SIMD4<Float>(-1, 0, 0, 0),  // Portrait +Y (Up)    <- ARKit -X
            SIMD4<Float>(0, 0, 1, 0),   // Portrait +Z (Back)  <- ARKit +Z (so -Z stays Forward)
            SIMD4<Float>(0, 0, 0, 1)
        ))
        return arkitCameraTransform * portraitRotation
    }

    /// Plans a smooth walkable route from `startXZ` to `destination` avoiding walls and incorporating live hazards.
    public static func planRoute(
        from startXZ: SIMD2<Float>,
        userForwardXZ: SIMD2<Float>,
        userRightXZ: SIMD2<Float>,
        to destination: SavedPin,
        grid: PathfindingGrid,
        liveSnapshot: SpatialSnapshot? = nil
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

        var targetWaypoint = smoothed.last ?? destXZ
        for pt in smoothed.dropFirst() {
            if simd_distance(startXZ, pt) >= 0.55 {
                targetWaypoint = pt
                break
            }
        }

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
            userRightXZ: userRightXZ,
            liveSnapshot: liveSnapshot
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

    // MARK: - 2D A* Search with Body-Clearance Padding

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

        // Build exact occupied wall set + 1-cell hard clearance halo (seals 1-cell LiDAR pinholes in walls!)
        // + 2-cell soft hallway-centering halo.
        var rawBlocked = Set<GridCoord>()
        rawBlocked.reserveCapacity(grid.occupiedCells.count)
        for key in grid.occupiedCells where key.floor == grid.floor {
            rawBlocked.insert(GridCoord(x: key.gx, z: key.gz))
        }

        var inflatedBlocked = rawBlocked
        for b in rawBlocked {
            for (dx, dz) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                inflatedBlocked.insert(GridCoord(x: b.x + dx, z: b.z + dz))
            }
        }
        // Keep immediate start and goal neighborhoods unblocked so routing never gets trapped next to furniture.
        for dx in -1 ... 1 {
            for dz in -1 ... 1 {
                inflatedBlocked.remove(GridCoord(x: start.x + dx, z: start.z + dz))
                inflatedBlocked.remove(GridCoord(x: goal.x + dx, z: goal.z + dz))
            }
        }
        rawBlocked.remove(start)
        rawBlocked.remove(goal)

        // First try strict body-clearance A*; if a doorway is very narrow, fall back to raw wall set.
        if let strictPath = aStarSearch(start: start, goal: goal, blocked: inflatedBlocked, rawWalls: rawBlocked, cellSize: cs, startXZ: startXZ, goalXZ: goalXZ, requireGoal: true) {
            return strictPath
        }
        if let tightPath = aStarSearch(start: start, goal: goal, blocked: rawBlocked, rawWalls: rawBlocked, cellSize: cs, startXZ: startXZ, goalXZ: goalXZ, requireGoal: false) {
            return tightPath
        }
        return [startXZ, goalXZ]
    }

    private static func aStarSearch(
        start: GridCoord,
        goal: GridCoord,
        blocked: Set<GridCoord>,
        rawWalls: Set<GridCoord>,
        cellSize cs: Float,
        startXZ: SIMD2<Float>,
        goalXZ: SIMD2<Float>,
        requireGoal: Bool
    ) -> [SIMD2<Float>]? {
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

        let margin = 32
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
        let maxExpansions = 5_000
        var bestReached = start
        var bestH = heuristic(start, goal)
        var reachedGoal = false

        while let current = heapPop()?.coord {
            if current == goal {
                bestReached = goal
                reachedGoal = true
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

                // Prevent diagonal corner-cutting across wall corners.
                if dx != 0 && dz != 0 {
                    if blocked.contains(GridCoord(x: current.x + dx, z: current.z))
                        || blocked.contains(GridCoord(x: current.x, z: current.z + dz)) {
                        continue
                    }
                }

                let wallPenalty: Float = nearWall.contains(next) ? 2.2 : (rawWalls.contains(next) ? 10.0 : 0.0)
                let tentativeG = currentG + stepCost + wallPenalty
                if tentativeG < (gScore[next] ?? .greatestFiniteMagnitude) {
                    cameFrom[next] = current
                    gScore[next] = tentativeG
                    heapPush(HeapNode(coord: next, fScore: tentativeG + heuristic(next, goal)))
                }
            }
        }

        if requireGoal && !reachedGoal {
            return nil
        }

        var reversed: [SIMD2<Float>] = []
        var cur: GridCoord? = bestReached
        while let c = cur {
            reversed.append(SIMD2<Float>((Float(c.x) + 0.5) * cs, (Float(c.z) + 0.5) * cs))
            cur = cameFrom[c]
        }
        var path = Array(reversed.reversed())
        if path.isEmpty { return nil }
        path[0] = startXZ
        if reachedGoal {
            path[path.count - 1] = goalXZ
        } else {
            path.append(goalXZ)
        }
        return path
    }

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
        let steps = max(2, Int(ceil(dist / (grid.cellSize * 0.45))))
        for i in 1 ..< steps {
            let t = Float(i) / Float(steps)
            let p = a + delta * t
            let gx = Int(Foundation.floor(p.x / grid.cellSize))
            let gz = Int(Foundation.floor(p.y / grid.cellSize))
            // Require a 1-cell clearance along the shortcut so string-pulling never clips wall corners!
            for ox in -1 ... 1 {
                for oz in -1 ... 1 where (ox == 0 || oz == 0) {
                    if grid.occupiedCells.contains(MapCellKey(gx: gx + ox, gz: gz + oz, floor: grid.floor)) {
                        return false
                    }
                }
            }
        }
        return true
    }

    /// Formats route-aware verbal guidance that prioritizes significant obstacles (stairs, steps, mirrors/glass,
    /// walls/furniture directly blocking your route) right as they come up, combined with clear turn cues.
    private static func formatVerbalGuidance(
        headingErrorRadians: Float,
        remainingMeters: Float,
        destinationName: String,
        waypoints: [SIMD2<Float>],
        userForwardXZ: SIMD2<Float>,
        userRightXZ: SIMD2<Float>,
        liveSnapshot: SpatialSnapshot?
    ) -> String {
        let deg = headingErrorRadians * 180.0 / .pi
        let distText = CueFormatter.formattedMeters(remainingMeters)

        // 1. Urgent significant route hazards FIRST!
        var hazardPrefix: String?
        if let snap = liveSnapshot, snap.trackingGood {
            let center = snap.sectors[Sector.center.rawValue]
            if snap.stairsState == .stairsDownAhead {
                hazardPrefix = "Careful, stairs going down ahead."
            } else if snap.stairsState == .stairsUpAhead {
                hazardPrefix = "Stairs going up ahead."
            } else if snap.stairsState == .stairsAhead {
                hazardPrefix = "Stairs ahead."
            } else if snap.dropOff == .confirmed {
                hazardPrefix = "Careful, drop-off ahead."
            } else if snap.stepUpDetected {
                hazardPrefix = "Low step ahead."
            } else if snap.glassHazard == .mirror {
                hazardPrefix = "Mirror ahead."
            } else if snap.glassHazard == .windowOrGlass {
                hazardPrefix = "Glass ahead."
            } else if center.proximity == .stop {
                let obj = center.qualitativeDescription
                let capObj = obj.prefix(1).uppercased() + obj.dropFirst()
                if let openAz = snap.clearestHeadingAzimuthRadians,
                   snap.clearestHeadingDistanceMeters >= 1.3,
                   abs(openAz) > 10.0 * .pi / 180.0 {
                    hazardPrefix = "\(capObj) directly ahead, step \(CueFormatter.directionPhrase(azimuthRadians: openAz))."
                } else {
                    hazardPrefix = "\(capObj) directly ahead."
                }
            } else if center.proximity == .caution && abs(deg) < 35 {
                let obj = center.qualitativeDescription
                let capObj = obj.prefix(1).uppercased() + obj.dropFirst()
                hazardPrefix = "\(capObj) ahead at \(CueFormatter.formattedMeters(center.distanceMeters))."
            }
        }

        // 2. Route direction instruction
        let routeCue: String
        if abs(deg) >= 135 {
            routeCue = "Turn around for \(destinationName), \(distText) away."
        } else if deg <= -55 {
            routeCue = "Turn left, \(distText) to \(destinationName)."
        } else if deg >= 55 {
            routeCue = "Turn right, \(distText) to \(destinationName)."
        } else if deg <= -18 {
            routeCue = "Bear slightly left, \(distText) to \(destinationName)."
        } else if deg >= 18 {
            routeCue = "Bear slightly right, \(distText) to \(destinationName)."
        } else if waypoints.count >= 3, simd_distance(waypoints[0], waypoints[1]) <= 1.5 {
            let seg1Dist = simd_distance(waypoints[0], waypoints[1])
            let nextErr = signedHeadingError(
                from: waypoints[1],
                to: waypoints[2],
                userForwardXZ: userForwardXZ,
                userRightXZ: userRightXZ
            ) * 180.0 / .pi
            if nextErr <= -35 {
                routeCue = "Straight, then turn left in \(CueFormatter.formattedMeters(seg1Dist))."
            } else if nextErr >= 35 {
                routeCue = "Straight, then turn right in \(CueFormatter.formattedMeters(seg1Dist))."
            } else {
                routeCue = "Keep straight, \(distText) to \(destinationName)."
            }
        } else {
            routeCue = "Keep straight, \(distText) to \(destinationName)."
        }

        if let hazard = hazardPrefix {
            return "\(hazard) \(routeCue)"
        }
        return routeCue
    }
}
