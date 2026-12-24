import Foundation
import simd

/// Compact occupancy grid snapshot retained for compatibility and helper checks.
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

/// 3D Walked-Path Topological A* Pathfinder ("Teach-and-Repeat").
/// - Routes STRICTLY along 3D paths the user has physically walked (never cuts through unscanned mesh gaps or walls!).
/// - Handles multi-floor 3D staircases naturally via walked node altitudes and proactively announces upcoming stairs up/down.
public enum IndoorPathfinder {
    public static let onHeadingToleranceRadians: Float = 14.0 * .pi / 180.0
    public static let arrivalRadiusMeters: Float = 0.72
    public static let arrivalVerticalToleranceMeters: Float = 1.05

    /// Converts an ARKit landscape-right camera transform into a SceneKit upright portrait camera transform
    /// (exact 6-DOF simulation of the real iPhone camera orientation: +X right, +Y up, -Z forward).
    public static func portraitSceneKitCameraTransform(from arkitCameraTransform: simd_float4x4) -> simd_float4x4 {
        let portraitRotation = simd_float4x4(columns: (
            SIMD4<Float>(0, 1, 0, 0),
            SIMD4<Float>(-1, 0, 0, 0),
            SIMD4<Float>(0, 0, 1, 0),
            SIMD4<Float>(0, 0, 0, 1)
        ))
        return arkitCameraTransform * portraitRotation
    }

    /// Plans a proven walkable 3D route strictly along `walkedNodes` from `userPosition` to `destination`.
    public static func planWalkedRoute(
        from userPosition: SIMD3<Float>,
        userForwardXZ: SIMD2<Float>,
        userRightXZ: SIMD2<Float>,
        to destination: SavedPin,
        walkedNodes: [WalkedNode],
        liveSnapshot: SpatialSnapshot? = nil
    ) -> ActiveNavigationState {
        let startXZ = SIMD2<Float>(userPosition.x, userPosition.z)
        let destXZ = destination.positionXZ
        let horizDistToDest = simd_distance(startXZ, destXZ)
        let vertDistToDest = abs(userPosition.y - destination.y)

        // True 3D arrival check: standing directly underneath an upstairs pin does NOT falsely trigger arrival!
        if horizDistToDest <= arrivalRadiusMeters && vertDistToDest <= arrivalVerticalToleranceMeters {
            return ActiveNavigationState(
                destination: destination,
                waypoints: [startXZ, destXZ],
                waypoints3D: [userPosition, destination.position],
                remainingDistanceMeters: horizDistToDest,
                headingErrorRadians: 0,
                nextWaypoint: destXZ,
                isOnHeading: true,
                upcomingStairs: .none,
                verbalInstruction: "You have arrived at \(destination.name).",
                hasArrived: true
            )
        }

        // Find the 3D A* path strictly across proven walked nodes.
        let nodePath: [WalkedNode]
        if let startID = nearestWalkedNodeID(to: userPosition, in: walkedNodes),
           let goalID = nearestWalkedNodeID(to: destination.position, in: walkedNodes),
           let solved = runWalkedGraphAStar(startID: startID, goalID: goalID, nodes: walkedNodes) {
            nodePath = solved
        } else {
            nodePath = []
        }

        // Build 3D & 2D waypoint chains starting at the user's live position.
        var waypoints3D: [SIMD3<Float>] = [userPosition]
        for node in nodePath {
            if simd_distance(waypoints3D.last!, node.position) >= 0.12 {
                waypoints3D.append(node.position)
            }
        }
        if simd_distance(waypoints3D.last!, destination.position) >= 0.15 {
            waypoints3D.append(destination.position)
        }
        let waypoints2D = waypoints3D.map { SIMD2<Float>($0.x, $0.z) }

        // Compute remaining 3D route distance.
        var totalDist: Float = 0
        for i in 0 ..< max(0, waypoints3D.count - 1) {
            totalDist += simd_distance(waypoints3D[i], waypoints3D[i + 1])
        }
        if totalDist < 0.01 { totalDist = simd_distance(userPosition, destination.position) }

        // Pick a smooth lookahead target (~0.65m..1.05m ahead along the walked chain, stopping at sharp turns!).
        let targetWaypoint = selectLookaheadWaypoint(
            from: startXZ,
            waypoints2D: waypoints2D
        )

        let headingError = signedHeadingError(
            from: startXZ,
            to: targetWaypoint,
            userForwardXZ: userForwardXZ,
            userRightXZ: userRightXZ
        )
        let onHeading = abs(headingError) <= onHeadingToleranceRadians

        // Proactively scan the planned 3D walked route ahead for upcoming staircases!
        let upcomingStairs = forecastUpcomingStairs(
            from: userPosition,
            nodePath: nodePath
        )

        let verbal = formatVerbalGuidance(
            headingErrorRadians: headingError,
            remainingMeters: totalDist,
            destinationName: destination.name,
            waypoints2D: waypoints2D,
            upcomingStairs: upcomingStairs,
            userForwardXZ: userForwardXZ,
            userRightXZ: userRightXZ,
            liveSnapshot: liveSnapshot
        )

        return ActiveNavigationState(
            destination: destination,
            waypoints: waypoints2D,
            waypoints3D: waypoints3D,
            remainingDistanceMeters: totalDist,
            headingErrorRadians: headingError,
            nextWaypoint: targetWaypoint,
            isOnHeading: onHeading,
            upcomingStairs: upcomingStairs,
            verbalInstruction: verbal,
            hasArrived: false
        )
    }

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

    // MARK: - 3D Walked-Graph A*

    private static func nearestWalkedNodeID(to position: SIMD3<Float>, in nodes: [WalkedNode]) -> Int? {
        guard !nodes.isEmpty else { return nil }
        var bestID = nodes[0].id
        var bestScore: Float = .greatestFiniteMagnitude
        for node in nodes {
            let h = hypot(node.x - position.x, node.z - position.z)
            let v = abs(node.y - position.y)
            // Weight vertical difference heavily so we always snap to the user's current floor, not upstairs/downstairs!
            let score = h + 2.8 * v
            if score < bestScore {
                bestScore = score
                bestID = node.id
            }
        }
        return bestID
    }

    private static func runWalkedGraphAStar(startID: Int, goalID: Int, nodes: [WalkedNode]) -> [WalkedNode]? {
        guard startID >= 0, startID < nodes.count, goalID >= 0, goalID < nodes.count else { return nil }
        if startID == goalID { return [nodes[startID]] }

        let goalPos = nodes[goalID].position
        var openSet: [(id: Int, f: Float)] = [(startID, simd_distance(nodes[startID].position, goalPos))]
        var cameFrom: [Int: Int] = [:]
        var gScore: [Int: Float] = [startID: 0]
        var closed = Set<Int>()

        var bestReached = startID
        var bestH = simd_distance(nodes[startID].position, goalPos)

        while !openSet.isEmpty {
            // Pop smallest f-score (graph has <= ~4000 nodes; typically 30..400 in a house -> sub-millisecond!)
            var minIdx = 0
            for i in 1 ..< openSet.count {
                if openSet[i].f < openSet[minIdx].f { minIdx = i }
            }
            let current = openSet.remove(at: minIdx).id

            if current == goalID {
                bestReached = goalID
                break
            }
            if closed.contains(current) { continue }
            closed.insert(current)

            let hCur = simd_distance(nodes[current].position, goalPos)
            if hCur < bestH {
                bestH = hCur
                bestReached = current
            }

            let curG = gScore[current] ?? .greatestFiniteMagnitude
            let curPos = nodes[current].position

            for nextID in nodes[current].neighbors {
                guard nextID >= 0, nextID < nodes.count, !closed.contains(nextID) else { continue }
                let edgeCost = simd_distance(curPos, nodes[nextID].position)
                let tentativeG = curG + edgeCost
                if tentativeG < (gScore[nextID] ?? .greatestFiniteMagnitude) {
                    cameFrom[nextID] = current
                    gScore[nextID] = tentativeG
                    let f = tentativeG + simd_distance(nodes[nextID].position, goalPos)
                    openSet.append((nextID, f))
                }
            }
        }

        var reversed: [WalkedNode] = []
        var cur: Int? = bestReached
        while let id = cur {
            reversed.append(nodes[id])
            cur = cameFrom[id]
        }
        return reversed.reversed()
    }

    /// Selects a smooth lookahead point along the walked chain while stopping cleanly before sharp doorway/hallway turns.
    private static func selectLookaheadWaypoint(from startXZ: SIMD2<Float>, waypoints2D: [SIMD2<Float>]) -> SIMD2<Float> {
        guard waypoints2D.count >= 2 else { return waypoints2D.last ?? startXZ }

        var chosen = waypoints2D[1]
        var prevDir: SIMD2<Float>?
        var walkedDist: Float = 0

        for i in 1 ..< waypoints2D.count {
            let seg = waypoints2D[i] - waypoints2D[i - 1]
            let segLen = simd_length(seg)
            guard segLen > 0.05 else { continue }
            let dir = seg / segLen

            if let pDir = prevDir {
                let dotVal = max(-1.0, min(1.0, simd_dot(pDir, dir)))
                let bendAngle = acos(dotVal)
                // Stop lookahead right at a sharp doorway/hallway corner (> 38°) so we don't steer into the doorframe!
                if bendAngle > 38.0 * .pi / 180.0 && walkedDist >= 0.35 {
                    return waypoints2D[i - 1]
                }
            }
            prevDir = dir
            walkedDist += segLen
            chosen = waypoints2D[i]

            if walkedDist >= 0.85 {
                return chosen
            }
        }
        return chosen
    }

    /// Proactively scans the planned 3D walked route ahead (up to 2.6m) for staircases so ClearPath
    /// remembers exact stair locations and direction (up vs. down) before your feet reach them!
    private static func forecastUpcomingStairs(
        from userPosition: SIMD3<Float>,
        nodePath: [WalkedNode]
    ) -> UpcomingRouteStairs {
        guard nodePath.count >= 2 else { return .none }

        // Check if user is currently on a stair segment right now.
        if nodePath[0].isStairNode {
            let lookIdx = min(nodePath.count - 1, 3)
            let dy = nodePath[lookIdx].y - nodePath[0].y
            if dy >= 0.14 { return .currentlyOnStairsUp }
            if dy <= -0.14 { return .currentlyOnStairsDown }
        }

        // Otherwise scan ahead along the planned walked nodes up to 2.6m for upcoming elevation climbs/drops.
        var distAccum: Float = simd_distance(userPosition, nodePath[0].position)
        for i in 0 ..< (nodePath.count - 1) {
            let a = nodePath[i]
            let b = nodePath[i + 1]
            let segDist = simd_distance(a.position, b.position)
            let segDY = b.y - a.y
            let distToNext = distAccum + segDist

            if distToNext <= 2.6 && (b.isStairNode || abs(segDY) >= 0.14) {
                // Inspect the net climb/drop across the stair span (up to 4 nodes ahead).
                let endIdx = min(nodePath.count - 1, i + 4)
                let netDY = nodePath[endIdx].y - a.y
                if netDY >= 0.22 {
                    return distToNext <= 0.25 ? .currentlyOnStairsUp : .goingUp(distanceMeters: distToNext)
                } else if netDY <= -0.22 {
                    return distToNext <= 0.25 ? .currentlyOnStairsDown : .goingDown(distanceMeters: distToNext)
                }
            }

            distAccum = distToNext
            if distAccum > 2.6 { break }
        }

        return .none
    }

    private static func formatVerbalGuidance(
        headingErrorRadians: Float,
        remainingMeters: Float,
        destinationName: String,
        waypoints2D: [SIMD2<Float>],
        upcomingStairs: UpcomingRouteStairs,
        userForwardXZ: SIMD2<Float>,
        userRightXZ: SIMD2<Float>,
        liveSnapshot: SpatialSnapshot?
    ) -> String {
        let deg = headingErrorRadians * 180.0 / .pi
        let distText = CueFormatter.formattedMeters(remainingMeters)

        // 1. Prioritize live immediate hazards AND planned walked-route stairs!
        var hazardPrefix: String?
        if let snap = liveSnapshot, snap.trackingGood {
            let center = snap.sectors[Sector.center.rawValue]
            if snap.stairsState == .stairsDownAhead {
                hazardPrefix = "Careful, stairs going down ahead."
            } else if snap.stairsState == .stairsUpAhead {
                hazardPrefix = "Stairs going up ahead."
            } else if snap.dropOff == .confirmed {
                hazardPrefix = "Careful, drop-off ahead."
            } else if snap.stepUpDetected {
                hazardPrefix = "Low step ahead."
            } else if snap.glassHazard == .mirror {
                hazardPrefix = "Mirror ahead."
            } else if snap.glassHazard == .windowOrGlass {
                hazardPrefix = "Glass ahead."
            } else if center.proximity == .stop && upcomingStairs == .none {
                let obj = center.qualitativeDescription
                let capObj = obj.prefix(1).uppercased() + obj.dropFirst()
                if let openAz = snap.clearestHeadingAzimuthRadians,
                   snap.clearestHeadingDistanceMeters >= 1.3,
                   abs(openAz) > 10.0 * .pi / 180.0 {
                    hazardPrefix = "\(capObj) directly ahead, step \(CueFormatter.directionPhrase(azimuthRadians: openAz))."
                } else {
                    hazardPrefix = "\(capObj) directly ahead."
                }
            }
        }

        // Proactive stair memory from the 3D walked graph (fires even before LiDAR tilts down onto the steps!).
        if hazardPrefix == nil {
            switch upcomingStairs {
            case .currentlyOnStairsDown:
                hazardPrefix = "Continue down the stairs."
            case .currentlyOnStairsUp:
                hazardPrefix = "Continue up the stairs."
            case .goingDown(let d):
                hazardPrefix = "Stairs going down in \(CueFormatter.formattedMeters(d))."
            case .goingUp(let d):
                hazardPrefix = "Stairs going up in \(CueFormatter.formattedMeters(d))."
            case .none:
                break
            }
        }

        // 2. Turn / straight instruction along the walked path.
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
        } else {
            routeCue = "Keep straight, \(distText) to \(destinationName)."
        }

        if let hazard = hazardPrefix {
            return "\(hazard) \(routeCue)"
        }
        return routeCue
    }
}
