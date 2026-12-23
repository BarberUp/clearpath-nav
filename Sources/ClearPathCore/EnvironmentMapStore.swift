import Foundation
import simd

public struct MapCellKey: Hashable, Codable, Sendable {
    public let gx: Int
    public let gz: Int
    public let floor: Int

    public init(gx: Int, gz: Int, floor: Int = 0) {
        self.gx = gx
        self.gz = gz
        self.floor = floor
    }
}

public enum CellKind: UInt8, Codable, Sendable {
    case free = 0
    case hard = 1
    case soft = 2
    case unknown = 3
}

public struct MapCell: Sendable {
    public let key: MapCellKey
    public let kind: CellKind
    public let confidence: Float

    public init(key: MapCellKey, kind: CellKind, confidence: Float) {
        self.key = key
        self.kind = kind
        self.confidence = confidence
    }
}

public struct MappedObject: Identifiable, Codable, Sendable {
    public let id: UUID
    public var x: Float
    public var y: Float
    public var z: Float
    public var floor: Int
    public var name: String
    public var materialDescriptor: String?
    public var hardness: SurfaceHardness
    public var isUserCorrected: Bool
    public var seenCount: Int

    public var position: SIMD3<Float> {
        SIMD3<Float>(x, y, z)
    }

    public init(
        id: UUID = UUID(),
        position: SIMD3<Float>,
        floor: Int = 0,
        name: String,
        materialDescriptor: String? = nil,
        hardness: SurfaceHardness,
        isUserCorrected: Bool = false,
        seenCount: Int = 1
    ) {
        self.id = id
        self.x = position.x
        self.y = position.y
        self.z = position.z
        self.floor = floor
        self.name = name
        self.materialDescriptor = materialDescriptor
        self.hardness = hardness
        self.isUserCorrected = isUserCorrected
        self.seenCount = seenCount
    }
}

public struct MapRenderSnapshot: Sendable {
    public let cellSize: Float
    public let currentFloor: Int
    public let occupiedCells: [MapCell]
    public let freeCells: [MapCellKey]
    public let pathPoints: [SIMD2<Float>]
    public let objects: [MappedObject]
    public let pins: [SavedPin]
    public let userPositionXZ: SIMD2<Float>
    public let userForwardXZ: SIMD2<Float>
    public let userRightXZ: SIMD2<Float>

    public static let empty = MapRenderSnapshot(
        cellSize: 0.16,
        currentFloor: 0,
        occupiedCells: [],
        freeCells: [],
        pathPoints: [],
        objects: [],
        pins: [],
        userPositionXZ: SIMD2<Float>(0, 0),
        userForwardXZ: SIMD2<Float>(0, -1),
        userRightXZ: SIMD2<Float>(1, 0)
    )
}

/// Self-healing 2D log-odds occupancy map & 3D spatial object memory.
/// - Ray-carving erases false or moved walls automatically whenever LiDAR sees past them.
/// - Walking over any cell immediately clears it so you can never walk through a phantom wall.
/// - Detected people are strictly excluded so moving humans never leave fake walls.
/// - Multi-floor separation prevents upstairs and downstairs layouts from colliding.
public final class EnvironmentMapStore {
    public let cellSize: Float

    private struct CellRecord: Codable {
        var kind: CellKind
        var logOdds: Int // -10 (definitely free) ... +14 (definitely occupied)
    }

    private struct PersistedPayload: Codable {
        let cellSize: Float
        let cells: [PersistedCell]
        let objects: [MappedObject]
        let pins: [SavedPin]?
    }

    private struct PersistedCell: Codable {
        let gx: Int
        let gz: Int
        let floor: Int
        let kind: CellKind
        let logOdds: Int
    }

    private let lock = NSRecursiveLock()
    private var cells: [MapCellKey: CellRecord] = [:]
    private var pathByFloor: [Int: [SIMD2<Float>]] = [:]
    private var objects: [MappedObject] = []
    private var pins: [SavedPin] = []

    private var lastUserPosXZ = SIMD2<Float>(0, 0)
    private var lastUserForwardXZ = SIMD2<Float>(0, -1)
    private var lastUserRightXZ = SIMD2<Float>(1, 0)
    private var currentFloor: Int = 0

    private let maxCells = 22_000
    private let maxObjects = 160

    public init(cellSize: Float = 0.16) {
        self.cellSize = cellSize
    }

    /// Projects a world XZ coordinate into heading-up screen-aligned meter offsets `(screenRight, screenDown)`:
    /// - Straight ahead of user -> `(0, -d)` (UP on screen)
    /// - To user's right -> `(+d, 0)` (RIGHT on screen)
    /// - To user's left -> `(-d, 0)` (LEFT on screen)
    @inline(__always)
    public static func projectWorldToHeadingUp(
        worldXZ: SIMD2<Float>,
        userXZ: SIMD2<Float>,
        forwardXZ: SIMD2<Float>,
        rightXZ: SIMD2<Float>
    ) -> SIMD2<Float> {
        let delta = worldXZ - userXZ
        let screenRight = delta.x * rightXZ.x + delta.y * rightXZ.y
        let screenDown = -(delta.x * forwardXZ.x + delta.y * forwardXZ.y)
        return SIMD2<Float>(screenRight, screenDown)
    }

    public func reset() {
        lock.lock()
        cells.removeAll()
        pathByFloor.removeAll()
        objects.removeAll()
        pins.removeAll()
        lastUserPosXZ = SIMD2<Float>(0, 0)
        lastUserForwardXZ = SIMD2<Float>(0, -1)
        lastUserRightXZ = SIMD2<Float>(1, 0)
        currentFloor = 0
        lock.unlock()
    }

    @discardableResult
    public func addPin(name: String, at position: SIMD3<Float>, floor: Int) -> SavedPin {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        let pin = SavedPin(name: trimmed.isEmpty ? "Pin \(pins.count + 1)" : trimmed, position: position, floor: floor)
        lock.lock()
        pins.append(pin)
        lock.unlock()
        return pin
    }

    public func removePin(id: UUID) {
        lock.lock()
        pins.removeAll { $0.id == id }
        lock.unlock()
    }

    public func allPins() -> [SavedPin] {
        lock.lock()
        defer { lock.unlock() }
        return pins
    }

    public func pathfindingGrid(forFloor floor: Int) -> PathfindingGrid {
        lock.lock()
        defer { lock.unlock() }
        var occupied = Set<MapCellKey>()
        for (key, rec) in cells where key.floor == floor && rec.logOdds >= 3 && rec.kind != .free {
            occupied.insert(key)
        }
        return PathfindingGrid(cellSize: cellSize, occupiedCells: occupied, floor: floor)
    }

    /// Integrates LiDAR rays into the log-odds 2D map, carving free space and excluding people.
    public func ingestFrame(
        worldPoints: [SIMD3<Float>],
        basis: CameraHeadingBasis,
        floorY: Float,
        floorLevel: Int = 0,
        detectedPeople: [DetectedPerson] = [],
        hardnessForPoint: ((SIMD3<Float>) -> SurfaceHardness)? = nil
    ) {
        let userXZ = SIMD2<Float>(basis.position.x, basis.position.z)
        let forwardXZ = SIMD2<Float>(basis.horizontalForward.x, basis.horizontalForward.z)
        let rightXZ = SIMD2<Float>(basis.horizontalRight.x, basis.horizontalRight.z)

        lock.lock()
        defer { lock.unlock() }

        lastUserPosXZ = userXZ
        lastUserForwardXZ = forwardXZ
        lastUserRightXZ = rightXZ
        currentFloor = floorLevel

        // Append breadcrumb every 0.22m walked on this floor.
        var floorTrail = pathByFloor[floorLevel] ?? []
        if let last = floorTrail.last {
            if simd_distance(last, userXZ) >= 0.22 {
                floorTrail.append(userXZ)
                if floorTrail.count > 2_000 {
                    floorTrail.removeFirst(200)
                }
                pathByFloor[floorLevel] = floorTrail
            }
        } else {
            floorTrail.append(userXZ)
            pathByFloor[floorLevel] = floorTrail
        }

        // 1. Force-clear the user's own physical footprint (~0.38m radius) so you can NEVER walk through a stale wall.
        let userCell = cellKey(x: userXZ.x, z: userXZ.y, floor: floorLevel)
        for dx in -2 ... 2 {
            for dz in -2 ... 2 {
                guard dx * dx + dz * dz <= 5 else { continue }
                let k = MapCellKey(gx: userCell.gx + dx, gz: userCell.gz + dz, floor: floorLevel)
                cells[k] = CellRecord(kind: .free, logOdds: -8)
            }
        }

        // 2. Also clear any stale cells where a detected person is currently standing so moving people never leave walls.
        for person in detectedPeople {
            let pCell = cellKey(x: person.worldPosition.x, z: person.worldPosition.z, floor: floorLevel)
            for dx in -2 ... 2 {
                for dz in -2 ... 2 {
                    let k = MapCellKey(gx: pCell.gx + dx, gz: pCell.gz + dz, floor: floorLevel)
                    if let existing = cells[k], existing.logOdds > 0 && existing.logOdds < 9 {
                        cells[k] = CellRecord(kind: .free, logOdds: max(-4, existing.logOdds - 4))
                    }
                }
            }
        }

        // 3. Subsample LiDAR points (~360 rays/frame) for fast ray-carving + obstacle marking.
        let strideStep = max(1, worldPoints.count / 360)
        for idx in stride(from: 0, to: worldPoints.count, by: strideStep) {
            let pt = worldPoints[idx]
            let height = pt.y - floorY
            let dx = pt.x - userXZ.x
            let dz = pt.z - userXZ.y
            let horizDist = hypot(dx, dz)
            guard horizDist >= 0.30, horizDist <= 3.60 else { continue }

            // Strictly exclude any depth point near a detected person!
            let nearPerson = detectedPeople.contains { p in
                hypot(pt.x - p.worldPosition.x, pt.z - p.worldPosition.z) <= 0.70
            }
            if nearPerson {
                continue
            }

            let isFloorHit = (height >= -0.14 && height <= 0.14)
            let isObstacleHit = (height >= 0.22 && height <= 1.95)
            guard isFloorHit || isObstacleHit else { continue }

            // Carve free space strictly along the ray from user up to (horizDist - 0.26m).
            // This makes old wrong walls, opened doors, and moved furniture disappear automatically!
            let carveEndDist = isFloorHit ? horizDist : max(0.0, horizDist - 0.26)
            if carveEndDist >= 0.30 {
                let dirX = dx / horizDist
                let dirZ = dz / horizDist
                var stepDist: Float = 0.28
                while stepDist <= carveEndDist {
                    let rx = userXZ.x + dirX * stepDist
                    let rz = userXZ.y + dirZ * stepDist
                    let k = cellKey(x: rx, z: rz, floor: floorLevel)
                    if var rec = cells[k] {
                        rec.logOdds = max(-10, rec.logOdds - 1)
                        if rec.logOdds <= 0 {
                            rec.kind = .free
                        }
                        cells[k] = rec
                    } else if cells.count < maxCells {
                        cells[k] = CellRecord(kind: .free, logOdds: -1)
                    }
                    stepDist += cellSize
                }
            }

            // Mark obstacle hit cell with positive log-odds.
            if isObstacleHit {
                var hardness: SurfaceHardness = .unknown
                for obj in objects where obj.isUserCorrected && obj.floor == floorLevel {
                    if hypot(obj.x - pt.x, obj.z - pt.z) <= 0.55 {
                        hardness = obj.hardness
                        break
                    }
                }
                if hardness == .unknown {
                    hardness = hardnessForPoint?(pt) ?? .unknown
                }
                // Extra guard: never bake person-classified points into the map.
                if hardness == .person { continue }

                let mappedKind: CellKind
                switch hardness {
                case .hard: mappedKind = .hard
                case .soft: mappedKind = .soft
                case .unknown, .person: mappedKind = .unknown
                }

                let key = cellKey(x: pt.x, z: pt.z, floor: floorLevel)
                if var rec = cells[key] {
                    rec.logOdds = min(14, rec.logOdds + 3)
                    if rec.logOdds > 0 {
                        if mappedKind != .unknown || rec.kind == .free {
                            rec.kind = mappedKind
                        }
                    }
                    cells[key] = rec
                } else if cells.count < maxCells {
                    cells[key] = CellRecord(kind: mappedKind, logOdds: 3)
                }
            }
        }
    }

    public func lookupObject(near worldPoint: SIMD3<Float>, maxHorizontalRadius: Float = 0.78) -> ObjectIdentity? {
        lock.lock()
        defer { lock.unlock() }

        var bestCorrected: (dist: Float, obj: MappedObject)?
        var bestAuto: (dist: Float, obj: MappedObject)?

        for obj in objects {
            let horizDist = hypot(obj.x - worldPoint.x, obj.z - worldPoint.z)
            let vertDist = abs(obj.y - worldPoint.y)
            guard horizDist <= maxHorizontalRadius, vertDist <= 1.15 else { continue }

            if obj.isUserCorrected {
                if bestCorrected == nil || horizDist < bestCorrected!.dist {
                    bestCorrected = (horizDist, obj)
                }
            } else if obj.seenCount >= 2 {
                if bestAuto == nil || horizDist < bestAuto!.dist {
                    bestAuto = (horizDist, obj)
                }
            }
        }

        if let match = bestCorrected?.obj {
            return ObjectIdentity(
                name: match.name,
                materialDescriptor: match.materialDescriptor,
                hardness: match.hardness,
                isUserCorrected: true
            )
        }
        if let match = bestAuto?.obj {
            return ObjectIdentity(
                name: match.name,
                materialDescriptor: match.materialDescriptor,
                hardness: match.hardness,
                isUserCorrected: false
            )
        }
        return nil
    }

    @discardableResult
    public func recordUserCorrection(
        at worldPoint: SIMD3<Float>,
        floorLevel: Int = 0,
        name: String,
        materialDescriptor: String? = nil,
        hardness: SurfaceHardness
    ) -> MappedObject {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        let cleanName = trimmed.isEmpty ? hardness.displayName.lowercased() : trimmed

        lock.lock()
        defer { lock.unlock() }

        if hardness == .hard || hardness == .soft {
            let centerCell = cellKey(x: worldPoint.x, z: worldPoint.z, floor: floorLevel)
            let cellKind: CellKind = (hardness == .soft) ? .soft : .hard
            for dx in -2 ... 2 {
                for dz in -2 ... 2 {
                    let k = MapCellKey(gx: centerCell.gx + dx, gz: centerCell.gz + dz, floor: floorLevel)
                    if var rec = cells[k], rec.logOdds > 0 {
                        rec.kind = cellKind
                        rec.logOdds = max(rec.logOdds, 6)
                        cells[k] = rec
                    }
                }
            }
        }

        if let idx = objects.firstIndex(where: {
            $0.floor == floorLevel && hypot($0.x - worldPoint.x, $0.z - worldPoint.z) <= 0.75
        }) {
            objects[idx].x = worldPoint.x
            objects[idx].y = worldPoint.y
            objects[idx].z = worldPoint.z
            objects[idx].name = cleanName
            objects[idx].materialDescriptor = materialDescriptor
            objects[idx].hardness = hardness
            objects[idx].isUserCorrected = true
            objects[idx].seenCount += 1
            return objects[idx]
        }

        let created = MappedObject(
            position: worldPoint,
            floor: floorLevel,
            name: cleanName,
            materialDescriptor: materialDescriptor,
            hardness: hardness,
            isUserCorrected: true,
            seenCount: 3
        )
        objects.append(created)
        if objects.count > maxObjects {
            if let evictIdx = objects.firstIndex(where: { !$0.isUserCorrected }) {
                objects.remove(at: evictIdx)
            }
        }
        return created
    }

    public func upsertAutoObject(at worldPoint: SIMD3<Float>, floorLevel: Int = 0, identity: ObjectIdentity) {
        let lower = identity.name.lowercased()
        guard identity.hardness != .person,
              lower != "person",
              lower != "people",
              lower != "object",
              lower != "obstacle",
              lower != "wall",
              lower != "clear",
              lower != "floor" else { return }

        lock.lock()
        defer { lock.unlock() }

        if objects.contains(where: {
            $0.isUserCorrected && $0.floor == floorLevel && hypot($0.x - worldPoint.x, $0.z - worldPoint.z) <= 0.85
        }) {
            return
        }

        if let idx = objects.firstIndex(where: {
            !$0.isUserCorrected
                && $0.floor == floorLevel
                && $0.name.lowercased() == lower
                && hypot($0.x - worldPoint.x, $0.z - worldPoint.z) <= 0.80
        }) {
            objects[idx].x = objects[idx].x * 0.75 + worldPoint.x * 0.25
            objects[idx].z = objects[idx].z * 0.75 + worldPoint.z * 0.25
            objects[idx].seenCount += 1
            if identity.hardness != .unknown {
                objects[idx].hardness = identity.hardness
            }
            if let mat = identity.materialDescriptor {
                objects[idx].materialDescriptor = mat
            }
            return
        }

        guard objects.count < maxObjects else { return }
        objects.append(
            MappedObject(
                position: worldPoint,
                floor: floorLevel,
                name: identity.name,
                materialDescriptor: identity.materialDescriptor,
                hardness: identity.hardness,
                isUserCorrected: false,
                seenCount: 1
            )
        )
    }

    public func renderSnapshot() -> MapRenderSnapshot {
        lock.lock()
        defer { lock.unlock() }

        var occupied: [MapCell] = []
        var free: [MapCellKey] = []
        occupied.reserveCapacity(cells.count / 2)
        free.reserveCapacity(cells.count / 2)

        for (key, record) in cells where key.floor == currentFloor {
            if record.logOdds >= 3 && record.kind != .free {
                let conf = min(1.0, Float(record.logOdds) / 10.0)
                occupied.append(MapCell(key: key, kind: record.kind, confidence: conf))
            } else if record.logOdds <= -1 {
                free.append(key)
            }
        }

        let visibleObjects = objects.filter { $0.floor == currentFloor && ($0.isUserCorrected || $0.seenCount >= 2) }
        let visiblePins = pins.filter { $0.floor == currentFloor }

        return MapRenderSnapshot(
            cellSize: cellSize,
            currentFloor: currentFloor,
            occupiedCells: occupied,
            freeCells: free,
            pathPoints: pathByFloor[currentFloor] ?? [],
            objects: visibleObjects,
            pins: visiblePins,
            userPositionXZ: lastUserPosXZ,
            userForwardXZ: lastUserForwardXZ,
            userRightXZ: lastUserRightXZ
        )
    }

    public func exportJSON() -> Data? {
        lock.lock()
        let persistedCells = cells.map {
            PersistedCell(gx: $0.key.gx, gz: $0.key.gz, floor: $0.key.floor, kind: $0.value.kind, logOdds: $0.value.logOdds)
        }
        let payload = PersistedPayload(cellSize: cellSize, cells: persistedCells, objects: objects, pins: pins)
        lock.unlock()
        return try? JSONEncoder().encode(payload)
    }

    public func importJSON(_ data: Data) -> Bool {
        guard let payload = try? JSONDecoder().decode(PersistedPayload.self, from: data) else {
            return false
        }
        lock.lock()
        cells.removeAll()
        for c in payload.cells {
            cells[MapCellKey(gx: c.gx, gz: c.gz, floor: c.floor)] = CellRecord(kind: c.kind, logOdds: c.logOdds)
        }
        objects = payload.objects
        pins = payload.pins ?? []
        lock.unlock()
        return true
    }

    private func cellKey(x: Float, z: Float, floor floorLevel: Int) -> MapCellKey {
        MapCellKey(
            gx: Int(Foundation.floor(x / cellSize)),
            gz: Int(Foundation.floor(z / cellSize)),
            floor: floorLevel
        )
    }
}
