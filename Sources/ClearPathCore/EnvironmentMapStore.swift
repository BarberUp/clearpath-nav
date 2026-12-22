import Foundation
import simd

public struct MapCellKey: Hashable, Codable, Sendable {
    public let gx: Int
    public let gz: Int

    public init(gx: Int, gz: Int) {
        self.gx = gx
        self.gz = gz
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
    public let hits: Int

    public init(key: MapCellKey, kind: CellKind, hits: Int) {
        self.key = key
        self.kind = kind
        self.hits = hits
    }
}

public struct MappedObject: Identifiable, Codable, Sendable {
    public let id: UUID
    public var x: Float
    public var y: Float
    public var z: Float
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
        self.name = name
        self.materialDescriptor = materialDescriptor
        self.hardness = hardness
        self.isUserCorrected = isUserCorrected
        self.seenCount = seenCount
    }
}

public struct MapRenderSnapshot: Sendable {
    public let cellSize: Float
    public let occupiedCells: [MapCell]
    public let freeCells: [MapCellKey]
    public let pathPoints: [SIMD2<Float>]
    public let objects: [MappedObject]
    public let userPositionXZ: SIMD2<Float>
    public let userYawRadians: Float

    public static let empty = MapRenderSnapshot(
        cellSize: 0.16,
        occupiedCells: [],
        freeCells: [],
        pathPoints: [],
        objects: [],
        userPositionXZ: SIMD2<Float>(0, 0),
        userYawRadians: 0
    )
}

/// Live 2D occupancy map & 3D object memory built continuously as you walk through a space.
/// Stores both auto-discovered furniture/landmarks and permanent user-corrected object identities.
public final class EnvironmentMapStore {
    public let cellSize: Float

    private struct CellRecord: Codable {
        var kind: CellKind
        var hits: Int
    }

    private struct PersistedPayload: Codable {
        let cellSize: Float
        let cells: [PersistedCell]
        let objects: [MappedObject]
    }

    private struct PersistedCell: Codable {
        let gx: Int
        let gz: Int
        let kind: CellKind
        let hits: Int
    }

    private let lock = NSRecursiveLock()
    private var cells: [MapCellKey: CellRecord] = [:]
    private var pathPoints: [SIMD2<Float>] = []
    private var objects: [MappedObject] = []
    private var lastUserPosXZ = SIMD2<Float>(0, 0)
    private var lastUserYaw: Float = 0

    private let maxCells = 18_000
    private let maxObjects = 160

    public init(cellSize: Float = 0.16) {
        self.cellSize = cellSize
    }

    public func reset() {
        lock.lock()
        cells.removeAll()
        pathPoints.removeAll()
        objects.removeAll()
        lastUserPosXZ = SIMD2<Float>(0, 0)
        lastUserYaw = 0
        lock.unlock()
    }

    /// Integrates body-height obstacle points and explored free space into the 2D floorplan.
    public func ingestFrame(
        worldPoints: [SIMD3<Float>],
        basis: CameraHeadingBasis,
        floorY: Float,
        hardnessForPoint: ((SIMD3<Float>) -> SurfaceHardness)? = nil
    ) {
        let userXZ = SIMD2<Float>(basis.position.x, basis.position.z)

        lock.lock()
        defer { lock.unlock() }

        lastUserPosXZ = userXZ
        lastUserYaw = basis.yawRadians

        // Append breadcrumb every 0.22m walked.
        if let last = pathPoints.last {
            if simd_distance(last, userXZ) >= 0.22 {
                pathPoints.append(userXZ)
                if pathPoints.count > 2_000 {
                    pathPoints.removeFirst(200)
                }
            }
        } else {
            pathPoints.append(userXZ)
        }

        // Mark immediate standing footprint as free walkable space.
        let userCell = cellKey(x: userXZ.x, z: userXZ.y)
        for dx in -1 ... 1 {
            for dz in -1 ... 1 {
                let k = MapCellKey(gx: userCell.gx + dx, gz: userCell.gz + dz)
                if cells[k] == nil {
                    cells[k] = CellRecord(kind: .free, hits: 1)
                }
            }
        }

        // Subsample points for fast map rasterization (~400–800 points per frame).
        let strideStep = max(1, worldPoints.count / 480)
        for idx in stride(from: 0, to: worldPoints.count, by: strideStep) {
            let pt = worldPoints[idx]
            let height = pt.y - floorY
            let horizDist = hypot(pt.x - userXZ.x, pt.z - userXZ.y)
            guard horizDist >= 0.30, horizDist <= 3.80 else { continue }

            let key = cellKey(x: pt.x, z: pt.z)

            if height >= -0.10 && height <= 0.14 {
                // Confirmed walkable floor point -> mark as free unless already strongly occupied.
                if let existing = cells[key] {
                    if existing.kind == .free {
                        cells[key] = CellRecord(kind: .free, hits: min(30, existing.hits + 1))
                    }
                } else if cells.count < maxCells {
                    cells[key] = CellRecord(kind: .free, hits: 1)
                }
            } else if height >= 0.20 && height <= 1.95 {
                // Solid body-height obstacle -> mark occupied with material kind.
                // Check already-locked map objects first before calling external fallback.
                var hardness: SurfaceHardness = .unknown
                for obj in objects where obj.isUserCorrected {
                    if hypot(obj.x - pt.x, obj.z - pt.z) <= 0.55 {
                        hardness = obj.hardness
                        break
                    }
                }
                if hardness == .unknown {
                    hardness = hardnessForPoint?(pt) ?? .unknown
                }
                let mappedKind: CellKind
                switch hardness {
                case .hard: mappedKind = .hard
                case .soft: mappedKind = .soft
                case .person: continue // Don't bake moving people into the static floorplan!
                case .unknown: mappedKind = .unknown
                }

                if var existing = cells[key] {
                    if existing.kind == .free {
                        existing = CellRecord(kind: mappedKind, hits: 1)
                    } else {
                        existing.hits = min(60, existing.hits + 1)
                        if mappedKind != .unknown {
                            existing.kind = mappedKind
                        }
                    }
                    cells[key] = existing
                } else if cells.count < maxCells {
                    cells[key] = CellRecord(kind: mappedKind, hits: 1)
                }
            }
        }
    }

    /// Looks up a previously learned object near `worldPoint`, giving permanent priority to user corrections.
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

    /// Permanently saves a user's manual object correction at `worldPoint`.
    @discardableResult
    public func recordUserCorrection(
        at worldPoint: SIMD3<Float>,
        name: String,
        materialDescriptor: String? = nil,
        hardness: SurfaceHardness
    ) -> MappedObject {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        let cleanName = trimmed.isEmpty ? hardness.displayName.lowercased() : trimmed

        lock.lock()
        defer { lock.unlock() }

        // Update nearby occupied cells to match the user's chosen hardness.
        if hardness == .hard || hardness == .soft {
            let centerCell = cellKey(x: worldPoint.x, z: worldPoint.z)
            let cellKind: CellKind = (hardness == .soft) ? .soft : .hard
            for dx in -2 ... 2 {
                for dz in -2 ... 2 {
                    let k = MapCellKey(gx: centerCell.gx + dx, gz: centerCell.gz + dz)
                    if var rec = cells[k], rec.kind != .free {
                        rec.kind = cellKind
                        rec.hits = max(rec.hits, 8)
                        cells[k] = rec
                    }
                }
            }
        }

        // Update existing nearby object if within 0.75m, otherwise append a new pin.
        if let idx = objects.firstIndex(where: {
            hypot($0.x - worldPoint.x, $0.z - worldPoint.z) <= 0.75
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
            name: cleanName,
            materialDescriptor: materialDescriptor,
            hardness: hardness,
            isUserCorrected: true,
            seenCount: 3
        )
        objects.append(created)
        if objects.count > maxObjects {
            // Evict oldest non-user-corrected object first.
            if let evictIdx = objects.firstIndex(where: { !$0.isUserCorrected }) {
                objects.remove(at: evictIdx)
            }
        }
        return created
    }

    /// Adds or merges an auto-recognized named object onto the map without overriding user corrections.
    public func upsertAutoObject(at worldPoint: SIMD3<Float>, identity: ObjectIdentity) {
        let lower = identity.name.lowercased()
        // Don't clutter the map with generic placeholders or moving people.
        guard identity.hardness != .person,
              lower != "object",
              lower != "obstacle",
              lower != "wall",
              lower != "clear",
              lower != "floor" else { return }

        lock.lock()
        defer { lock.unlock() }

        // Never overwrite a nearby user correction.
        if objects.contains(where: {
            $0.isUserCorrected && hypot($0.x - worldPoint.x, $0.z - worldPoint.z) <= 0.85
        }) {
            return
        }

        // Merge with an existing nearby auto object of the same name.
        if let idx = objects.firstIndex(where: {
            !$0.isUserCorrected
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
                name: identity.name,
                materialDescriptor: identity.materialDescriptor,
                hardness: identity.hardness,
                isUserCorrected: false,
                seenCount: 1
            )
        )
    }

    /// Produces a thread-safe snapshot for rendering the full-screen 2D environment map.
    public func renderSnapshot() -> MapRenderSnapshot {
        lock.lock()
        defer { lock.unlock() }

        var occupied: [MapCell] = []
        var free: [MapCellKey] = []
        occupied.reserveCapacity(cells.count / 2)
        free.reserveCapacity(cells.count / 2)

        for (key, record) in cells {
            if record.kind == .free {
                free.append(key)
            } else if record.hits >= 2 {
                occupied.append(MapCell(key: key, kind: record.kind, hits: record.hits))
            }
        }

        let visibleObjects = objects.filter { $0.isUserCorrected || $0.seenCount >= 2 }

        return MapRenderSnapshot(
            cellSize: cellSize,
            occupiedCells: occupied,
            freeCells: free,
            pathPoints: pathPoints,
            objects: visibleObjects,
            userPositionXZ: lastUserPosXZ,
            userYawRadians: lastUserYaw
        )
    }

    public func exportJSON() -> Data? {
        lock.lock()
        let persistedCells = cells.map { PersistedCell(gx: $0.key.gx, gz: $0.key.gz, kind: $0.value.kind, hits: $0.value.hits) }
        let payload = PersistedPayload(cellSize: cellSize, cells: persistedCells, objects: objects)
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
            cells[MapCellKey(gx: c.gx, gz: c.gz)] = CellRecord(kind: c.kind, hits: c.hits)
        }
        objects = payload.objects
        lock.unlock()
        return true
    }

    private func cellKey(x: Float, z: Float) -> MapCellKey {
        MapCellKey(gx: Int(floor(x / cellSize)), gz: Int(floor(z / cellSize)))
    }
}
