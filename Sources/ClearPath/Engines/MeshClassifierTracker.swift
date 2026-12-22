import ARKit
import ClearPathCore
import Foundation
import simd

/// Maintains a lightweight spatial cache of ARKit LiDAR mesh classifications
/// (`wall`, `door`, `table`, `seat`, `window`) so nearby obstacles get meaningful labels.
final class MeshClassifierTracker {
    private struct ClassifiedPoint {
        let position: SIMD3<Float>
        let kind: SurfaceKind
    }

    private let lock = NSLock()
    private var samplesByAnchor: [UUID: [ClassifiedPoint]] = [:]

    func reset() {
        lock.lock()
        samplesByAnchor.removeAll()
        lock.unlock()
    }

    func removeAnchors(_ anchors: [ARAnchor]) {
        lock.lock()
        for anchor in anchors {
            samplesByAnchor.removeValue(forKey: anchor.identifier)
        }
        lock.unlock()
    }

    /// Samples classified face centroids from updated `ARMeshAnchor`s.
    func update(meshAnchors: [ARMeshAnchor]) {
        var updates: [(UUID, [ClassifiedPoint])] = []
        updates.reserveCapacity(meshAnchors.count)

        for anchor in meshAnchors {
            let extracted = extractSamples(from: anchor)
            updates.append((anchor.identifier, extracted))
        }

        lock.lock()
        for (id, pts) in updates {
            samplesByAnchor[id] = pts
        }
        lock.unlock()
    }

    /// Finds the closest labeled object near `worldPoint` within `maxRadiusMeters`.
    func lookupSurface(near worldPoint: SIMD3<Float>, maxRadiusMeters: Float = 0.50) -> SurfaceKind {
        let maxRadiusSq = maxRadiusMeters * maxRadiusMeters
        var bestDistSq = maxRadiusSq
        var bestKind: SurfaceKind = .unknown

        lock.lock()
        let allBuckets = samplesByAnchor.values
        for bucket in allBuckets {
            for sample in bucket {
                let dSq = simd_distance_squared(sample.position, worldPoint)
                if dSq < bestDistSq {
                    bestDistSq = dSq
                    bestKind = sample.kind
                }
            }
        }
        lock.unlock()

        return bestKind
    }

    private func extractSamples(from anchor: ARMeshAnchor) -> [ClassifiedPoint] {
        let geometry = anchor.geometry
        guard let classification = geometry.classification else { return [] }

        let faces = geometry.faces
        let vertices = geometry.vertices
        let faceCount = faces.count
        guard faceCount > 0, faces.indexCountPerPrimitive == 3 else { return [] }

        // Subsample faces to keep lookup fast (< ~80 samples per mesh chunk).
        let step = max(1, faceCount / 64)
        var results: [ClassifiedPoint] = []
        results.reserveCapacity(min(faceCount, 64))

        let transform = anchor.transform
        let classBasePtr = classification.buffer.contents()
        let vertexBasePtr = vertices.buffer.contents()
        let indexBasePtr = faces.buffer.contents()

        for faceIdx in stride(from: 0, to: faceCount, by: step) {
            let classPtr = classBasePtr.advanced(by: classification.offset + faceIdx * classification.stride)
            let rawClass = classPtr.assumingMemoryBound(to: UInt8.self).pointee
            let kind = mapClassification(ARMeshClassification(rawValue: Int(rawClass)) ?? .none)

            // Skip floor/ceiling/unknown so obstacles near the ground don't get mislabeled as "floor".
            guard kind != .unknown, kind != .floor, kind != .ceiling else { continue }

            // Read the first vertex index of the triangle as an approximate position (fast & accurate to ~5cm).
            let indexByteOffset = faceIdx * 3 * faces.bytesPerIndex
            let vertexIndex: Int
            if faces.bytesPerIndex == 4 {
                vertexIndex = Int(indexBasePtr.loadUnaligned(fromByteOffset: indexByteOffset, as: UInt32.self))
            } else if faces.bytesPerIndex == 2 {
                vertexIndex = Int(indexBasePtr.loadUnaligned(fromByteOffset: indexByteOffset, as: UInt16.self))
            } else {
                continue
            }

            guard vertexIndex >= 0, vertexIndex < vertices.count else { continue }
            let vertOffset = vertices.offset + vertexIndex * vertices.stride
            let vx = vertexBasePtr.loadUnaligned(fromByteOffset: vertOffset, as: Float.self)
            let vy = vertexBasePtr.loadUnaligned(fromByteOffset: vertOffset + 4, as: Float.self)
            let vz = vertexBasePtr.loadUnaligned(fromByteOffset: vertOffset + 8, as: Float.self)
            let world4 = transform * SIMD4<Float>(vx, vy, vz, 1.0)
            results.append(ClassifiedPoint(position: SIMD3<Float>(world4.x, world4.y, world4.z), kind: kind))
        }

        return results
    }

    private func mapClassification(_ value: ARMeshClassification) -> SurfaceKind {
        switch value {
        case .wall: return .wall
        case .door: return .door
        case .table: return .table
        case .seat: return .seat
        case .floor: return .floor
        case .ceiling: return .ceiling
        case .window: return .window
        case .none: return .unknown
        @unknown default: return .unknown
        }
    }
}
