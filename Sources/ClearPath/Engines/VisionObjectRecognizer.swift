import ARKit
import ClearPathCore
import Foundation
import ImageIO
import simd
import Vision

/// On-device Apple Vision recognizer (zero external models) for:
/// 1. Real-time person detection (`VNDetectHumanRectanglesRequest`) fused with LiDAR torso depth.
/// 2. Region-focused Hard vs. Soft object classification (`VNClassifyImageRequest`) cached in 3D voxels.
final class VisionObjectRecognizer {
    private struct VoxelKey: Hashable {
        let x: Int
        let y: Int
        let z: Int

        init(_ point: SIMD3<Float>, cellSize: Float = 0.45) {
            self.x = Int(floor(point.x / cellSize))
            self.y = Int(floor(point.y / cellSize))
            self.z = Int(floor(point.z / cellSize))
        }
    }

    private struct CachedHardness {
        let hardness: SurfaceHardness
        let timestamp: TimeInterval
    }

    private var cachedPeople: [DetectedPerson] = []
    private var lastPersonScanTime: TimeInterval = 0
    private var lastHardnessScanTime: TimeInterval = 0
    private var hardnessCache: [VoxelKey: CachedHardness] = [:]

    private let personScanInterval: TimeInterval = 0.18 // ~5.5 Hz
    private let personTTL: TimeInterval = 0.55
    private let hardnessScanInterval: TimeInterval = 0.30 // ~3.3 Hz
    private let hardnessTTL: TimeInterval = 4.5

    // Curated Apple Vision taxonomy keywords for indoor/outdoor softness vs. hardness.
    private static let softKeywords: [String] = [
        "couch", "sofa", "bed", "pillow", "cushion", "blanket", "bedding", "mattress",
        "curtain", "drape", "cloth", "clothing", "garment", "fabric", "textile", "linen",
        "towel", "carpet", "rug", "plush", "stuffed", "teddy", "armchair", "beanbag",
        "upholster", "fur", "wool", "sweater", "jacket", "coat", "shirt", "laundry",
        "pet", "dog", "cat", "plant", "houseplant", "foliage", "bush", "shrub", "flower",
        "tree", "grass", "leaf", "leaves", "moss", "sponge", "foam"
    ]

    private static let hardKeywords: [String] = [
        "wall", "door", "table", "desk", "cabinet", "counter", "countertop", "wood",
        "metal", "glass", "mirror", "window", "stone", "brick", "concrete", "tile",
        "ceramic", "porcelain", "appliance", "refrigerator", "fridge", "oven", "stove",
        "microwave", "dishwasher", "television", "tv", "monitor", "screen", "computer",
        "shelf", "bookcase", "bookshelf", "drawer", "stairs", "staircase", "railing",
        "pole", "pillar", "column", "sink", "bathtub", "toilet", "floor", "hardwood",
        "marble", "granite", "steel", "iron", "plastic", "radiator", "fireplace",
        "car", "vehicle", "bicycle", "scooter", "bench", "fence", "gate", "sign"
    ]

    private static let personKeywords: [String] = [
        "person", "people", "human", "man", "woman", "child", "boy", "girl", "face", "portrait"
    ]

    func reset() {
        cachedPeople.removeAll()
        hardnessCache.removeAll()
        lastPersonScanTime = 0
        lastHardnessScanTime = 0
    }

    /// Returns currently tracked people, running Vision person detection at ~5.5 Hz on the upright portrait image.
    func detectPeopleIfNeeded(
        capturedImage: CVPixelBuffer,
        depthData: ARDepthData,
        intrinsics: simd_float3x3,
        cameraTransform: simd_float4x4,
        basis: CameraHeadingBasis,
        timestamp: TimeInterval
    ) -> [DetectedPerson] {
        guard timestamp - lastPersonScanTime >= personScanInterval else {
            if timestamp - lastPersonScanTime > personTTL {
                cachedPeople.removeAll()
            }
            return cachedPeople
        }
        lastPersonScanTime = timestamp

        let request = VNDetectHumanRectanglesRequest()
        request.upperBodyOnly = false

        // Portrait handheld iPhone camera buffer is landscape-right; `.right` orients it upright for Vision.
        let handler = VNImageRequestHandler(cvPixelBuffer: capturedImage, orientation: .right, options: [:])
        do {
            try handler.perform([request])
        } catch {
            return cachedPeople
        }

        guard let observations = request.results, !observations.isEmpty else {
            cachedPeople.removeAll()
            return []
        }

        let depthMap = depthData.depthMap
        let confidenceMap = depthData.confidenceMap
        let depthWidth = CVPixelBufferGetWidth(depthMap)
        let depthHeight = CVPixelBufferGetHeight(depthMap)
        let imageWidth = CVPixelBufferGetWidth(capturedImage)
        let imageHeight = CVPixelBufferGetHeight(capturedImage)

        CVPixelBufferLockBaseAddress(depthMap, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(depthMap, .readOnly) }

        if let conf = confidenceMap {
            CVPixelBufferLockBaseAddress(conf, .readOnly)
        }
        defer {
            if let conf = confidenceMap {
                CVPixelBufferUnlockBaseAddress(conf, .readOnly)
            }
        }

        guard let depthBase = CVPixelBufferGetBaseAddress(depthMap) else { return [] }
        let depthBytesPerRow = CVPixelBufferGetBytesPerRow(depthMap)
        let confBase = confidenceMap.flatMap { CVPixelBufferGetBaseAddress($0) }
        let confBytesPerRow = confidenceMap.map { CVPixelBufferGetBytesPerRow($0) } ?? 0

        var detected: [DetectedPerson] = []
        detected.reserveCapacity(observations.count)

        for obs in observations {
            guard obs.confidence >= 0.42 else { continue }
            let box = obs.boundingBox
            guard box.width >= 0.04, box.height >= 0.08 else { continue }

            // Sample a 3x3 grid across the torso region to resist background depth bleed.
            let centerX = Float(box.midX)
            let centerY = Float(box.minY + box.height * 0.56)
            let spanX = Float(box.width) * 0.20
            let spanY = Float(box.height) * 0.16

            var samples: [Float] = []
            samples.reserveCapacity(9)

            for oy in [-spanY, 0, spanY] {
                for ox in [-spanX, 0, spanX] {
                    let (du, dv) = CorridorAnalyzer.portraitNormalizedToDepthPixel(
                        vx: centerX + ox,
                        vy: centerY + oy,
                        depthWidth: depthWidth,
                        depthHeight: depthHeight
                    )
                    if let cBase = confBase {
                        let cRow = cBase.advanced(by: dv * confBytesPerRow).assumingMemoryBound(to: UInt8.self)
                        if Int(cRow[du]) == ARConfidenceLevel.low.rawValue { continue }
                    }
                    let dRow = depthBase.advanced(by: dv * depthBytesPerRow).assumingMemoryBound(to: Float32.self)
                    let d = dRow[du]
                    if d.isFinite && d >= 0.30 && d <= 4.5 {
                        samples.append(d)
                    }
                }
            }

            guard !samples.isEmpty else { continue }
            samples.sort()
            let medianDepth = samples[samples.count / 2]

            let (centerDu, centerDv) = CorridorAnalyzer.portraitNormalizedToDepthPixel(
                vx: centerX,
                vy: centerY,
                depthWidth: depthWidth,
                depthHeight: depthHeight
            )
            let worldPos = CorridorAnalyzer.unprojectDepthPixel(
                du: centerDu,
                dv: centerDv,
                depthWidth: depthWidth,
                depthHeight: depthHeight,
                imageWidth: imageWidth,
                imageHeight: imageHeight,
                depthMeters: medianDepth,
                intrinsics: intrinsics,
                cameraTransform: cameraTransform
            )

            let delta = worldPos - basis.position
            let forward = simd_dot(delta, basis.horizontalForward)
            guard forward > 0.25 else { continue }
            let right = simd_dot(delta, basis.horizontalRight)
            let dist = hypot(forward, right)
            let az = atan2(right, forward)
            guard abs(az) <= 48.0 * .pi / 180.0 else { continue }

            detected.append(
                DetectedPerson(
                    worldPosition: worldPos,
                    distanceMeters: dist,
                    azimuthRadians: az,
                    confidence: obs.confidence
                )
            )
        }

        cachedPeople = detected
        return detected
    }

    /// Resolves hardness for a world point by combining Vision's 3D voxel cache with ARKit mesh defaults.
    func lookupHardness(near worldPoint: SIMD3<Float>, meshKind: SurfaceKind, timestamp: TimeInterval) -> SurfaceHardness {
        if meshKind == .person {
            return .person
        }

        let key = VoxelKey(worldPoint)
        if let entry = hardnessCache[key], timestamp - entry.timestamp <= hardnessTTL {
            return entry.hardness
        }

        // Fall back to ARKit LiDAR mesh classification (e.g., wall/table/door = hard, seat = soft).
        return meshKind.defaultHardness
    }

    /// Runs `VNClassifyImageRequest` at ~3.3 Hz on the nearest active obstacle's projected screen region
    /// to distinguish soft items (couches, beds, pillows, curtains, plants, pets) from hard surfaces.
    func classifyNearestObstacleIfNeeded(
        snapshot: SpatialSnapshot,
        capturedImage: CVPixelBuffer,
        intrinsics: simd_float3x3,
        cameraTransform: simd_float4x4,
        timestamp: TimeInterval
    ) {
        guard timestamp - lastHardnessScanTime >= hardnessScanInterval else { return }

        // Prune expired voxel entries occasionally.
        if hardnessCache.count > 120 {
            hardnessCache = hardnessCache.filter { timestamp - $0.value.timestamp <= hardnessTTL }
        }

        // Pick the closest active non-person sector with a known 3D obstacle point.
        let candidates = snapshot.sectors
            .filter { $0.proximity != .clear && $0.surfaceKind != .person && $0.representativeWorldPoint != nil }
            .sorted { $0.distanceMeters < $1.distanceMeters }

        guard let target = candidates.first, let worldPoint = target.representativeWorldPoint else { return }

        let voxelKey = VoxelKey(worldPoint)
        if let existing = hardnessCache[voxelKey], timestamp - existing.timestamp < 1.5 {
            return
        }

        let imageWidth = CVPixelBufferGetWidth(capturedImage)
        let imageHeight = CVPixelBufferGetHeight(capturedImage)
        guard let norm = CorridorAnalyzer.worldPointToPortraitNormalized(
            worldPoint: worldPoint,
            imageWidth: imageWidth,
            imageHeight: imageHeight,
            intrinsics: intrinsics,
            cameraTransform: cameraTransform
        ) else {
            return
        }

        lastHardnessScanTime = timestamp

        // Build a 36% x 36% normalized region of interest centered on the obstacle in upright portrait space.
        let boxW: CGFloat = 0.36
        let boxH: CGFloat = 0.36
        let minX = max(0.0, min(1.0 - boxW, CGFloat(norm.vx) - boxW / 2.0))
        let minY = max(0.0, min(1.0 - boxH, CGFloat(norm.vy) - boxH / 2.0))
        let roi = CGRect(x: minX, y: minY, width: boxW, height: boxH)

        let request = VNClassifyImageRequest()
        request.regionOfInterest = roi

        let handler = VNImageRequestHandler(cvPixelBuffer: capturedImage, orientation: .right, options: [:])
        do {
            try handler.perform([request])
        } catch {
            return
        }

        guard let results = request.results, !results.isEmpty else { return }

        if let classified = Self.classifyHardness(from: results) {
            hardnessCache[voxelKey] = CachedHardness(hardness: classified, timestamp: timestamp)
        }
    }

    static func classifyHardness(from observations: [VNClassificationObservation]) -> SurfaceHardness? {
        var softScore: Float = 0
        var hardScore: Float = 0
        var personScore: Float = 0

        for obs in observations.prefix(10) {
            guard obs.confidence >= 0.16 else { continue }
            let id = obs.identifier.lowercased()

            if personKeywords.contains(where: { id.contains($0) }) {
                personScore += obs.confidence
            } else if softKeywords.contains(where: { id.contains($0) }) {
                softScore += obs.confidence
            } else if hardKeywords.contains(where: { id.contains($0) }) {
                hardScore += obs.confidence
            }
        }

        if personScore >= 0.50 && personScore >= max(softScore, hardScore) {
            return .person
        }
        if softScore >= 0.22 && softScore > hardScore * 1.05 {
            return .soft
        }
        if hardScore >= 0.22 && hardScore >= softScore {
            return .hard
        }
        return nil
    }
}
