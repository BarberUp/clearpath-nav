import ARKit
import ClearPathCore
import Foundation
import ImageIO
import simd
import Vision

/// On-device Apple Vision recognizer (zero external models) for:
/// 1. Real-time person detection (`VNDetectHumanRectanglesRequest`) fused with LiDAR torso depth.
/// 2. Rich object naming, material adjectives, and Hard/Soft classification (`VNClassifyImageRequest`).
/// 3. Visual appearance memory (`VNGenerateImageFeaturePrintRequest`) so user-corrected objects are
///    recognized again even if moved or seen in a new spot.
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

    private struct CachedIdentity {
        let identity: ObjectIdentity
        let timestamp: TimeInterval
    }

    struct LearnedVisualObject {
        let featurePrint: VNFeaturePrintObservation
        let identity: ObjectIdentity
    }

    private let lock = NSLock()
    private var cachedPeople: [DetectedPerson] = []
    private var lastPersonScanTime: TimeInterval = 0
    private var lastClassifyScanTime: TimeInterval = 0
    private var lastFeaturePrintTime: TimeInterval = 0
    private var identityCache: [VoxelKey: CachedIdentity] = [:]
    private var learnedVisualObjects: [LearnedVisualObject] = []
    private var latestCenterFeaturePrint: VNFeaturePrintObservation?

    private let personScanInterval: TimeInterval = 0.18 // ~5.5 Hz
    private let personTTL: TimeInterval = 0.55
    private let classifyScanInterval: TimeInterval = 0.28 // ~3.5 Hz
    private let featurePrintInterval: TimeInterval = 0.65 // ~1.5 Hz
    private let identityTTL: TimeInterval = 5.0

    // Generic scene/meta tags to skip when selecting a concrete object noun.
    private static let ignoredGenericLabels: Set<String> = [
        "indoor", "indoors", "room", "interior", "structure", "material", "furniture",
        "home", "house", "building", "architecture", "design", "decor", "surface",
        "pattern", "color", "light", "shadow", "dark", "bright", "empty", "space",
        "living_room", "bedroom", "kitchen", "bathroom", "office", "hallway",
        "flooring", "ceiling", "wall", "background", "close_up", "closeup",
        "horizontal", "vertical", "rectangle", "square", "object", "thing", "still_life"
    ]

    private static let materialMap: [(keyword: String, adjective: String, hardness: SurfaceHardness)] = [
        ("wood", "wooden", .hard),
        ("timber", "wooden", .hard),
        ("lumber", "wooden", .hard),
        ("metal", "metal", .hard),
        ("steel", "metal", .hard),
        ("iron", "metal", .hard),
        ("aluminum", "metal", .hard),
        ("glass", "glass", .hard),
        ("mirror", "glass", .hard),
        ("stone", "stone", .hard),
        ("marble", "stone", .hard),
        ("granite", "stone", .hard),
        ("brick", "brick", .hard),
        ("concrete", "concrete", .hard),
        ("ceramic", "ceramic", .hard),
        ("tile", "tiled", .hard),
        ("plastic", "plastic", .hard),
        ("fabric", "fabric", .soft),
        ("textile", "fabric", .soft),
        ("cloth", "fabric", .soft),
        ("linen", "fabric", .soft),
        ("cotton", "fabric", .soft),
        ("wool", "soft wool", .soft),
        ("plush", "plush", .soft),
        ("fur", "furry", .soft),
        ("velvet", "soft", .soft),
        ("upholster", "upholstered", .soft),
        ("leather", "leather", .soft)
    ]

    private static let softKeywords: [String] = [
        "couch", "sofa", "bed", "pillow", "cushion", "blanket", "bedding", "mattress",
        "curtain", "drape", "cloth", "clothing", "garment", "fabric", "textile", "linen",
        "towel", "carpet", "rug", "plush", "stuffed", "teddy", "armchair", "beanbag",
        "upholster", "fur", "wool", "sweater", "jacket", "coat", "shirt", "laundry",
        "pet", "dog", "cat", "plant", "houseplant", "foliage", "bush", "shrub", "flower",
        "tree", "grass", "leaf", "leaves", "moss", "sponge", "foam", "backpack", "bag"
    ]

    private static let hardKeywords: [String] = [
        "wall", "door", "table", "desk", "cabinet", "counter", "countertop", "wood",
        "metal", "glass", "mirror", "window", "stone", "brick", "concrete", "tile",
        "ceramic", "porcelain", "appliance", "refrigerator", "fridge", "oven", "stove",
        "microwave", "dishwasher", "television", "tv", "monitor", "screen", "computer",
        "laptop", "shelf", "bookcase", "bookshelf", "drawer", "stairs", "staircase",
        "railing", "pole", "pillar", "column", "sink", "bathtub", "toilet", "floor",
        "hardwood", "marble", "granite", "steel", "iron", "plastic", "radiator",
        "fireplace", "car", "vehicle", "bicycle", "scooter", "bench", "fence", "gate",
        "lamp", "bottle", "cup", "mug", "box", "crate", "stool", "piano", "instrument"
    ]

    private static let personKeywords: [String] = [
        "person", "people", "human", "man", "woman", "child", "boy", "girl", "face", "portrait"
    ]

    func reset() {
        lock.lock()
        cachedPeople.removeAll()
        identityCache.removeAll()
        latestCenterFeaturePrint = nil
        lastPersonScanTime = 0
        lastClassifyScanTime = 0
        lastFeaturePrintTime = 0
        lock.unlock()
    }

    /// Captures the current pre-sheet center visual fingerprint so the app recognizes this object again visually.
    func snapshotLatestCenterFeaturePrint() -> VNFeaturePrintObservation? {
        lock.lock()
        defer { lock.unlock() }
        return latestCenterFeaturePrint
    }

    /// Teaches the visual appearance memory a user-corrected object label and hardness.
    func learnVisualObject(featurePrint: VNFeaturePrintObservation, identity: ObjectIdentity) {
        lock.lock()
        // Keep up to 40 learned visual templates (most recent kept).
        learnedVisualObjects.append(LearnedVisualObject(featurePrint: featurePrint, identity: identity))
        if learnedVisualObjects.count > 40 {
            learnedVisualObjects.removeFirst()
        }
        // Clear short-lived voxel guesses so the newly learned label takes effect immediately.
        identityCache.removeAll()
        lock.unlock()
    }

    /// Detects upright people in the camera frame (~5.5 Hz) and fuses with LiDAR torso depth.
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

    /// Resolves rich object identity near `worldPoint` from Vision voxel cache or ARKit mesh defaults.
    func lookupIdentity(near worldPoint: SIMD3<Float>, meshKind: SurfaceKind, timestamp: TimeInterval) -> ObjectIdentity {
        if meshKind == .person {
            return ObjectIdentity(name: "person", materialDescriptor: nil, hardness: .person)
        }

        let key = VoxelKey(worldPoint)
        lock.lock()
        let entry = identityCache[key]
        lock.unlock()

        if let entry, timestamp - entry.timestamp <= identityTTL {
            return entry.identity
        }

        return ObjectIdentity(
            name: meshKind.spokenNoun,
            materialDescriptor: nil,
            hardness: meshKind.defaultHardness
        )
    }

    /// Periodically refreshes the center visual fingerprint (~1.5 Hz) and classifies the nearest active obstacle (~3.5 Hz),
    /// matching against user-learned visual templates first before falling back to Apple Vision's 1,000-class taxonomy.
    func classifyAndLearnIfNeeded(
        snapshot: SpatialSnapshot,
        capturedImage: CVPixelBuffer,
        intrinsics: simd_float3x3,
        cameraTransform: simd_float4x4,
        timestamp: TimeInterval,
        onNewIdentity: ((SIMD3<Float>, ObjectIdentity) -> Void)? = nil
    ) {
        // 1. Refresh center visual feature print (~1.2 Hz) and return early so at most one heavy Vision request runs per frame.
        if timestamp - lastFeaturePrintTime >= featurePrintInterval {
            lastFeaturePrintTime = timestamp
            let fpRequest = VNGenerateImageFeaturePrintRequest()
            fpRequest.regionOfInterest = CGRect(x: 0.30, y: 0.30, width: 0.40, height: 0.40)
            let handler = VNImageRequestHandler(cvPixelBuffer: capturedImage, orientation: .right, options: [:])
            if (try? handler.perform([fpRequest])) != nil,
               let fp = fpRequest.results?.first as? VNFeaturePrintObservation {
                lock.lock()
                latestCenterFeaturePrint = fp
                lock.unlock()
            }
            return
        }

        // 2. Classify the closest active non-person obstacle (~3.5 Hz).
        guard timestamp - lastClassifyScanTime >= classifyScanInterval else { return }

        lock.lock()
        if identityCache.count > 140 {
            identityCache = identityCache.filter { timestamp - $0.value.timestamp <= identityTTL }
        }
        let learnedTemplates = learnedVisualObjects
        lock.unlock()

        let candidates = snapshot.sectors
            .filter { $0.proximity != .clear && $0.surfaceKind != .person && !$0.isUserCorrected && $0.representativeWorldPoint != nil }
            .sorted { $0.distanceMeters < $1.distanceMeters }

        guard let target = candidates.first, let worldPoint = target.representativeWorldPoint else { return }

        let voxelKey = VoxelKey(worldPoint)
        lock.lock()
        let recent = identityCache[voxelKey]
        lock.unlock()
        if let recent, timestamp - recent.timestamp < 1.4 {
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

        lastClassifyScanTime = timestamp

        let boxW: CGFloat = 0.38
        let boxH: CGFloat = 0.38
        let minX = max(0.0, min(1.0 - boxW, CGFloat(norm.vx) - boxW / 2.0))
        let minY = max(0.0, min(1.0 - boxH, CGFloat(norm.vy) - boxH / 2.0))
        let roi = CGRect(x: minX, y: minY, width: boxW, height: boxH)

        let handler = VNImageRequestHandler(cvPixelBuffer: capturedImage, orientation: .right, options: [:])

        // 2a. Check user-learned visual appearance templates first!
        if !learnedTemplates.isEmpty {
            let fpReq = VNGenerateImageFeaturePrintRequest()
            fpReq.regionOfInterest = roi
            if (try? handler.perform([fpReq])) != nil,
               let currentFP = fpReq.results?.first as? VNFeaturePrintObservation,
               let matchedIdentity = matchVisualTemplate(currentFP, against: learnedTemplates) {
                lock.lock()
                identityCache[voxelKey] = CachedIdentity(identity: matchedIdentity, timestamp: timestamp)
                lock.unlock()
                onNewIdentity?(worldPoint, matchedIdentity)
                return
            }
        }

        // 2b. Otherwise run Apple Vision's 1,000-class taxonomy to get concrete object noun + material + hardness.
        let classifyReq = VNClassifyImageRequest()
        classifyReq.regionOfInterest = roi
        do {
            try handler.perform([classifyReq])
        } catch {
            return
        }

        guard let results = classifyReq.results, !results.isEmpty else { return }

        if let parsed = Self.parseIdentity(from: results) {
            lock.lock()
            identityCache[voxelKey] = CachedIdentity(identity: parsed, timestamp: timestamp)
            lock.unlock()
            onNewIdentity?(worldPoint, parsed)
        }
    }

    private func matchVisualTemplate(
        _ current: VNFeaturePrintObservation,
        against templates: [LearnedVisualObject]
    ) -> ObjectIdentity? {
        // iOS 17+ Revision 2 uses L2-normalized vectors (max 2.0, same object ~< 0.56);
        // iOS 16 Revision 1 uses unnormalized vectors (same object ~< 11.0).
        let threshold: Float
        if #available(iOS 17.0, *) {
            threshold = 0.56
        } else {
            threshold = 11.0
        }

        var bestDist = threshold
        var bestIdentity: ObjectIdentity?

        for template in templates {
            var dist: Float = .greatestFiniteMagnitude
            do {
                try current.computeDistance(&dist, to: template.featurePrint)
                if dist < bestDist {
                    bestDist = dist
                    bestIdentity = template.identity
                }
            } catch {
                continue
            }
        }
        return bestIdentity
    }

    /// Parses concrete object noun, material adjective, and Hard/Soft/Person category from Vision observations.
    static func parseIdentity(from observations: [VNClassificationObservation]) -> ObjectIdentity? {
        var softScore: Float = 0
        var hardScore: Float = 0
        var personScore: Float = 0

        var bestNoun: String?
        var bestMaterial: String?
        var materialHardness: SurfaceHardness?

        for obs in observations.prefix(12) {
            guard obs.confidence >= 0.16 else { continue }
            let raw = obs.identifier.lowercased()

            if personKeywords.contains(where: { raw.contains($0) }) {
                personScore += obs.confidence
            } else if softKeywords.contains(where: { raw.contains($0) }) {
                softScore += obs.confidence
            } else if hardKeywords.contains(where: { raw.contains($0) }) {
                hardScore += obs.confidence
            }

            if bestMaterial == nil {
                for entry in materialMap where raw.contains(entry.keyword) {
                    bestMaterial = entry.adjective
                    materialHardness = entry.hardness
                    break
                }
            }

            if bestNoun == nil,
               obs.confidence >= 0.24,
               !ignoredGenericLabels.contains(raw),
               !materialMap.contains(where: { $0.keyword == raw }) {
                bestNoun = raw.replacingOccurrences(of: "_", with: " ")
            }
        }

        let hardness: SurfaceHardness
        if personScore >= 0.50 && personScore >= max(softScore, hardScore) {
            return ObjectIdentity(name: "person", materialDescriptor: nil, hardness: .person)
        } else if softScore >= 0.20 && softScore > hardScore * 1.05 {
            hardness = .soft
        } else if hardScore >= 0.20 && hardScore >= softScore {
            hardness = .hard
        } else if let mh = materialHardness {
            hardness = mh
        } else {
            hardness = .unknown
        }

        guard let noun = bestNoun else {
            if hardness == .unknown && bestMaterial == nil { return nil }
            return ObjectIdentity(name: "object", materialDescriptor: bestMaterial, hardness: hardness)
        }

        return ObjectIdentity(name: noun, materialDescriptor: bestMaterial, hardness: hardness)
    }

    /// Infers sensible default hardness when a user types an object name (e.g. "couch" -> soft, "door" -> hard).
    static func inferHardness(fromUserText text: String) -> SurfaceHardness {
        let lower = text.lowercased()
        if personKeywords.contains(where: { lower.contains($0) }) {
            return .person
        }
        if softKeywords.contains(where: { lower.contains($0) }) {
            return .soft
        }
        if hardKeywords.contains(where: { lower.contains($0) }) {
            return .hard
        }
        return .hard
    }
}
