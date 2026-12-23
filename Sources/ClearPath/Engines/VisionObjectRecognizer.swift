import ARKit
import ClearPathCore
import Foundation
import ImageIO
import simd
import Vision

/// On-device Apple Vision recognizer (zero external models) for:
/// 1. Real-time person detection (`VNDetectHumanRectanglesRequest`) fused with LiDAR torso depth.
/// 2. Curated household object naming + high-confidence material adjectives + Hard/Soft classification.
/// 3. Visual appearance memory (`VNGenerateImageFeaturePrintRequest`) for user-taught objects.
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
    private var lastHazardScanTime: TimeInterval = 0
    private var cachedHazards: VisualHazardHints = .none
    private var identityCache: [VoxelKey: CachedIdentity] = [:]
    private var learnedVisualObjects: [LearnedVisualObject] = []
    private var latestCenterFeaturePrint: VNFeaturePrintObservation?

    private let personScanInterval: TimeInterval = 0.18
    private let personTTL: TimeInterval = 0.55
    private let classifyScanInterval: TimeInterval = 0.30
    private let featurePrintInterval: TimeInterval = 0.80
    private let hazardScanInterval: TimeInterval = 0.36 // ~2.8 Hz on-device stairs/mirror/glass scan
    private let hazardTTL: TimeInterval = 1.15
    private let identityTTL: TimeInterval = 5.0

    private static let stairVisionKeywords: [String] = [
        "stair", "staircase", "stairway", "stairwell", "banister", "handrail", "escalator"
    ]

    private static let mirrorVisionKeywords: [String] = [
        "mirror", "looking_glass", "vanity", "reflection"
    ]

    private static let glassVisionKeywords: [String] = [
        "window", "windowpane", "glass_door", "sliding_door", "patio_door", "french_door",
        "shower_door", "windshield", "showcase", "display_case", "aquarium", "glass"
    ]

    // Curated mapping from Apple Vision identifiers -> clean human object noun + natural hardness.
    // Using a curated vocabulary eliminates nonsensical labels like "tile people", "narrow furry people", "apparel", etc.
    private static let curatedObjects: [(keyword: String, noun: String, hardness: SurfaceHardness)] = [
        // Soft furniture & textiles
        ("couch", "couch", .soft),
        ("sofa", "couch", .soft),
        ("loveseat", "couch", .soft),
        ("armchair", "armchair", .soft),
        ("recliner", "armchair", .soft),
        ("bed", "bed", .soft),
        ("mattress", "bed", .soft),
        ("pillow", "pillow", .soft),
        ("cushion", "cushion", .soft),
        ("blanket", "blanket", .soft),
        ("curtain", "curtain", .soft),
        ("drape", "curtain", .soft),
        ("towel", "towel", .soft),
        ("carpet", "rug", .soft),
        ("rug", "rug", .soft),
        ("beanbag", "beanbag", .soft),
        ("plush", "stuffed toy", .soft),
        ("teddy", "stuffed toy", .soft),
        ("backpack", "backpack", .soft),
        ("suitcase", "suitcase", .hard),
        ("luggage", "suitcase", .hard),

        // Pets & plants
        ("dog", "dog", .soft),
        ("puppy", "dog", .soft),
        ("cat", "cat", .soft),
        ("kitten", "cat", .soft),
        ("houseplant", "potted plant", .soft),
        ("potted_plant", "potted plant", .soft),
        ("plant", "plant", .soft),
        ("flower", "plant", .soft),
        ("shrub", "bush", .soft),
        ("bush", "bush", .soft),
        ("tree", "tree", .hard),

        // Hard furniture & architecture
        ("dining_table", "dining table", .hard),
        ("coffee_table", "coffee table", .hard),
        ("table", "table", .hard),
        ("desk", "desk", .hard),
        ("chair", "chair", .hard),
        ("stool", "stool", .hard),
        ("bench", "bench", .hard),
        ("bookcase", "bookshelf", .hard),
        ("bookshelf", "bookshelf", .hard),
        ("shelf", "shelf", .hard),
        ("cabinet", "cabinet", .hard),
        ("cupboard", "cabinet", .hard),
        ("dresser", "dresser", .hard),
        ("drawer", "dresser", .hard),
        ("countertop", "counter", .hard),
        ("counter", "counter", .hard),
        ("doorway", "doorway", .hard),
        ("door", "door", .hard),
        ("window", "window", .hard),
        ("mirror", "mirror", .hard),
        ("staircase", "stairs", .hard),
        ("stairs", "stairs", .hard),
        ("railing", "railing", .hard),
        ("banister", "railing", .hard),
        ("fireplace", "fireplace", .hard),
        ("radiator", "radiator", .hard),
        ("pillar", "pillar", .hard),
        ("column", "pillar", .hard),

        // Appliances & electronics
        ("refrigerator", "refrigerator", .hard),
        ("fridge", "refrigerator", .hard),
        ("oven", "oven", .hard),
        ("stove", "stove", .hard),
        ("microwave", "microwave", .hard),
        ("dishwasher", "dishwasher", .hard),
        ("washer", "washing machine", .hard),
        ("sink", "sink", .hard),
        ("bathtub", "bathtub", .hard),
        ("shower", "shower", .hard),
        ("toilet", "toilet", .hard),
        ("television", "television", .hard),
        ("monitor", "monitor", .hard),
        ("laptop", "laptop", .hard),
        ("computer", "computer", .hard),
        ("lamp", "lamp", .hard),
        ("piano", "piano", .hard),
        ("bicycle", "bicycle", .hard),
        ("bike", "bicycle", .hard),
        ("trash", "trash can", .hard),
        ("wastebasket", "trash can", .hard),
        ("box", "box", .hard),
        ("carton", "box", .hard)
    ]

    // Strict high-confidence material adjectives (no "fur" or "tile" leaks onto unrelated objects).
    private static let materialMap: [(keyword: String, adjective: String, hardness: SurfaceHardness)] = [
        ("wood", "wooden", .hard),
        ("hardwood", "wooden", .hard),
        ("metal", "metal", .hard),
        ("steel", "metal", .hard),
        ("glass", "glass", .hard),
        ("stone", "stone", .hard),
        ("marble", "stone", .hard),
        ("brick", "brick", .hard),
        ("concrete", "concrete", .hard),
        ("fabric", "fabric", .soft),
        ("upholster", "upholstered", .soft),
        ("leather", "leather", .soft)
    ]

    private static let personKeywords: [String] = [
        "person", "people", "human", "man", "woman", "child", "boy", "girl", "face", "portrait", "adult", "crowd"
    ]

    private static let softInferenceKeywords: [String] = [
        "couch", "sofa", "bed", "pillow", "cushion", "blanket", "curtain", "rug", "carpet",
        "towel", "fabric", "cloth", "plush", "stuffed", "beanbag", "dog", "cat", "pet",
        "plant", "bush", "soft", "armchair", "loveseat", "mattress", "backpack", "laundry"
    ]

    func reset() {
        lock.lock()
        cachedPeople.removeAll()
        identityCache.removeAll()
        latestCenterFeaturePrint = nil
        lastPersonScanTime = 0
        lastClassifyScanTime = 0
        lastFeaturePrintTime = 0
        lastHazardScanTime = 0
        cachedHazards = .none
        lock.unlock()
    }

    /// On-device Apple Vision scanner (~2.8 Hz, 0 Gemini API calls) specifically tuned for
    /// staircases, mirrors, and glass/windows that raw LiDAR alone can miss or misread.
    func detectVisualHazardsIfNeeded(capturedImage: CVPixelBuffer, timestamp: TimeInterval) -> VisualHazardHints {
        guard timestamp - lastHazardScanTime >= hazardScanInterval else {
            if timestamp - lastHazardScanTime > hazardTTL {
                cachedHazards = .none
            }
            return cachedHazards
        }
        lastHazardScanTime = timestamp

        let request = VNClassifyImageRequest()
        // Focus on forward center-lower 70% of portrait view (stairs at feet + mirrors/windows straight ahead).
        request.regionOfInterest = CGRect(x: 0.15, y: 0.08, width: 0.70, height: 0.74)

        let handler = VNImageRequestHandler(cvPixelBuffer: capturedImage, orientation: .right, options: [:])
        do {
            try handler.perform([request])
        } catch {
            return cachedHazards
        }

        guard let results = request.results, !results.isEmpty else {
            cachedHazards = .none
            return .none
        }

        var stairsConf: Float = 0
        var mirrorConf: Float = 0
        var glassConf: Float = 0

        for obs in results.prefix(15) {
            guard obs.confidence >= 0.18 else { continue }
            let id = obs.identifier.lowercased()

            if Self.stairVisionKeywords.contains(where: { id.contains($0) }) {
                stairsConf = max(stairsConf, obs.confidence)
            }
            if Self.mirrorVisionKeywords.contains(where: { id.contains($0) }) {
                mirrorConf = max(mirrorConf, obs.confidence)
            }
            if Self.glassVisionKeywords.contains(where: { id.contains($0) }) {
                glassConf = max(glassConf, obs.confidence)
            }
        }

        let hints = VisualHazardHints(
            seesStairs: stairsConf >= 0.23,
            stairsConfidence: stairsConf,
            seesMirror: mirrorConf >= 0.24,
            seesGlassOrWindow: glassConf >= 0.26
        )
        cachedHazards = hints
        return hints
    }

    func snapshotLatestCenterFeaturePrint() -> VNFeaturePrintObservation? {
        lock.lock()
        defer { lock.unlock() }
        return latestCenterFeaturePrint
    }

    func learnVisualObject(featurePrint: VNFeaturePrintObservation, identity: ObjectIdentity) {
        lock.lock()
        learnedVisualObjects.append(LearnedVisualObject(featurePrint: featurePrint, identity: identity))
        if learnedVisualObjects.count > 40 {
            learnedVisualObjects.removeFirst()
        }
        identityCache.removeAll()
        lock.unlock()
    }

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
            guard obs.confidence >= 0.45 else { continue }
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

    func classifyAndLearnIfNeeded(
        snapshot: SpatialSnapshot,
        capturedImage: CVPixelBuffer,
        intrinsics: simd_float3x3,
        cameraTransform: simd_float4x4,
        timestamp: TimeInterval,
        onNewIdentity: ((SIMD3<Float>, ObjectIdentity) -> Void)? = nil
    ) {
        // 1. Refresh center visual feature print (~1.2 Hz) on its own frame so frame time stays snappy.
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

        // 2. Classify the closest active non-person obstacle (~3.3 Hz).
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

    /// Parses concrete household object noun, high-confidence material adjective, and Hard/Soft/Person category.
    static func parseIdentity(from observations: [VNClassificationObservation]) -> ObjectIdentity? {
        var bestCurated: (noun: String, hardness: SurfaceHardness, conf: Float)?
        var bestMaterial: (adj: String, hardness: SurfaceHardness, conf: Float)?
        var personConf: Float = 0

        for obs in observations.prefix(12) {
            guard obs.confidence >= 0.20 else { continue }
            let raw = obs.identifier.lowercased()

            // Any confident person/people tag immediately overrides raw object guessing cleanly.
            if personKeywords.contains(where: { raw == $0 || raw.contains($0) }) {
                personConf = max(personConf, obs.confidence)
                continue
            }

            if bestCurated == nil, obs.confidence >= 0.26 {
                for entry in curatedObjects where raw == entry.keyword || raw.contains(entry.keyword) {
                    bestCurated = (entry.noun, entry.hardness, obs.confidence)
                    break
                }
            }

            // Only attach a material adjective when Vision is genuinely confident (>= 0.36).
            if bestMaterial == nil, obs.confidence >= 0.36 {
                for m in materialMap where raw == m.keyword || raw.contains(m.keyword) {
                    bestMaterial = (m.adjective, m.hardness, obs.confidence)
                    break
                }
            }
        }

        if personConf >= 0.42 && personConf >= (bestCurated?.conf ?? 0) {
            return ObjectIdentity(name: "person", materialDescriptor: nil, hardness: .person)
        }

        if let curated = bestCurated {
            let matAdj: String?
            if let mat = bestMaterial, mat.hardness == curated.hardness {
                matAdj = mat.adj
            } else {
                matAdj = nil
            }
            return ObjectIdentity(
                name: curated.noun,
                materialDescriptor: matAdj,
                hardness: curated.hardness
            )
        }

        if let mat = bestMaterial {
            return ObjectIdentity(
                name: "object",
                materialDescriptor: mat.adj,
                hardness: mat.hardness
            )
        }

        return nil
    }

    static func inferHardness(fromUserText text: String) -> SurfaceHardness {
        let lower = text.lowercased()
        if personKeywords.contains(where: { lower.contains($0) }) {
            return .person
        }
        if softInferenceKeywords.contains(where: { lower.contains($0) }) {
            return .soft
        }
        return .hard
    }
}
