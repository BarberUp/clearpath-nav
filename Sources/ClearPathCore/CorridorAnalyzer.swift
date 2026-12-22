import Foundation
import simd

/// Gravity-aligned 3D corridor, drop-off, step-up, person, qualitative shape, and open-path analyzer.
public final class CorridorAnalyzer {
    public let config: CorridorConfig

    private var anchoredFloorY: Float?
    private var hasExplicitFloorAnchor: Bool = false
    private var estimatedFloorY: Float?
    private var consecutiveDropOffFrames: Int = 0
    private var consecutiveStepUpFrames: Int = 0

    public static let polarBinCount = 19 // -45° .. +45° in 5° steps

    public init(config: CorridorConfig = CorridorConfig()) {
        self.config = config
    }

    public func resetFloorCalibration() {
        anchoredFloorY = nil
        hasExplicitFloorAnchor = false
        estimatedFloorY = nil
        consecutiveDropOffFrames = 0
        consecutiveStepUpFrames = 0
    }

    /// Incorporates a detected horizontal floor plane from ARKit (`ARPlaneAnchor`).
    /// Prefers explicit `.floor` planes and always guards against higher tabletop/seat planes overriding the floor.
    public func updateFloorPlaneY(_ planeY: Float, isExplicitFloor: Bool = true, cameraY: Float? = nil) {
        if let camY = cameraY {
            let dropFromCamera = camY - planeY
            // Ignore planes less than 0.85m below camera (almost always tabletops, counters, or couch seats)
            // and ignore absurdly deep planes (> 2.2m below handheld camera).
            guard dropFromCamera >= 0.85, dropFromCamera <= 2.20 else { return }
        }

        if isExplicitFloor {
            if let existing = anchoredFloorY, hasExplicitFloorAnchor {
                // Prefer the lower floor plane unless the user clearly walked upstairs (handled by cameraY check).
                if planeY <= existing + 0.12 {
                    anchoredFloorY = min(existing, planeY) * 0.7 + planeY * 0.3
                }
            } else {
                anchoredFloorY = planeY
                hasExplicitFloorAnchor = true
            }
            estimatedFloorY = anchoredFloorY
        } else if !hasExplicitFloorAnchor {
            // Unclassified horizontal plane: only adopt it if it is LOWER than our current estimate.
            if let existing = anchoredFloorY {
                if planeY < existing {
                    anchoredFloorY = planeY
                    estimatedFloorY = planeY
                }
            } else {
                anchoredFloorY = planeY
                estimatedFloorY = planeY
            }
        }
    }

    /// Builds a gravity-aligned horizontal walking basis from an ARKit camera transform.
    public static func cameraBasis(from cameraTransform: simd_float4x4) -> CameraHeadingBasis? {
        let pos = SIMD3<Float>(
            cameraTransform.columns.3.x,
            cameraTransform.columns.3.y,
            cameraTransform.columns.3.z
        )
        let rawForward = -SIMD3<Float>(
            cameraTransform.columns.2.x,
            cameraTransform.columns.2.y,
            cameraTransform.columns.2.z
        )
        let forwardLen = simd_length(rawForward)
        guard forwardLen > 1e-4 else { return nil }
        let camForward = rawForward / forwardLen

        let pitchRadians = asin(max(-1.0, min(1.0, camForward.y)))

        let flatForward = SIMD3<Float>(camForward.x, 0, camForward.z)
        let flatLen = simd_length(flatForward)
        guard flatLen > 0.05 else {
            return CameraHeadingBasis(
                position: pos,
                horizontalForward: SIMD3<Float>(0, 0, -1),
                horizontalRight: SIMD3<Float>(1, 0, 0),
                pitchRadians: pitchRadians
            )
        }

        let horizForward = flatForward / flatLen
        let up = SIMD3<Float>(0, 1, 0)
        let horizRight = simd_normalize(simd_cross(horizForward, up))

        return CameraHeadingBasis(
            position: pos,
            horizontalForward: horizForward,
            horizontalRight: horizRight,
            pitchRadians: pitchRadians
        )
    }

    /// Unprojects a depth pixel `(du, dv)` from ARKit's landscape-right depth buffer into world space.
    @inline(__always)
    public static func unprojectDepthPixel(
        du: Int,
        dv: Int,
        depthWidth: Int,
        depthHeight: Int,
        imageWidth: Int,
        imageHeight: Int,
        depthMeters: Float,
        intrinsics: simd_float3x3,
        cameraTransform: simd_float4x4
    ) -> SIMD3<Float> {
        let scaleX = Float(imageWidth) / Float(depthWidth)
        let scaleY = Float(imageHeight) / Float(depthHeight)
        let u = (Float(du) + 0.5) * scaleX
        let v = (Float(dv) + 0.5) * scaleY

        let fx = intrinsics.columns.0.x
        let fy = intrinsics.columns.1.y
        let cx = intrinsics.columns.2.x
        let cy = intrinsics.columns.2.y

        let xCam = (u - cx) * depthMeters / fx
        let yCam = -(v - cy) * depthMeters / fy
        let zCam = -depthMeters

        let world4 = cameraTransform * SIMD4<Float>(xCam, yCam, zCam, 1.0)
        return SIMD3<Float>(world4.x, world4.y, world4.z)
    }

    /// Maps upright portrait Vision normalized coordinates `(vx, vy)` (origin bottom-left)
    /// into raw landscape-right depth buffer pixel coordinates `(du, dv)`.
    @inline(__always)
    public static func portraitNormalizedToDepthPixel(
        vx: Float,
        vy: Float,
        depthWidth: Int,
        depthHeight: Int
    ) -> (du: Int, dv: Int) {
        let clampedX = max(0.0, min(1.0, vx))
        let clampedY = max(0.0, min(1.0, vy))
        let du = Int(((1.0 - clampedY) * Float(depthWidth - 1)).rounded())
        let dv = Int(((1.0 - clampedX) * Float(depthHeight - 1)).rounded())
        return (max(0, min(depthWidth - 1, du)), max(0, min(depthHeight - 1, dv)))
    }

    /// Projects a 3D world point onto upright portrait Vision normalized coordinates `(vx, vy)` (origin bottom-left).
    public static func worldPointToPortraitNormalized(
        worldPoint: SIMD3<Float>,
        imageWidth: Int,
        imageHeight: Int,
        intrinsics: simd_float3x3,
        cameraTransform: simd_float4x4
    ) -> (vx: Float, vy: Float)? {
        let invTransform = simd_inverse(cameraTransform)
        let cam4 = invTransform * SIMD4<Float>(worldPoint.x, worldPoint.y, worldPoint.z, 1.0)
        let depth = -cam4.z
        guard depth > 0.1 else { return nil }

        let fx = intrinsics.columns.0.x
        let fy = intrinsics.columns.1.y
        let cx = intrinsics.columns.2.x
        let cy = intrinsics.columns.2.y

        let u = fx * (cam4.x / depth) + cx
        let v = cy - fy * (cam4.y / depth)

        let nu = u / Float(imageWidth)
        let nv = v / Float(imageHeight)
        guard nu >= 0.0, nu <= 1.0, nv >= 0.0, nv <= 1.0 else { return nil }

        let vx = 1.0 - nv
        let vy = 1.0 - nu
        return (vx: vx, vy: vy)
    }

    /// Analyzes gravity-aligned 3D points, Vision/user-corrected identities, and detected people.
    public func analyze(
        worldPoints: [SIMD3<Float>],
        basis: CameraHeadingBasis,
        timestamp: TimeInterval,
        surfaceLookup: ((SIMD3<Float>) -> SurfaceKind)? = nil,
        identityLookup: ((SIMD3<Float>, SurfaceKind) -> ObjectIdentity)? = nil,
        detectedPeople: [DetectedPerson] = [],
        trackingGood: Bool = true
    ) -> SpatialSnapshot {
        let pitchDeg = basis.pitchDegrees
        let tiltStatus: TiltStatus
        if pitchDeg < config.minPitchDegrees {
            tiltStatus = .tooLow
        } else if pitchDeg > config.maxPitchDegrees {
            tiltStatus = .tooHigh
        } else {
            tiltStatus = .good
        }

        let floorY = resolveFloorY(worldPoints: worldPoints, basis: basis)
        // Only trust drop-off detection once we have a genuine calibrated floor height.
        let hasConfidentFloor = (anchoredFloorY != nil) || (estimatedFloorY != nil)

        struct SectorSample {
            let dist: Float
            let point: SIMD3<Float>
            let azimuth: Float
            let right: Float
            let heightAboveFloor: Float
        }

        var sectorSamples: [[SectorSample]] = Array(repeating: [], count: Sector.allCases.count)
        var polarBinDistances: [[Float]] = Array(repeating: [], count: Self.polarBinCount)

        var dropOffDeepCount = 0
        var visibleNormalFloorCount = 0
        var stepUpLowCount = 0
        var centerMidWallCount = 0

        let maxAzimuthRad: Float = 45.0 * .pi / 180.0

        for point in worldPoints {
            let delta = point - basis.position
            let forward = simd_dot(delta, basis.horizontalForward)
            if forward < config.minScanRangeMeters || forward > config.maxScanRangeMeters {
                continue
            }

            let right = simd_dot(delta, basis.horizontalRight)
            let horizDist = hypot(forward, right)
            if horizDist < config.minScanRangeMeters || horizDist > config.maxScanRangeMeters {
                continue
            }

            let azimuth = atan2(right, forward)
            if abs(azimuth) > maxAzimuthRad {
                continue
            }

            let heightAboveFloor = point.y - floorY

            // 1. Strict drop-off vs. normal floor check directly in front of the user.
            if hasConfidentFloor,
               tiltStatus != .tooHigh,
               abs(right) <= config.dropOffCorridorHalfWidth,
               forward >= config.dropOffMinForward,
               forward <= config.dropOffMaxForward {
                if heightAboveFloor < config.dropOffDepthBelowFloor {
                    dropOffDeepCount += 1
                } else if abs(heightAboveFloor) <= 0.14 {
                    visibleNormalFloorCount += 1
                }
            }

            // 2. Low step-up / bottom stair / curb check.
            if abs(right) <= config.dropOffCorridorHalfWidth,
               forward >= config.stepUpMinForward,
               forward <= config.stepUpMaxForward {
                if heightAboveFloor >= config.stepUpMinHeight && heightAboveFloor <= config.stepUpMaxHeight {
                    stepUpLowCount += 1
                } else if heightAboveFloor > 0.45 && heightAboveFloor < 1.65 {
                    centerMidWallCount += 1
                }
            }

            // 3. Body-corridor obstacle filtering.
            guard heightAboveFloor >= config.minObstacleHeightAboveFloor,
                  heightAboveFloor <= config.maxObstacleHeightAboveFloor else {
                continue
            }

            if let sector = Sector.from(azimuthRadians: azimuth) {
                sectorSamples[sector.rawValue].append(
                    SectorSample(
                        dist: horizDist,
                        point: point,
                        azimuth: azimuth,
                        right: right,
                        heightAboveFloor: heightAboveFloor
                    )
                )
            }

            let deg = azimuth * 180.0 / .pi
            let normalized = (deg + 45.0) / 90.0
            let binIdx = max(0, min(Self.polarBinCount - 1, Int(normalized * Float(Self.polarBinCount))))
            polarBinDistances[binIdx].append(horizDist)
        }

        // Index detected people by their closest sector.
        var closestPersonBySector: [Sector: DetectedPerson] = [:]
        var overallNearestPerson: DetectedPerson?
        for person in detectedPeople {
            guard person.distanceMeters >= config.minScanRangeMeters,
                  person.distanceMeters <= config.maxScanRangeMeters else { continue }
            if overallNearestPerson == nil || person.distanceMeters < overallNearestPerson!.distanceMeters {
                overallNearestPerson = person
            }
            if let sec = Sector.from(azimuthRadians: person.azimuthRadians) {
                if let existing = closestPersonBySector[sec] {
                    if person.distanceMeters < existing.distanceMeters {
                        closestPersonBySector[sec] = person
                    }
                } else {
                    closestPersonBySector[sec] = person
                }
            }
        }

        // Compute noise-resistant sector readings + qualitative geometry + user/Vision identity fusion.
        var sectorReadings: [SectorReading] = []
        sectorReadings.reserveCapacity(Sector.allCases.count)

        for sector in Sector.allCases {
            var entries = sectorSamples[sector.rawValue]
            let personInSector = closestPersonBySector[sector]

            if entries.count < config.minSamplesPerSector {
                if let person = personInSector {
                    sectorReadings.append(
                        SectorReading(
                            sector: sector,
                            distanceMeters: person.distanceMeters,
                            azimuthRadians: person.azimuthRadians,
                            surfaceKind: .person,
                            hardness: .person,
                            label: "person",
                            qualitativeDescription: "person",
                            isUserCorrected: false,
                            proximity: config.proximity(for: person.distanceMeters),
                            sampleCount: 1,
                            representativeWorldPoint: person.worldPosition
                        )
                    )
                } else {
                    sectorReadings.append(
                        SectorReading(
                            sector: sector,
                            distanceMeters: config.maxScanRangeMeters,
                            azimuthRadians: sector.centerAzimuthRadians,
                            surfaceKind: .unknown,
                            hardness: .unknown,
                            label: "clear",
                            qualitativeDescription: "clear",
                            isUserCorrected: false,
                            proximity: .clear,
                            sampleCount: entries.count,
                            representativeWorldPoint: nil
                        )
                    )
                }
            } else {
                entries.sort { $0.dist < $1.dist }
                let idx = min(entries.count - 1, max(0, Int(Float(entries.count) * 0.08)))
                let rep = entries[idx]

                // Compute qualitative height & width of the front-most object cluster (within +0.35m of rep.dist).
                var maxH: Float = 0
                var minRight: Float = rep.right
                var maxRight: Float = rep.right
                for s in entries where s.dist <= rep.dist + 0.35 {
                    if s.heightAboveFloor > maxH { maxH = s.heightAboveFloor }
                    if s.right < minRight { minRight = s.right }
                    if s.right > maxRight { maxRight = s.right }
                }
                let shape = ShapeDescriptor(heightMeters: maxH, widthMeters: maxRight - minRight)

                if let person = personInSector, person.distanceMeters <= rep.dist + 0.45 {
                    let fusedDist = min(person.distanceMeters, rep.dist)
                    sectorReadings.append(
                        SectorReading(
                            sector: sector,
                            distanceMeters: fusedDist,
                            azimuthRadians: person.azimuthRadians,
                            surfaceKind: .person,
                            hardness: .person,
                            label: "person",
                            qualitativeDescription: "person",
                            isUserCorrected: false,
                            proximity: config.proximity(for: fusedDist),
                            sampleCount: entries.count,
                            representativeWorldPoint: person.worldPosition
                        )
                    )
                } else {
                    let meshKind = surfaceLookup?(rep.point) ?? .unknown
                    let identity = identityLookup?(rep.point, meshKind)
                        ?? ObjectIdentity(name: meshKind.spokenNoun, materialDescriptor: nil, hardness: meshKind.defaultHardness)

                    let qualitative = Self.composeQualitativeDescription(identity: identity, shape: shape)

                    sectorReadings.append(
                        SectorReading(
                            sector: sector,
                            distanceMeters: rep.dist,
                            azimuthRadians: rep.azimuth,
                            surfaceKind: identity.hardness == .person ? .person : meshKind,
                            hardness: identity.hardness,
                            label: identity.name,
                            qualitativeDescription: qualitative,
                            isUserCorrected: identity.isUserCorrected,
                            proximity: config.proximity(for: rep.dist),
                            sampleCount: entries.count,
                            representativeWorldPoint: rep.point
                        )
                    )
                }
            }
        }

        // Compute 19 polar bins for radar rendering & gap finding.
        var polarBins = Array(repeating: config.maxScanRangeMeters, count: Self.polarBinCount)
        for i in 0 ..< Self.polarBinCount {
            var values = polarBinDistances[i]
            guard values.count >= config.minSamplesPerPolarBin else { continue }
            values.sort()
            let idx = min(values.count - 1, max(0, Int(Float(values.count) * 0.10)))
            polarBins[i] = values[idx]
        }

        let nearestReading = sectorReadings.min { lhs, rhs in
            let lhsWeight: Float = (lhs.sector == .center) ? 0.90 : ((lhs.sector == .left || lhs.sector == .right) ? 1.0 : 1.15)
            let rhsWeight: Float = (rhs.sector == .center) ? 0.90 : ((rhs.sector == .left || rhs.sector == .right) ? 1.0 : 1.15)
            return lhs.distanceMeters * lhsWeight < rhs.distanceMeters * rhsWeight
        } ?? sectorReadings[Sector.center.rawValue]

        let centerReading = sectorReadings[Sector.center.rawValue]
        let (bestAzimuth, bestDist) = findClearestHeading(polarBins: polarBins)

        // Require substantial deep points AND absence of continuous normal floor ahead!
        let looksLikeRealDropOff = (dropOffDeepCount >= config.dropOffMinSamples)
            && (visibleNormalFloorCount <= config.dropOffMaxVisibleFloorSamples)
            && (dropOffDeepCount > visibleNormalFloorCount * 2)

        if looksLikeRealDropOff {
            consecutiveDropOffFrames = min(config.dropOffConfirmFrames + 2, consecutiveDropOffFrames + 1)
        } else {
            consecutiveDropOffFrames = max(0, consecutiveDropOffFrames - 2)
        }

        let dropOffAlert: DropOffAlert
        if consecutiveDropOffFrames >= config.dropOffConfirmFrames {
            dropOffAlert = .confirmed
        } else if consecutiveDropOffFrames >= 2 {
            dropOffAlert = .possible
        } else {
            dropOffAlert = .none
        }

        let rawStepUp = (stepUpLowCount >= config.stepUpMinSamples) && (centerMidWallCount < stepUpLowCount)
        if rawStepUp {
            consecutiveStepUpFrames = min(config.stepUpConfirmFrames + 2, consecutiveStepUpFrames + 1)
        } else {
            consecutiveStepUpFrames = max(0, consecutiveStepUpFrames - 1)
        }
        let stepUpDetected = consecutiveStepUpFrames >= config.stepUpConfirmFrames

        return SpatialSnapshot(
            timestamp: timestamp,
            userPositionXZ: SIMD2<Float>(basis.position.x, basis.position.z),
            userYawRadians: basis.yawRadians,
            sectors: sectorReadings,
            centerDistanceMeters: centerReading.distanceMeters,
            nearestDistanceMeters: nearestReading.distanceMeters,
            nearestAzimuthRadians: nearestReading.azimuthRadians,
            nearestSector: nearestReading.sector,
            nearestSurface: nearestReading.surfaceKind,
            nearestHardness: nearestReading.hardness,
            nearestProximity: nearestReading.proximity,
            nearestPerson: overallNearestPerson,
            clearestHeadingAzimuthRadians: bestAzimuth,
            clearestHeadingDistanceMeters: bestDist,
            dropOff: dropOffAlert,
            stepUpDetected: stepUpDetected,
            tiltStatus: tiltStatus,
            pitchDegrees: pitchDeg,
            estimatedFloorY: hasConfidentFloor ? floorY : nil,
            polarBinsMeters: polarBins,
            trackingGood: trackingGood
        )
    }

    /// Combines size, material/hardness, and object name into a natural qualitative phrase
    /// (e.g., `"low soft fabric couch"`, `"tall wooden bookshelf"`, `"narrow hard door"`).
    public static func composeQualitativeDescription(identity: ObjectIdentity, shape: ShapeDescriptor) -> String {
        if identity.hardness == .person {
            return "person"
        }

        let lowerName = identity.name.lowercased()
        var parts: [String] = []

        if let size = shape.sizeAdjective, !lowerName.contains(size) && lowerName != "wall" {
            parts.append(size)
        }

        if let mat = identity.materialDescriptor, !mat.isEmpty, !lowerName.contains(mat.lowercased()) {
            parts.append(mat)
        } else if !identity.isUserCorrected {
            switch identity.hardness {
            case .soft where !lowerName.contains("soft"):
                parts.append("soft")
            case .hard where lowerName == "object" || lowerName == "obstacle":
                parts.append("hard")
            default:
                break
            }
        }

        parts.append(identity.name)
        return parts.joined(separator: " ")
    }

    private func resolveFloorY(worldPoints: [SIMD3<Float>], basis: CameraHeadingBasis) -> Float {
        // If user climbed stairs so camera is now far above the anchored floor, allow recalibration upward.
        if let anchored = anchoredFloorY {
            let heightAboveAnchored = basis.position.y - anchored
            if heightAboveAnchored >= 0.75 && heightAboveAnchored <= 2.10 {
                return anchored
            } else {
                // User changed floor level (e.g. walked up/down stairs); re-estimate from scratch.
                anchoredFloorY = nil
                hasExplicitFloorAnchor = false
            }
        }

        // Only consider points plausibly at floor level (0.85m to 1.85m below handheld camera).
        let minPossibleFloor = basis.position.y - 1.85
        let maxPossibleFloor = basis.position.y - 0.85

        var candidates: [Float] = []
        candidates.reserveCapacity(128)

        for point in worldPoints {
            if point.y >= minPossibleFloor && point.y <= maxPossibleFloor {
                let delta = point - basis.position
                let forward = simd_dot(delta, basis.horizontalForward)
                if forward >= 0.65 && forward <= 2.8 {
                    candidates.append(point.y)
                }
            }
        }

        if candidates.count >= 24 {
            candidates.sort()
            // Take the 5th percentile lowest point so low furniture doesn't pull the floor upward.
            let sampleY = candidates[Int(Float(candidates.count) * 0.05)]
            if let existing = estimatedFloorY {
                if sampleY < existing {
                    // Quickly adjust downward if we see a lower real floor.
                    estimatedFloorY = existing * 0.6 + sampleY * 0.4
                } else if abs(sampleY - existing) < 0.15 {
                    estimatedFloorY = existing * 0.90 + sampleY * 0.10
                }
            } else {
                estimatedFloorY = sampleY
            }
        }

        return estimatedFloorY ?? (basis.position.y - config.defaultCameraHeightMeters)
    }

    private func findClearestHeading(polarBins: [Float]) -> (Float?, Float) {
        guard polarBins.count == Self.polarBinCount else { return (nil, 0) }

        var bestScore: Float = -1
        var bestClearance: Float = 0
        var bestBinIndex: Int = Self.polarBinCount / 2

        for i in 1 ..< (Self.polarBinCount - 1) {
            let clearance = min(polarBins[i - 1], min(polarBins[i], polarBins[i + 1]))
            let azimuthDeg = -45.0 + (Float(i) + 0.5) * (90.0 / Float(Self.polarBinCount))
            let azimuthRad = azimuthDeg * .pi / 180.0
            let forwardBias = 1.0 - 0.12 * abs(azimuthRad) / (.pi / 4.0)
            let score = clearance * forwardBias
            if score > bestScore {
                bestScore = score
                bestClearance = clearance
                bestBinIndex = i
            }
        }

        let bestDeg = -45.0 + (Float(bestBinIndex) + 0.5) * (90.0 / Float(Self.polarBinCount))
        return (bestDeg * .pi / 180.0, bestClearance)
    }
}
