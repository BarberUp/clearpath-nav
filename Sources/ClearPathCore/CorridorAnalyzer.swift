import Foundation
import simd

/// Gravity-aligned 3D corridor, staircase/altitude, drop-off, person, qualitative shape, and open-path analyzer.
public final class CorridorAnalyzer {
    public let config: CorridorConfig

    private var anchoredFloorY: Float?
    private var hasExplicitFloorAnchor: Bool = false
    private var estimatedFloorY: Float?
    private var startingCameraY: Float?
    private var currentCameraHeightOffset: Float = 1.18

    private var consecutiveDropOffFrames: Int = 0
    private var consecutiveStepUpFrames: Int = 0
    private var consecutiveStairsUpFrames: Int = 0
    private var consecutiveStairsDownFrames: Int = 0
    private var consecutiveStairsAheadFrames: Int = 0
    private var consecutiveMirrorFrames: Int = 0
    private var consecutiveGlassFrames: Int = 0

    public static let polarBinCount = 19

    public init(config: CorridorConfig = CorridorConfig()) {
        self.config = config
        self.currentCameraHeightOffset = config.defaultCameraHeightMeters
    }

    public func resetFloorCalibration() {
        anchoredFloorY = nil
        hasExplicitFloorAnchor = false
        estimatedFloorY = nil
        startingCameraY = nil
        currentCameraHeightOffset = config.defaultCameraHeightMeters
        consecutiveDropOffFrames = 0
        consecutiveStepUpFrames = 0
        consecutiveStairsUpFrames = 0
        consecutiveStairsDownFrames = 0
        consecutiveStairsAheadFrames = 0
        consecutiveMirrorFrames = 0
        consecutiveGlassFrames = 0
    }

    /// Incorporates a detected horizontal floor plane from ARKit (`ARPlaneAnchor`).
    /// Guards against tabletop/couch planes overriding the true floor, while allowing floor level changes on stairs.
    public func updateFloorPlaneY(_ planeY: Float, isExplicitFloor: Bool = true, cameraY: Float? = nil) {
        if let camY = cameraY {
            let dropFromCamera = camY - planeY
            guard dropFromCamera >= 0.85, dropFromCamera <= 2.15 else { return }
            if isExplicitFloor {
                currentCameraHeightOffset = currentCameraHeightOffset * 0.75 + dropFromCamera * 0.25
            }
        }

        if isExplicitFloor {
            if let existing = anchoredFloorY, hasExplicitFloorAnchor {
                if let camY = cameraY, abs((camY - currentCameraHeightOffset) - planeY) < abs((camY - currentCameraHeightOffset) - existing) {
                    // Closer to the user's current altitude (e.g. arrived on a new floor after stairs).
                    anchoredFloorY = planeY
                } else if planeY <= existing + 0.12 {
                    anchoredFloorY = min(existing, planeY) * 0.7 + planeY * 0.3
                }
            } else {
                anchoredFloorY = planeY
                hasExplicitFloorAnchor = true
            }
            estimatedFloorY = anchoredFloorY
        } else if !hasExplicitFloorAnchor {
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

        return (vx: 1.0 - nv, vy: 1.0 - nu)
    }

    public func analyze(
        worldPoints: [SIMD3<Float>],
        basis: CameraHeadingBasis,
        timestamp: TimeInterval,
        surfaceLookup: ((SIMD3<Float>) -> SurfaceKind)? = nil,
        identityLookup: ((SIMD3<Float>, SurfaceKind) -> ObjectIdentity)? = nil,
        detectedPeople: [DetectedPerson] = [],
        visualHazards: VisualHazardHints = .none,
        centerLowConfidenceRatio: Float = 0.0,
        trackingGood: Bool = true
    ) -> SpatialSnapshot {
        if startingCameraY == nil && trackingGood {
            startingCameraY = basis.position.y
        }
        let relativeAlt = (startingCameraY != nil) ? (basis.position.y - startingCameraY!) : 0.0
        let floorLevel = Int((relativeAlt / 2.4).rounded())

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

        // 8 tread-sized depth slices (0.28m each, matching ~11-inch US stair treads) spanning 0.45m -> 2.69m
        var stairSliceHeights: [[Float]] = Array(repeating: [], count: 8)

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

            // Collect lowest surface heights in the 8 tread-sized center depth bands for staircase slope detection.
            if abs(right) <= 0.44 && forward >= 0.45 && forward < 2.69 && heightAboveFloor >= -1.8 && heightAboveFloor <= 1.75 {
                let sliceIdx = min(7, max(0, Int((forward - 0.45) / 0.28)))
                stairSliceHeights[sliceIdx].append(heightAboveFloor)
            }

            // Strict drop-off vs. normal floor check directly in front of user.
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

            // Low step-up / bottom stair / curb check.
            if abs(right) <= config.dropOffCorridorHalfWidth,
               forward >= config.stepUpMinForward,
               forward <= config.stepUpMaxForward {
                if heightAboveFloor >= config.stepUpMinHeight && heightAboveFloor <= config.stepUpMaxHeight {
                    stepUpLowCount += 1
                } else if heightAboveFloor > 0.45 && heightAboveFloor < 1.65 {
                    centerMidWallCount += 1
                }
            }

            // Body-corridor obstacle filtering.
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

        // Evaluate 8-band staircase elevation profile fused with on-device Vision stair hints!
        let (geoStairsUp, geoStairsDown, slopeTrend) = detectStaircaseProfile(slices: stairSliceHeights)
        let fusedStairsUp = geoStairsUp || (visualHazards.seesStairs && slopeTrend > 0.14)
        let fusedStairsDown = geoStairsDown || (visualHazards.seesStairs && (slopeTrend < -0.14 || dropOffDeepCount >= 8))
        let fusedStairsAhead = visualHazards.seesStairs && visualHazards.stairsConfidence >= 0.36 && !fusedStairsUp && !fusedStairsDown

        if fusedStairsUp {
            consecutiveStairsUpFrames = min(config.stairsConfirmFrames + 2, consecutiveStairsUpFrames + 1)
        } else {
            consecutiveStairsUpFrames = max(0, consecutiveStairsUpFrames - 1)
        }
        if fusedStairsDown {
            consecutiveStairsDownFrames = min(config.stairsConfirmFrames + 2, consecutiveStairsDownFrames + 1)
        } else {
            consecutiveStairsDownFrames = max(0, consecutiveStairsDownFrames - 1)
        }
        if fusedStairsAhead {
            consecutiveStairsAheadFrames = min(config.stairsConfirmFrames + 2, consecutiveStairsAheadFrames + 1)
        } else {
            consecutiveStairsAheadFrames = max(0, consecutiveStairsAheadFrames - 1)
        }

        let stairsState: StairsState
        let confirmReq = visualHazards.seesStairs ? max(2, config.stairsConfirmFrames - 1) : config.stairsConfirmFrames
        if consecutiveStairsDownFrames >= confirmReq {
            stairsState = .stairsDownAhead
        } else if consecutiveStairsUpFrames >= confirmReq {
            stairsState = .stairsUpAhead
        } else if consecutiveStairsAheadFrames >= 3 {
            stairsState = .stairsAhead
        } else {
            stairsState = .none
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
                } else if sector == .center && stairsState == .stairsUpAhead {
                    sectorReadings.append(
                        SectorReading(
                            sector: sector,
                            distanceMeters: rep.dist,
                            azimuthRadians: rep.azimuth,
                            surfaceKind: .unknown,
                            hardness: .hard,
                            label: "stairs going up",
                            qualitativeDescription: "stairs going up",
                            isUserCorrected: false,
                            proximity: config.proximity(for: rep.dist),
                            sampleCount: entries.count,
                            representativeWorldPoint: rep.point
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

        // Fuse ARKit .window mesh, Vision mirror/glass detection, and LiDAR low-confidence dropout signature!
        let rawMirror = visualHazards.seesMirror
        let rawGlass = visualHazards.seesGlassOrWindow
            || (centerReading.surfaceKind == .window && centerReading.distanceMeters <= 2.6)
            || (centerLowConfidenceRatio >= 0.42 && centerReading.distanceMeters >= 1.6 && visualHazards.seesGlassOrWindow)

        if rawMirror {
            consecutiveMirrorFrames = min(6, consecutiveMirrorFrames + 1)
        } else {
            consecutiveMirrorFrames = max(0, consecutiveMirrorFrames - 1)
        }
        if rawGlass {
            consecutiveGlassFrames = min(6, consecutiveGlassFrames + 1)
        } else {
            consecutiveGlassFrames = max(0, consecutiveGlassFrames - 1)
        }

        let glassHazard: GlassHazard
        if consecutiveMirrorFrames >= 3 {
            glassHazard = .mirror
        } else if consecutiveGlassFrames >= 3 {
            glassHazard = .windowOrGlass
        } else {
            glassHazard = .none
        }

        let looksLikeRealDropOff = (dropOffDeepCount >= config.dropOffMinSamples)
            && (visibleNormalFloorCount <= config.dropOffMaxVisibleFloorSamples)
            && (dropOffDeepCount > visibleNormalFloorCount * 2)

        if looksLikeRealDropOff {
            consecutiveDropOffFrames = min(config.dropOffConfirmFrames + 2, consecutiveDropOffFrames + 1)
        } else {
            consecutiveDropOffFrames = max(0, consecutiveDropOffFrames - 2)
        }

        let dropOffAlert: DropOffAlert
        if consecutiveDropOffFrames >= config.dropOffConfirmFrames || stairsState == .stairsDownAhead {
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
            userForwardXZ: SIMD2<Float>(basis.horizontalForward.x, basis.horizontalForward.z),
            userRightXZ: SIMD2<Float>(basis.horizontalRight.x, basis.horizontalRight.z),
            userYawRadians: basis.yawRadians,
            relativeAltitudeMeters: relativeAlt,
            floorLevel: floorLevel,
            stairsState: stairsState,
            glassHazard: glassHazard,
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

    /// Detects a genuine staircase slope across 8 tread-sized forward depth bands (0.28m each, 0.45m -> 2.69m).
    /// Returns `(stairsUp, stairsDown, netElevationChange)` so Vision hints can also determine stair direction.
    private func detectStaircaseProfile(slices: [[Float]]) -> (stairsUp: Bool, stairsDown: Bool, netRise: Float) {
        var sliceMedians: [(index: Int, height: Float)] = []
        for i in 0 ..< slices.count {
            var vals = slices[i]
            guard vals.count >= 5 else { continue }
            vals.sort()
            // Use the lower-quartile surface height (30th percentile) so handrails or upper walls don't skew treads.
            let q30 = vals[Int(Float(vals.count) * 0.30)]
            sliceMedians.append((i, q30))
        }

        guard sliceMedians.count >= 2 else { return (false, false, 0) }
        let netRise = sliceMedians.last!.height - sliceMedians.first!.height

        guard sliceMedians.count >= 3 else { return (false, false, netRise) }

        var consecutiveUp = 0
        var maxConsecutiveUp = 0
        var consecutiveDown = 0
        var maxConsecutiveDown = 0

        for k in 0 ..< (sliceMedians.count - 1) {
            let a = sliceMedians[k]
            let b = sliceMedians[k + 1]
            let dBands = Float(b.index - a.index)
            let deltaH = b.height - a.height
            let risePerBand = deltaH / dBands // 1 band = 0.28m (~11" tread)

            // US stair tread slope: ~0.14–0.21m rise per 0.28m tread (accept 0.08..0.34m per band).
            if risePerBand >= 0.08 && risePerBand <= 0.34 {
                consecutiveUp += 1
                maxConsecutiveUp = max(maxConsecutiveUp, consecutiveUp)
                consecutiveDown = 0
            } else if risePerBand <= -0.08 && risePerBand >= -0.38 {
                consecutiveDown += 1
                maxConsecutiveDown = max(maxConsecutiveDown, consecutiveDown)
                consecutiveUp = 0
            } else {
                consecutiveUp = 0
                consecutiveDown = 0
            }
        }

        // Stairs Up: at least 2 consecutive rising treads, total rise >= 0.30m, starting near floor level.
        let isStairsUp = (maxConsecutiveUp >= 2)
            && (netRise >= 0.30)
            && (sliceMedians.first!.height >= -0.18 && sliceMedians.first!.height <= 0.50)

        // Stairs Down: at least 2 consecutive falling treads, total drop <= -0.28m, ending clearly below floor.
        let isStairsDown = (maxConsecutiveDown >= 2)
            && (netRise <= -0.28)
            && (sliceMedians.last!.height <= -0.24)

        return (isStairsUp, isStairsDown, netRise)
    }

    /// Combines size, material/hardness, and object name into clean, grounded qualitative speech.
    /// Strictly prevents attaching nonsensical size/material adjectives to people, walls, or pets.
    public static func composeQualitativeDescription(identity: ObjectIdentity, shape: ShapeDescriptor) -> String {
        let lowerName = identity.name.lowercased()

        // Never glue adjectives like "narrow" or "furry" onto people!
        if identity.hardness == .person || lowerName == "person" || lowerName == "people" {
            return "person"
        }

        if identity.isUserCorrected {
            if let mat = identity.materialDescriptor, !mat.isEmpty, !lowerName.contains(mat.lowercased()) {
                return "\(mat) \(identity.name)"
            }
            return identity.name
        }

        let skipSizeNouns: Set<String> = ["wall", "floor", "ceiling", "stairs", "stairs going up", "stairs going down", "dog", "cat", "pet"]
        var parts: [String] = []

        if let size = shape.sizeAdjective,
           !skipSizeNouns.contains(lowerName),
           !lowerName.contains(size) {
            parts.append(size)
        }

        if let mat = identity.materialDescriptor,
           !mat.isEmpty,
           !lowerName.contains(mat.lowercased()),
           Self.isCompatible(material: mat, noun: lowerName) {
            parts.append(mat)
        } else if lowerName == "object" || lowerName == "obstacle" {
            if identity.hardness == .soft {
                parts.append("soft")
            } else if identity.hardness == .hard {
                parts.append("hard")
            }
        }

        parts.append(identity.name)
        return parts.joined(separator: " ")
    }

    private static func isCompatible(material: String, noun: String) -> Bool {
        let m = material.lowercased()
        let n = noun.lowercased()
        // Prevent silly combinations like "tiled couch", "wooden dog", or "fabric refrigerator".
        if n == "dog" || n == "cat" || n == "pet" || n == "plant" || n == "potted plant" {
            return false
        }
        if (m == "tiled" || m == "stone" || m == "brick" || m == "concrete") &&
            (n.contains("couch") || n.contains("sofa") || n.contains("bed") || n.contains("chair") || n.contains("pillow") || n.contains("curtain")) {
            return false
        }
        if (m == "fabric" || m == "plush" || m == "soft") &&
            (n.contains("refrigerator") || n.contains("oven") || n.contains("sink") || n.contains("mirror") || n.contains("television") || n.contains("window")) {
            return false
        }
        return true
    }

    private func resolveFloorY(worldPoints: [SIMD3<Float>], basis: CameraHeadingBasis) -> Float {
        // Track user's live vertical movement: if the user climbs/descends stairs, keep floorY synced to their feet!
        let expectedFloorFromCamera = basis.position.y - currentCameraHeightOffset

        if let anchored = anchoredFloorY {
            let deltaFromExpected = abs(anchored - expectedFloorFromCamera)
            if deltaFromExpected <= 0.45 {
                return anchored
            } else {
                // User climbed or descended stairs beyond 0.45m; smoothly follow camera altitude until a new floor plane locks in.
                anchoredFloorY = nil
                hasExplicitFloorAnchor = false
                estimatedFloorY = expectedFloorFromCamera
            }
        }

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
            let sampleY = candidates[Int(Float(candidates.count) * 0.05)]
            if let existing = estimatedFloorY {
                if abs(sampleY - existing) < 0.25 {
                    estimatedFloorY = existing * 0.75 + sampleY * 0.25
                } else if abs(sampleY - expectedFloorFromCamera) < abs(existing - expectedFloorFromCamera) {
                    // Rapidly adopt new floor altitude when finishing a staircase.
                    estimatedFloorY = existing * 0.5 + sampleY * 0.5
                }
            } else {
                estimatedFloorY = sampleY
            }
            let observedOffset = basis.position.y - (estimatedFloorY ?? sampleY)
            if observedOffset >= 0.85 && observedOffset <= 1.85 {
                currentCameraHeightOffset = currentCameraHeightOffset * 0.90 + observedOffset * 0.10
            }
        }

        return estimatedFloorY ?? expectedFloorFromCamera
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
