import Foundation
import simd

/// Gravity-aligned 3D corridor, drop-off, step-up, person, and open-path analyzer.
/// Pure Swift + simd so it runs both on-device with ARKit LiDAR frames and in native macOS unit tests.
public final class CorridorAnalyzer {
    public let config: CorridorConfig

    private var anchoredFloorY: Float?
    private var estimatedFloorY: Float?
    private var consecutiveDropOffFrames: Int = 0
    private var consecutiveStepUpFrames: Int = 0

    public static let polarBinCount = 19 // -45° .. +45° in 5° steps

    public init(config: CorridorConfig = CorridorConfig()) {
        self.config = config
    }

    public func resetFloorCalibration() {
        anchoredFloorY = nil
        estimatedFloorY = nil
        consecutiveDropOffFrames = 0
        consecutiveStepUpFrames = 0
    }

    /// Incorporates a detected horizontal floor plane from ARKit (`ARPlaneAnchor`).
    public func updateFloorPlaneY(_ planeY: Float) {
        if let existing = anchoredFloorY {
            anchoredFloorY = existing * 0.7 + planeY * 0.3
        } else {
            anchoredFloorY = planeY
        }
        estimatedFloorY = anchoredFloorY
    }

    /// Builds a gravity-aligned horizontal walking basis from an ARKit camera transform.
    /// In ARKit, world +Y points straight up (against gravity) and camera forward is -Z.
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
    /// Image `u` runs along camera +X, image `v` runs along camera -Y, and depth runs along camera -Z.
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

    /// Maps upright portrait Vision normalized coordinates `(vx, vy)` (origin bottom-left: vx left->right, vy bottom->top)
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
    /// Returns `nil` if the point is behind the camera or outside the frame.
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

    /// Analyzes gravity-aligned 3D points and optional Vision person/material hints into a SpatialSnapshot.
    public func analyze(
        worldPoints: [SIMD3<Float>],
        basis: CameraHeadingBasis,
        timestamp: TimeInterval,
        surfaceLookup: ((SIMD3<Float>) -> SurfaceKind)? = nil,
        hardnessLookup: ((SIMD3<Float>, SurfaceKind) -> SurfaceHardness)? = nil,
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
        let hasConfidentFloor = (anchoredFloorY != nil) || (estimatedFloorY != nil)

        var sectorDistances: [[(dist: Float, point: SIMD3<Float>, azimuth: Float)]] = Array(
            repeating: [],
            count: Sector.allCases.count
        )
        var polarBinDistances: [[Float]] = Array(repeating: [], count: Self.polarBinCount)

        var dropOffCount = 0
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

            // 1. Check drop-off / stairs going down directly in front of the user.
            if hasConfidentFloor,
               tiltStatus != .tooHigh,
               abs(right) <= config.dropOffCorridorHalfWidth,
               forward >= config.dropOffMinForward,
               forward <= config.dropOffMaxForward,
               heightAboveFloor < config.dropOffDepthBelowFloor {
                dropOffCount += 1
            }

            // 2. Check low step-up / bottom stair / curb directly ahead.
            if abs(right) <= config.dropOffCorridorHalfWidth,
               forward >= config.stepUpMinForward,
               forward <= config.stepUpMaxForward {
                if heightAboveFloor >= config.stepUpMinHeight && heightAboveFloor <= config.stepUpMaxHeight {
                    stepUpLowCount += 1
                } else if heightAboveFloor > 0.45 && heightAboveFloor < 1.65 {
                    centerMidWallCount += 1
                }
            }

            // 3. Body-corridor obstacle filtering (ignores floor and overhead ceiling).
            guard heightAboveFloor >= config.minObstacleHeightAboveFloor,
                  heightAboveFloor <= config.maxObstacleHeightAboveFloor else {
                continue
            }

            if let sector = Sector.from(azimuthRadians: azimuth) {
                sectorDistances[sector.rawValue].append((horizDist, point, azimuth))
            }

            let deg = azimuth * 180.0 / .pi // -45 ... +45
            let normalized = (deg + 45.0) / 90.0
            let binIdx = max(0, min(Self.polarBinCount - 1, Int(normalized * Float(Self.polarBinCount))))
            polarBinDistances[binIdx].append(horizDist)
        }

        // Index detected people by their closest sector so people are accurately labeled and heard.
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

        // Compute noise-resistant sector readings (8th percentile near-minimum) + person/material fusion.
        var sectorReadings: [SectorReading] = []
        sectorReadings.reserveCapacity(Sector.allCases.count)

        for sector in Sector.allCases {
            var entries = sectorDistances[sector.rawValue]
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
                            proximity: .clear,
                            sampleCount: entries.count,
                            representativeWorldPoint: nil
                        )
                    )
                }
            } else {
                entries.sort { $0.dist < $1.dist }
                let idx = min(entries.count - 1, max(0, Int(Float(entries.count) * 0.08)))
                let representative = entries[idx]

                // If Vision detected a person in this sector at roughly the same (or closer) distance, prefer Person!
                if let person = personInSector, person.distanceMeters <= representative.dist + 0.45 {
                    let fusedDist = min(person.distanceMeters, representative.dist)
                    sectorReadings.append(
                        SectorReading(
                            sector: sector,
                            distanceMeters: fusedDist,
                            azimuthRadians: person.azimuthRadians,
                            surfaceKind: .person,
                            hardness: .person,
                            proximity: config.proximity(for: fusedDist),
                            sampleCount: entries.count,
                            representativeWorldPoint: person.worldPosition
                        )
                    )
                } else {
                    let surface = surfaceLookup?(representative.point) ?? .unknown
                    let hardness = hardnessLookup?(representative.point, surface) ?? surface.defaultHardness
                    sectorReadings.append(
                        SectorReading(
                            sector: sector,
                            distanceMeters: representative.dist,
                            azimuthRadians: representative.azimuth,
                            surfaceKind: surface,
                            hardness: hardness,
                            proximity: config.proximity(for: representative.dist),
                            sampleCount: entries.count,
                            representativeWorldPoint: representative.point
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

        if dropOffCount >= config.dropOffMinSamples {
            consecutiveDropOffFrames = min(config.dropOffConfirmFrames + 2, consecutiveDropOffFrames + 1)
        } else {
            consecutiveDropOffFrames = max(0, consecutiveDropOffFrames - 1)
        }

        let dropOffAlert: DropOffAlert
        if consecutiveDropOffFrames >= config.dropOffConfirmFrames {
            dropOffAlert = .confirmed
        } else if consecutiveDropOffFrames >= 1 {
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

    private func resolveFloorY(worldPoints: [SIMD3<Float>], basis: CameraHeadingBasis) -> Float {
        if let anchored = anchoredFloorY {
            return anchored
        }

        let minPossibleFloor = basis.position.y - 1.75
        let maxPossibleFloor = basis.position.y - 0.55

        var candidates: [Float] = []
        candidates.reserveCapacity(128)

        for point in worldPoints {
            if point.y >= minPossibleFloor && point.y <= maxPossibleFloor {
                let delta = point - basis.position
                let forward = simd_dot(delta, basis.horizontalForward)
                if forward >= 0.6 && forward <= 2.6 {
                    candidates.append(point.y)
                }
            }
        }

        if candidates.count >= 20 {
            candidates.sort()
            let sampleY = candidates[Int(Float(candidates.count) * 0.10)]
            if let existing = estimatedFloorY {
                if abs(sampleY - existing) < 0.25 {
                    estimatedFloorY = existing * 0.85 + sampleY * 0.15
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
