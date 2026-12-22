import ClearPathCore
import simd
import XCTest

final class CorridorAnalyzerTests: XCTestCase {
    private func makeLevelBasis(cameraY: Float = 1.2) -> CameraHeadingBasis {
        CameraHeadingBasis(
            position: SIMD3<Float>(0, cameraY, 0),
            horizontalForward: SIMD3<Float>(0, 0, -1),
            horizontalRight: SIMD3<Float>(1, 0, 0),
            pitchRadians: -15.0 * .pi / 180.0
        )
    }

    private func makePortraitCameraTransform(cameraY: Float = 1.2) -> simd_float4x4 {
        simd_float4x4(columns: (
            SIMD4<Float>(0, -1, 0, 0),     // cam +X -> world -Y
            SIMD4<Float>(1, 0, 0, 0),      // cam +Y -> world +X
            SIMD4<Float>(0, 0, 1, 0),      // cam +Z -> world +Z (so cam -Z -> world -Z)
            SIMD4<Float>(0, cameraY, 0, 1) // camera position
        ))
    }

    private func makeIntrinsics() -> simd_float3x3 {
        simd_float3x3(columns: (
            SIMD3<Float>(1000, 0, 0),
            SIMD3<Float>(0, 1000, 0),
            SIMD3<Float>(960, 720, 1)
        ))
    }

    func testFloorPointsAreRejectedAsObstacles() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0)
        let basis = makeLevelBasis(cameraY: 1.2)

        var points: [SIMD3<Float>] = []
        for z in stride(from: Float(-0.5), through: Float(-3.5), by: -0.1) {
            for x in stride(from: Float(-1.0), through: Float(1.0), by: 0.1) {
                points.append(SIMD3<Float>(x, 0.02, z))
            }
        }

        let snap = analyzer.analyze(worldPoints: points, basis: basis, timestamp: 1.0)
        XCTAssertEqual(snap.nearestProximity, .clear)
        XCTAssertEqual(snap.dropOff, .none)
        XCTAssertGreaterThan(snap.centerDistanceMeters, 4.0)
    }

    func testWallDirectlyAheadTriggersStopAndFindsOpenRightGap() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0)
        let basis = makeLevelBasis(cameraY: 1.2)

        var points: [SIMD3<Float>] = []
        for x in stride(from: Float(-0.8), through: Float(0.15), by: 0.08) {
            for y in stride(from: Float(0.3), through: Float(1.8), by: 0.15) {
                points.append(SIMD3<Float>(x, y, -0.60))
            }
        }

        let snap = analyzer.analyze(
            worldPoints: points,
            basis: basis,
            timestamp: 1.0,
            surfaceLookup: { _ in .wall }
        )

        XCTAssertEqual(snap.sectors[Sector.center.rawValue].proximity, .stop)
        XCTAssertEqual(snap.nearestSurface, .wall)
        XCTAssertEqual(snap.nearestHardness, .hard)
        XCTAssertLessThan(snap.centerDistanceMeters, 0.70)

        let openAz = try? XCTUnwrap(snap.clearestHeadingAzimuthRadians)
        XCTAssertNotNil(openAz)
        if let az = openAz {
            XCTAssertGreaterThan(az, 10.0 * .pi / 180.0)
        }

        let alert = CueFormatter.automaticAlert(snap)
        XCTAssertEqual(alert?.urgent, true)
        XCTAssertTrue(alert?.text.contains("Stop") ?? false)
    }

    func testDescendingStairsConfirmDropOffAfterThreeFrames() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0)
        let basis = makeLevelBasis(cameraY: 1.2)

        var dropPoints: [SIMD3<Float>] = []
        for x in stride(from: Float(-0.3), through: Float(0.3), by: 0.1) {
            for z in stride(from: Float(-1.0), through: Float(-1.6), by: -0.15) {
                dropPoints.append(SIMD3<Float>(x, -0.40, z))
            }
        }

        let s1 = analyzer.analyze(worldPoints: dropPoints, basis: basis, timestamp: 1.0)
        let s2 = analyzer.analyze(worldPoints: dropPoints, basis: basis, timestamp: 1.1)
        let s3 = analyzer.analyze(worldPoints: dropPoints, basis: basis, timestamp: 1.2)

        XCTAssertEqual(s1.dropOff, .possible)
        XCTAssertEqual(s2.dropOff, .possible)
        XCTAssertEqual(s3.dropOff, .confirmed)
    }

    func testPortraitCameraUnprojectionAndProjectionRoundTrip() {
        let camTransform = makePortraitCameraTransform(cameraY: 1.2)
        let intrinsics = makeIntrinsics()

        let centerPt = CorridorAnalyzer.unprojectDepthPixel(
            du: 128, dv: 96,
            depthWidth: 256, depthHeight: 192,
            imageWidth: 1920, imageHeight: 1440,
            depthMeters: 2.0,
            intrinsics: intrinsics,
            cameraTransform: camTransform
        )
        XCTAssertEqual(centerPt.z, -2.0, accuracy: 0.05)
        XCTAssertEqual(centerPt.x, 0.0, accuracy: 0.05)
        XCTAssertEqual(centerPt.y, 1.2, accuracy: 0.05)

        // Upper half of landscape buffer (dv = 20 < 96) is to the RIGHT in portrait (+X_world).
        let rightPt = CorridorAnalyzer.unprojectDepthPixel(
            du: 128, dv: 20,
            depthWidth: 256, depthHeight: 192,
            imageWidth: 1920, imageHeight: 1440,
            depthMeters: 2.0,
            intrinsics: intrinsics,
            cameraTransform: camTransform
        )
        XCTAssertGreaterThan(rightPt.x, 0.5)

        // Project rightPt back into upright portrait Vision normalized coords: vx should be > 0.7 (right side).
        let proj = CorridorAnalyzer.worldPointToPortraitNormalized(
            worldPoint: rightPt,
            imageWidth: 1920,
            imageHeight: 1440,
            intrinsics: intrinsics,
            cameraTransform: camTransform
        )
        XCTAssertNotNil(proj)
        if let norm = proj {
            XCTAssertGreaterThan(norm.vx, 0.75)
            XCTAssertEqual(norm.vy, 0.5, accuracy: 0.05)
        }
    }

    func testPortraitNormalizedToDepthPixelCorners() {
        // Portrait top-left (vx = 0, vy = 1) -> du = 0 (top), dv = 191 (left)
        let tl = CorridorAnalyzer.portraitNormalizedToDepthPixel(vx: 0, vy: 1, depthWidth: 256, depthHeight: 192)
        XCTAssertEqual(tl.du, 0)
        XCTAssertEqual(tl.dv, 191)

        // Portrait bottom-right (vx = 1, vy = 0) -> du = 255 (bottom), dv = 0 (right)
        let br = CorridorAnalyzer.portraitNormalizedToDepthPixel(vx: 1, vy: 0, depthWidth: 256, depthHeight: 192)
        XCTAssertEqual(br.du, 255)
        XCTAssertEqual(br.dv, 0)
    }

    func testPersonFusionAndSoftHardnessPropagation() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0)
        let basis = makeLevelBasis(cameraY: 1.2)

        // Soft couch on the right (~1.1m ahead, x = +0.4m)
        var points: [SIMD3<Float>] = []
        for x in stride(from: Float(0.32), through: Float(0.55), by: 0.05) {
            for y in stride(from: Float(0.4), through: Float(0.9), by: 0.1) {
                points.append(SIMD3<Float>(x, y, -1.05))
            }
        }

        // Person standing straight ahead at 1.4m
        let person = DetectedPerson(
            worldPosition: SIMD3<Float>(0.0, 1.1, -1.4),
            distanceMeters: 1.4,
            azimuthRadians: 0.0,
            confidence: 0.92
        )

        let snap = analyzer.analyze(
            worldPoints: points,
            basis: basis,
            timestamp: 1.0,
            surfaceLookup: { _ in .seat },
            hardnessLookup: { _, _ in .soft },
            detectedPeople: [person]
        )

        let center = snap.sectors[Sector.center.rawValue]
        XCTAssertEqual(center.surfaceKind, .person)
        XCTAssertEqual(center.hardness, .person)
        XCTAssertEqual(snap.nearestPerson?.distanceMeters, 1.4)

        let right = snap.sectors[Sector.right.rawValue]
        XCTAssertEqual(right.hardness, .soft)
        XCTAssertEqual(CueFormatter.describedObject(right), "soft chair")
    }

    func testSonarOnlyFeedbackModeDisablesVoiceAndHaptics() {
        XCTAssertTrue(FeedbackMode.sonarOnly.sonarEnabled)
        XCTAssertFalse(FeedbackMode.sonarOnly.hapticsEnabled)
        XCTAssertFalse(FeedbackMode.sonarOnly.voiceEnabled)
    }

    func testCameraBasisTiltDetection() {
        let analyzer = CorridorAnalyzer()
        let highBasis = CameraHeadingBasis(
            position: SIMD3<Float>(0, 1.2, 0),
            horizontalForward: SIMD3<Float>(0, 0, -1),
            horizontalRight: SIMD3<Float>(1, 0, 0),
            pitchRadians: 30.0 * .pi / 180.0
        )
        let snap = analyzer.analyze(worldPoints: [], basis: highBasis, timestamp: 1.0)
        XCTAssertEqual(snap.tiltStatus, .tooHigh)
    }
}
