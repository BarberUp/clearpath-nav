import ClearPathCore
import simd
import XCTest

final class CorridorAnalyzerTests: XCTestCase {
    private func makeLevelBasis(cameraY: Float = 1.25) -> CameraHeadingBasis {
        CameraHeadingBasis(
            position: SIMD3<Float>(0, cameraY, 0),
            horizontalForward: SIMD3<Float>(0, 0, -1),
            horizontalRight: SIMD3<Float>(1, 0, 0),
            pitchRadians: -15.0 * .pi / 180.0
        )
    }

    private func makePortraitCameraTransform(cameraY: Float = 1.2) -> simd_float4x4 {
        simd_float4x4(columns: (
            SIMD4<Float>(0, -1, 0, 0),
            SIMD4<Float>(1, 0, 0, 0),
            SIMD4<Float>(0, 0, 1, 0),
            SIMD4<Float>(0, cameraY, 0, 1)
        ))
    }

    private func makeIntrinsics() -> simd_float3x3 {
        simd_float3x3(columns: (
            SIMD3<Float>(1000, 0, 0),
            SIMD3<Float>(0, 1000, 0),
            SIMD3<Float>(960, 720, 1)
        ))
    }

    func testFloorPointsAreRejectedAsObstaclesAndTabletopDoesNotTriggerFalseDropOff() {
        let analyzer = CorridorAnalyzer()
        // True floor is at y = 0.0; camera is at y = 1.30.
        analyzer.updateFloorPlaneY(0.0, isExplicitFloor: true, cameraY: 1.30)
        // A tabletop plane at y = 0.65 (only 0.65m below camera) must NOT override the real floor!
        analyzer.updateFloorPlaneY(0.65, isExplicitFloor: false, cameraY: 1.30)

        let basis = makeLevelBasis(cameraY: 1.30)

        var floorPoints: [SIMD3<Float>] = []
        for z in stride(from: Float(-0.6), through: Float(-3.2), by: -0.1) {
            for x in stride(from: Float(-0.9), through: Float(0.9), by: 0.1) {
                floorPoints.append(SIMD3<Float>(x, 0.01, z))
            }
        }

        for i in 0 ..< 6 {
            let snap = analyzer.analyze(worldPoints: floorPoints, basis: basis, timestamp: Double(i) * 0.1)
            XCTAssertEqual(snap.nearestProximity, .clear)
            XCTAssertEqual(snap.dropOff, .none)
            XCTAssertGreaterThan(snap.centerDistanceMeters, 4.0)
        }
    }

    func testWallDirectlyAheadTriggersStopAndFindsOpenRightGap() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0, isExplicitFloor: true, cameraY: 1.25)
        let basis = makeLevelBasis(cameraY: 1.25)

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

    func testRealDescendingStairsConfirmDropOffAfterFiveFrames() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0, isExplicitFloor: true, cameraY: 1.25)
        let basis = makeLevelBasis(cameraY: 1.25)

        // Wide patch of 24+ deep points (-0.45m below floor) with no normal floor present.
        var dropPoints: [SIMD3<Float>] = []
        for x in stride(from: Float(-0.35), through: Float(0.35), by: 0.1) {
            for z in stride(from: Float(-0.9), through: Float(-1.7), by: -0.2) {
                dropPoints.append(SIMD3<Float>(x, -0.45, z))
            }
        }

        var latest = SpatialSnapshot.empty
        for i in 1 ... 5 {
            latest = analyzer.analyze(worldPoints: dropPoints, basis: basis, timestamp: Double(i) * 0.1)
            if i < 5 {
                XCTAssertNotEqual(latest.dropOff, .confirmed)
            }
        }
        XCTAssertEqual(latest.dropOff, .confirmed)
    }

    func testPortraitCameraUnprojectionAndProjectionRoundTrip() {
        let camTransform = makePortraitCameraTransform(cameraY: 1.2)
        let intrinsics = makeIntrinsics()

        let rightPt = CorridorAnalyzer.unprojectDepthPixel(
            du: 128, dv: 20,
            depthWidth: 256, depthHeight: 192,
            imageWidth: 1920, imageHeight: 1440,
            depthMeters: 2.0,
            intrinsics: intrinsics,
            cameraTransform: camTransform
        )
        XCTAssertGreaterThan(rightPt.x, 0.5)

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

    func testQualitativeDescriptionsAndPersonFusion() {
        let analyzer = CorridorAnalyzer()
        analyzer.updateFloorPlaneY(0.0, isExplicitFloor: true, cameraY: 1.25)
        let basis = makeLevelBasis(cameraY: 1.25)

        // Low soft couch on the right (height <= 0.65m)
        var points: [SIMD3<Float>] = []
        for x in stride(from: Float(0.32), through: Float(0.55), by: 0.05) {
            for y in stride(from: Float(0.25), through: Float(0.60), by: 0.08) {
                points.append(SIMD3<Float>(x, y, -1.05))
            }
        }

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
            identityLookup: { _, _ in
                ObjectIdentity(name: "couch", materialDescriptor: "fabric", hardness: .soft)
            },
            detectedPeople: [person]
        )

        let center = snap.sectors[Sector.center.rawValue]
        XCTAssertEqual(center.surfaceKind, .person)
        XCTAssertEqual(center.hardness, .person)

        let right = snap.sectors[Sector.right.rawValue]
        XCTAssertEqual(right.hardness, .soft)
        XCTAssertEqual(right.qualitativeDescription, "low fabric couch")
    }

    func testEnvironmentMapBuildsCellsAndPreservesUserCorrections() {
        let store = EnvironmentMapStore(cellSize: 0.16)
        let basis = makeLevelBasis(cameraY: 1.25)

        let couchPoint = SIMD3<Float>(0.5, 0.6, -1.5)
        store.ingestFrame(worldPoints: [couchPoint, couchPoint, couchPoint], basis: basis, floorY: 0.0) { _ in .soft }

        // User corrects this spot to "blue loveseat" (soft)
        store.recordUserCorrection(at: couchPoint, name: "blue loveseat", materialDescriptor: "fabric", hardness: .soft)

        // Auto-detector trying to label the same spot as "chair" must NOT overwrite the user's correction
        store.upsertAutoObject(at: couchPoint, identity: ObjectIdentity(name: "chair", hardness: .hard))

        let recalled = store.lookupObject(near: SIMD3<Float>(0.6, 0.5, -1.4))
        XCTAssertEqual(recalled?.name, "blue loveseat")
        XCTAssertEqual(recalled?.hardness, .soft)
        XCTAssertEqual(recalled?.isUserCorrected, true)

        // Persistence round-trip
        let json = try? XCTUnwrap(store.exportJSON())
        XCTAssertNotNil(json)
        let restored = EnvironmentMapStore(cellSize: 0.16)
        XCTAssertTrue(restored.importJSON(json!))
        XCTAssertEqual(restored.lookupObject(near: couchPoint)?.name, "blue loveseat")
    }

    func testSonarOnlyFeedbackModeDisablesVoiceAndHaptics() {
        XCTAssertTrue(FeedbackMode.sonarOnly.sonarEnabled)
        XCTAssertFalse(FeedbackMode.sonarOnly.hapticsEnabled)
        XCTAssertFalse(FeedbackMode.sonarOnly.voiceEnabled)
    }
}
